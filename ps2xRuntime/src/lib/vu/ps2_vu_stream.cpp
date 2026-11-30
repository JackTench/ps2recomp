#include "runtime/vu/ps2_vu_stream.h"

#include "ThreadNaming.h"
#include "runtime/gs/gs_frontend.h"
#include "runtime/gs/gs_stream.h"
#include "runtime/gs/ps2_gif_arbiter.h"
#include "runtime/ps2_memory.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cfenv>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace ps2vustream
{
    void noteWait(SyncSite site, uint64_t ns);
    void reportSyncStats();

    namespace
    {
        std::atomic<uint64_t> g_executing{0}; // start of the record the worker is running
        thread_local bool t_onStream = false;
        thread_local bool t_onWorker = false;

        inline void cpuRelax()
        {
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
        }

        enum class Cmd : uint32_t
        {
            Vif1,         // args: fbrst
            Gif,          // args: path, drainImmediately, path2DirectHl
            ArbiterDrain,
            Vsync,        // payload: pmode, smode2, dispfb1, display1, dispfb2, display2, bgcolor, vsyncTick
            Wrap,
        };

        struct Header
        {
            uint32_t cmd;
            uint32_t payloadBytes;
            uint64_t args[7];
        };
        static_assert(sizeof(Header) == 64u);

        struct Stream
        {
            static constexpr size_t kAlign = 64u;
            static constexpr size_t kRingBytes = 32u << 20;
            static constexpr int kSpins = 4000;

            PS2Memory *memory = nullptr;
            GS *gs = nullptr;
            GifArbiter *arbiter = nullptr;
            std::function<uint32_t()> fbrst;
            uint32_t currentFbrst = 0;

            std::vector<uint8_t> ring = std::vector<uint8_t>(kRingBytes);
            alignas(64) std::atomic<uint64_t> head{0};
            alignas(64) std::atomic<uint64_t> tail{0};
            alignas(64) std::atomic<bool> workerSleeping{false};
            std::atomic<int> waiters{0};
            std::atomic<bool> stop{false};
            std::mutex sleepMutex;
            std::condition_variable workerCv, waiterCv;
            std::thread worker;

            static size_t recordBytes(uint32_t payloadBytes)
            {
                return sizeof(Header) + ((static_cast<size_t>(payloadBytes) + kAlign - 1u) & ~(kAlign - 1u));
            }

            void wakeWorker()
            {
                if (workerSleeping.load(std::memory_order_seq_cst))
                {
                    std::lock_guard<std::mutex> lock(sleepMutex);
                    workerCv.notify_one();
                }
            }

            void wakeWaiters()
            {
                if (waiters.load(std::memory_order_seq_cst) != 0)
                {
                    std::lock_guard<std::mutex> lock(sleepMutex);
                    waiterCv.notify_all();
                }
            }

            template <typename Done>
            void waitFor(Done done)
            {
                for (int i = 0; i < kSpins; ++i)
                {
                    if (done())
                        return;
                    cpuRelax();
                }
                waiters.fetch_add(1, std::memory_order_seq_cst);
                {
                    std::unique_lock<std::mutex> lock(sleepMutex);
                    waiterCv.wait(lock, done);
                }
                waiters.fetch_sub(1, std::memory_order_seq_cst);
            }

            void drain()
            {
                const uint64_t target = head.load(std::memory_order_acquire);
                if (tail.load(std::memory_order_acquire) >= target)
                    return;
                waitFor([&] { return tail.load(std::memory_order_acquire) >= target; });
            }

            void execute(const Header &h, const uint8_t *payload)
            {
                switch (static_cast<Cmd>(h.cmd))
                {
                case Cmd::Vif1:
                    currentFbrst = static_cast<uint32_t>(h.args[0]);
                    memory->processVIF1Data(payload, h.payloadBytes);
                    break;
                case Cmd::Gif:
                    memory->submitGifPacket(static_cast<GifPathId>(h.args[0]), payload, h.payloadBytes, h.args[1] != 0u,
                                            h.args[2] != 0u);
                    break;
                case Cmd::ArbiterDrain:
                    arbiter->drain();
                    break;
                case Cmd::Vsync:
                {
                    uint64_t regs[8];
                    std::memcpy(regs, payload, sizeof(regs));
                    gsVsyncWithRegisters(*gs, regs);
                    break;
                }
                case Cmd::Wrap:
                    break;
                }
            }

            // Queues one command. A payload too large for the ring runs in place after a drain.
            void push(Cmd cmd, std::initializer_list<uint64_t> args, const uint8_t *payload, uint32_t payloadBytes)
            {
                Header h{};
                h.cmd = static_cast<uint32_t>(cmd);
                h.payloadBytes = payloadBytes;
                size_t i = 0;
                for (uint64_t a : args)
                    h.args[i++] = a;
                const size_t record = recordBytes(payload ? payloadBytes : 0u);
                if (record > kRingBytes / 2u)
                {
                    drain();
                    t_onStream = true;
                    execute(h, payload);
                    t_onStream = false;
                    return;
                }
                uint64_t at = head.load(std::memory_order_relaxed);
                size_t pos = static_cast<size_t>(at % kRingBytes);
                const size_t room = kRingBytes - pos;
                const size_t need = record + (record > room ? room : 0u);
                if (kRingBytes - (at - tail.load(std::memory_order_acquire)) < need)
                {
                    const auto t0 = std::chrono::steady_clock::now();
                    waitFor([&] { return kRingBytes - (at - tail.load(std::memory_order_acquire)) >= need; });
                    noteWait(SyncSite::RingFull,
                             static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count()));
                }
                if (record > room)
                {
                    Header wrap{};
                    wrap.cmd = static_cast<uint32_t>(Cmd::Wrap);
                    std::memcpy(ring.data() + pos, &wrap, sizeof(wrap));
                    at += room;
                    pos = 0u;
                }
                std::memcpy(ring.data() + pos, &h, sizeof(h));
                if (payload && payloadBytes != 0u)
                    std::memcpy(ring.data() + pos + sizeof(h), payload, payloadBytes);
                head.store(at + record, std::memory_order_seq_cst);
                wakeWorker();
            }

            void run()
            {
                ThreadNaming::SetCurrentThreadName("VU1Stream");
                t_onStream = true;
                t_onWorker = true;
                for (;;)
                {
                    const uint64_t at = tail.load(std::memory_order_relaxed);
                    if (head.load(std::memory_order_acquire) == at)
                    {
                        bool ready = false;
                        for (int i = 0; i < kSpins && !ready; ++i)
                        {
                            cpuRelax();
                            ready = head.load(std::memory_order_acquire) != at;
                        }
                        if (!ready)
                        {
                            workerSleeping.store(true, std::memory_order_seq_cst);
                            {
                                std::unique_lock<std::mutex> lock(sleepMutex);
                                workerCv.wait(lock, [&] { return head.load(std::memory_order_seq_cst) != at || stop.load(); });
                            }
                            workerSleeping.store(false, std::memory_order_seq_cst);
                        }
                        if (head.load(std::memory_order_acquire) == at)
                        {
                            if (stop.load())
                                return;
                            continue;
                        }
                    }
                    const size_t pos = static_cast<size_t>(at % kRingBytes);
                    Header h;
                    std::memcpy(&h, ring.data() + pos, sizeof(h));
                    size_t record;
                    if (static_cast<Cmd>(h.cmd) == Cmd::Wrap)
                        record = kRingBytes - pos;
                    else
                    {
                        g_executing.store(at, std::memory_order_seq_cst);
                        execute(h, ring.data() + pos + sizeof(h));
                        record = recordBytes(h.payloadBytes);
                    }
                    tail.store(at + record, std::memory_order_seq_cst);
                    wakeWaiters();
                }
            }
        };

        std::unique_ptr<Stream> g_stream;
        // Single producer: the EE thread. Guards against kernel HLE running GS work from elsewhere.
        std::recursive_mutex g_produceMutex;
    }

    void start(PS2Memory &memory, GS &gs, GifArbiter &arbiter, std::function<uint32_t()> fbrst)
    {
        if (g_stream)
            return;
        g_stream = std::make_unique<Stream>();
        g_stream->memory = &memory;
        g_stream->gs = &gs;
        g_stream->arbiter = &arbiter;
        g_stream->fbrst = std::move(fbrst);
        Stream *s = g_stream.get();
        g_stream->worker = std::thread([s] { s->run(); });
        std::cerr << "[vu] VU1 stream thread started" << std::endl;
    }

    void stop()
    {
        if (!g_stream)
            return;
        g_stream->drain();
        g_stream->stop.store(true);
        {
            std::lock_guard<std::mutex> lock(g_stream->sleepMutex);
            g_stream->workerCv.notify_all();
        }
        if (g_stream->worker.joinable())
            g_stream->worker.join();
        g_stream.reset();
    }

    bool queueing()
    {
        return g_stream != nullptr && !t_onStream;
    }

    bool onStream()
    {
        return t_onStream;
    }

    bool onWorker()
    {
        return t_onWorker;
    }

    uint32_t streamFbrst()
    {
        return g_stream ? g_stream->currentFbrst : 0u;
    }

    void reportStop(bool stoppedByD, bool stoppedByT)
    {
        if (!stoppedByD && !stoppedByT)
            return;
        static std::atomic<uint32_t> s_reports{0};
        if (s_reports.fetch_add(1) < 8u)
            std::cerr << "[vu] VU1 stopped on a " << (stoppedByD ? "D" : "T")
                      << " bit on the stream thread: VPU_STAT not updated (run with PS2X_VU_THREAD=0)" << std::endl;
    }

    bool pushVif1(const uint8_t *data, uint32_t sizeBytes)
    {
        const uint32_t fbrst = g_stream->fbrst ? g_stream->fbrst() : 0u;
        // FBRST travels with the data: DE1/TE1 are commonly left enabled (LCS: 0x404); they only
        // matter if a microprogram instruction carries a D/T bit, which the MSCAL callback reports.
        std::lock_guard<std::recursive_mutex> lock(g_produceMutex);
        g_stream->push(Cmd::Vif1, {fbrst}, data, sizeBytes);
        return true;
    }

    void pushGif(uint8_t pathId, const uint8_t *data, uint32_t sizeBytes, bool drainImmediately, bool path2DirectHl)
    {
        std::lock_guard<std::recursive_mutex> lock(g_produceMutex);
        g_stream->push(Cmd::Gif, {pathId, drainImmediately ? 1u : 0u, path2DirectHl ? 1u : 0u}, data, sizeBytes);
    }

    void pushArbiterDrain()
    {
        std::lock_guard<std::recursive_mutex> lock(g_produceMutex);
        g_stream->push(Cmd::ArbiterDrain, {}, nullptr, 0u);
    }

    void pushVsync()
    {
        std::lock_guard<std::recursive_mutex> lock(g_produceMutex);
        const GSRegisters &r = g_stream->memory->gs();
        const uint64_t regs[8] = {r.pmode, r.smode2, r.dispfb1, r.display1, r.dispfb2, r.display2, r.bgcolor,
                                  r.vsyncTick.load(std::memory_order_acquire)};
        g_stream->push(Cmd::Vsync, {}, reinterpret_cast<const uint8_t *>(regs), sizeof(regs));
        static const bool s_stats = []()
        {
            const char *v = std::getenv("PS2X_VU_STATS");
            return v && *v && *v != '0';
        }();
        static uint32_t s_vsyncs = 0;
        if (s_stats && ++s_vsyncs % 600u == 0u)
            reportSyncStats(); // PS2X_VU_STATS=1: where the EE waited for the stream
    }

    void runInPlace(const std::function<void()> &fn)
    {
        std::lock_guard<std::recursive_mutex> lock(g_produceMutex);
        if (g_stream)
            g_stream->drain();
        const bool was = t_onStream;
        t_onStream = true;
        fn();
        t_onStream = was;
    }

    void drain()
    {
        if (g_stream && !t_onStream)
            g_stream->drain();
    }

    namespace
    {
        std::atomic<uint64_t> g_syncWaits[static_cast<size_t>(SyncSite::Count)]{};
        std::atomic<uint64_t> g_syncNs[static_cast<size_t>(SyncSite::Count)]{};
        std::atomic<uint64_t> g_syncCalls[static_cast<size_t>(SyncSite::Count)]{};
    }

    void noteWait(SyncSite site, uint64_t ns)
    {
        ++g_syncWaits[static_cast<size_t>(site)];
        g_syncNs[static_cast<size_t>(site)] += ns;
    }

    void drainFor(SyncSite site)
    {
        if (!g_stream || t_onStream)
            return;
        ++g_syncCalls[static_cast<size_t>(site)];
        if (g_stream->tail.load(std::memory_order_acquire) >= g_stream->head.load(std::memory_order_acquire))
            return;
        const auto t0 = std::chrono::steady_clock::now();
        g_stream->drain();
        noteWait(site, static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count()));
    }

    namespace
    {
        std::atomic<uint64_t> g_lastUncheckedRead{0}; // queue head at the latest CSR read that did not drain
        std::atomic<bool> g_strictCsr{false};
        std::atomic<uint64_t> g_uncheckedReads{0};
    }

    void syncCsrRead()
    {
        if (!queueing())
            return;
        if (g_strictCsr.load(std::memory_order_acquire))
        {
            drainFor(SyncSite::GsPrivilegedRead);
            return;
        }
        ++g_uncheckedReads;
        g_lastUncheckedRead.store(g_stream->head.load(std::memory_order_seq_cst), std::memory_order_seq_cst);
    }

    void noteStreamSignal(uint8_t gsRegister)
    {
        if (!t_onWorker)
            return; // stream work run in place: the EE is waiting for it
        const uint64_t record = g_executing.load(std::memory_order_seq_cst);
        if (record >= g_lastUncheckedRead.load(std::memory_order_seq_cst))
            return; // queued after every read so far: no read could have seen it early
        if (!g_strictCsr.exchange(true))
            std::cerr << "[vu] GS register 0x" << std::hex << unsigned(gsRegister) << std::dec
                      << " set by VU1 stream work queued before an EE CSR read that did not wait for it: that read may have"
                         " missed it (run is no longer exact; CSR reads drain from now on; PS2X_VU_THREAD=0 avoids this)"
                      << std::endl;
    }

    void reportSyncStats()
    {
        static const char *names[] = {"gs-privileged-write", "gs-privileged-read", "vu1-memory", "stream-register", "kernel-hle", "ring-full"};
        std::fprintf(stderr, "[vu] EE waits:");
        for (size_t i = 0; i < static_cast<size_t>(SyncSite::Count); ++i)
            std::fprintf(stderr, " %s=%llu/%llu %.0fms", names[i], (unsigned long long)g_syncWaits[i].load(),
                         (unsigned long long)g_syncCalls[i].load(), g_syncNs[i].load() / 1e6);
        std::fprintf(stderr, " unchecked-csr-reads=%llu%s\n", (unsigned long long)g_uncheckedReads.load(),
                     g_strictCsr.load() ? " (strict)" : "");
    }
}
