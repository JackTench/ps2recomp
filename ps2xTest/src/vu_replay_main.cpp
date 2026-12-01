// ps2x_vu_replay: checks recompiled VU1 microprograms against the interpreter.
//
//   ps2x_vu_replay <capture.bin> [reps]
//   ps2x_vu_replay <capture.bin> --discover <dir>
//
// The capture holds VU1 MSCALs recorded from a game run: "VU1D", then records of
//   u32 1, 16 KiB micro memory                       (whenever the code changed)
//   u32 2, u32 startPc, top, itop, dBit, tBit, VU1State, 16 KiB VU1 data memory
// Every call is run from identical inputs through the interpreter and through the recompiled
// images linked into this binary (PS2X_VU_REPLAY_GENERATED). Outputs compared: the VU state,
// VU data memory, every PATH1 packet and the cycle count. Prints per-program results and timing.
//
// --discover interprets every call and writes <dir>/manifest.toml for ps2_vu_recomp: one image per
// distinct micro-memory snapshot with the MSCAL entries and the JR/JALR targets taken while it ran.
#include "runtime/gs/gs_frontend.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_vu1.h"
#include "runtime/vu/ps2_vu_micro.h"

#include <chrono>
#include <fstream>
#include <set>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include <atomic>
#include <csignal>
#include <execinfo.h>
#include <pthread.h>
#include <thread>

// --profile: samples the replaying thread every millisecond (SIGPROF + backtrace through the unwind
// tables) and writes ps2x_profile.txt in the runner's format (work/tools/symprof.py reads it).
namespace
{
    constexpr uint32_t kMaxSamples = 400000;
    constexpr int kDepth = 32;
    void *g_samples[kMaxSamples][kDepth];
    int g_depth[kMaxSamples];
    std::atomic<uint32_t> g_count{0};

    void sample(int, siginfo_t *, void *)
    {
        const uint32_t i = g_count.fetch_add(1);
        if (i < kMaxSamples)
            g_depth[i] = backtrace(g_samples[i], kDepth);
    }

    void writeProfile()
    {
        std::FILE *out = std::fopen("ps2x_profile.txt", "w");
        if (!out)
            return;
        std::fprintf(out, "vblanks 0\n");
        const uint32_t count = std::min(g_count.load(), kMaxSamples);
        for (uint32_t i = 0; i < count; ++i)
        {
            std::fprintf(out, "S");
            // backtrace's own frame and the signal trampoline come first; symprof skips libc frames
            for (int d = 1; d < g_depth[i]; ++d)
                std::fprintf(out, " %p", g_samples[i][d]);
            std::fprintf(out, "\n");
        }
        std::FILE *maps = std::fopen("/proc/self/maps", "r");
        char line[512];
        while (maps && std::fgets(line, sizeof(line), maps))
            std::fprintf(out, "M %s", line);
        if (maps)
            std::fclose(maps);
        std::fclose(out);
        std::fprintf(stderr, "[gs-replay] wrote %u samples to ps2x_profile.txt\n", count);
    }
}


namespace
{
    struct Call
    {
        uint32_t code;
        uint32_t rec[5];
        VU1State state;
        std::vector<uint8_t> data;
    };

    struct Result
    {
        VU1State state;
        std::vector<uint8_t> data;
        std::vector<uint8_t> gif;
        uint64_t cycles = 0;
        double seconds = 0.0;
    };

    struct Stats
    {
        uint64_t calls = 0, compiled = 0, same = 0, cyclesDiffer = 0;
        uint64_t interpCycles = 0;
        double interpSeconds = 0.0, compiledSeconds = 0.0;
        int reported = 0;
    };

    uint64_t fnv(const uint8_t *p, size_t n)
    {
        uint64_t h = 1469598103934665603ull;
        for (size_t i = 0; i < n; ++i)
            h = (h ^ p[i]) * 1099511628211ull;
        return h;
    }

    std::set<uint32_t> *g_jumpTargets = nullptr;
    void observeJump(void *, bool vu0, uint32_t, uint32_t target)
    {
        if (!vu0 && g_jumpTargets)
            g_jumpTargets->insert(target);
    }

    const char *const kFieldNames[] = {"vf", "vi", "acc", "q", "p", "i", "r", "pc", "mac", "clip", "status"};

    void describeStateDiff(const VU1State &a, const VU1State &b)
    {
        for (int r = 0; r < 32; ++r)
            for (int c = 0; c < 4; ++c)
                if (std::memcmp(&a.vf[r][c], &b.vf[r][c], 4) != 0)
                {
                    uint32_t x, y;
                    std::memcpy(&x, &a.vf[r][c], 4);
                    std::memcpy(&y, &b.vf[r][c], 4);
                    std::printf("      vf%d.%c interp=%08x (%g) recompiled=%08x (%g)\n", r, "xyzw"[c], x, a.vf[r][c], y, b.vf[r][c]);
                }
        for (int r = 0; r < 16; ++r)
            if (a.vi[r] != b.vi[r])
                std::printf("      vi%d interp=%d recompiled=%d\n", r, a.vi[r], b.vi[r]);
        for (int c = 0; c < 4; ++c)
            if (std::memcmp(&a.acc[c], &b.acc[c], 4) != 0)
                std::printf("      acc.%c interp=%g recompiled=%g\n", "xyzw"[c], a.acc[c], b.acc[c]);
#define CMPF(f) \
    if (std::memcmp(&a.f, &b.f, sizeof(a.f)) != 0) \
        std::printf("      " #f " interp=0x%llx recompiled=0x%llx\n", (unsigned long long)a.f, (unsigned long long)b.f);
        if (std::memcmp(&a.q, &b.q, 4) != 0)
            std::printf("      q interp=%g recompiled=%g\n", a.q, b.q);
        if (std::memcmp(&a.p, &b.p, 4) != 0)
            std::printf("      p interp=%g recompiled=%g\n", a.p, b.p);
        if (std::memcmp(&a.i, &b.i, 4) != 0)
            std::printf("      i interp=%g recompiled=%g\n", a.i, b.i);
        CMPF(r)
        CMPF(pc)
        CMPF(mac)
        CMPF(clip)
        CMPF(status)
        CMPF(branchPending)
        CMPF(branchTarget)
        CMPF(branchDelay)
        CMPF(stoppedByD)
        CMPF(stoppedByT)
#undef CMPF
        (void)kFieldNames;
    }

    bool sameState(VU1State a, VU1State b, const ps2vu::MicroRegion *region)
    {
        a.cycles = b.cycles = 0;
        // Flags nothing can read are not maintained.
        if (!region->macExact)
            a.mac = b.mac = 0;
        if (!region->statusExact)
            a.status = b.status = 0;
        return std::memcmp(&a, &b, sizeof(a)) == 0;
    }
}

int main(int argc, char **argv)
{
    // PS2X_VU_REPLAY_PROFILE=1: sample this thread every millisecond into ps2x_profile.txt.
    std::atomic<bool> profileDone{false};
    std::thread sampler;
    const bool profile = std::getenv("PS2X_VU_REPLAY_PROFILE") != nullptr;
    if (profile)
    {
        void *warm[4];
        backtrace(warm, 4);
        struct sigaction action{};
        action.sa_sigaction = sample;
        sigemptyset(&action.sa_mask);
        action.sa_flags = SA_RESTART | SA_SIGINFO;
        sigaction(SIGPROF, &action, nullptr);
        const pthread_t self = pthread_self();
        sampler = std::thread([&, self] {
            while (!profileDone.load())
            {
                pthread_kill(self, SIGPROF);
                std::this_thread::sleep_for(std::chrono::microseconds(1000));
            }
        });
    }
    struct ProfileEnd
    {
        bool on;
        std::atomic<bool> &done;
        std::thread &thread;
        ~ProfileEnd()
        {
            if (!on)
                return;
            done = true;
            thread.join();
            writeProfile();
        }
    } profileEnd{profile, profileDone, sampler};

    if (argc < 2)
    {
        std::fprintf(stderr, "usage: ps2x_vu_replay <capture.bin> [reps]\n");
        return 2;
    }
    const bool discover = argc > 3 && std::string(argv[2]) == "--discover";
    const int reps = !discover && argc > 2 ? std::max(1, std::atoi(argv[2])) : 1;

    std::FILE *f = std::fopen(argv[1], "rb");
    if (!f)
    {
        std::perror(argv[1]);
        return 1;
    }
    char magic[4];
    if (std::fread(magic, 1, 4, f) != 4 || std::memcmp(magic, "VU1D", 4) != 0)
    {
        std::fprintf(stderr, "%s: not a VU1 capture\n", argv[1]);
        return 1;
    }
    std::vector<std::vector<uint8_t>> codes;
    std::vector<Call> calls;
    for (uint32_t type; std::fread(&type, 4, 1, f) == 1;)
    {
        if (type == 1u)
        {
            codes.emplace_back(PS2_VU1_CODE_SIZE);
            if (std::fread(codes.back().data(), 1, PS2_VU1_CODE_SIZE, f) != PS2_VU1_CODE_SIZE)
                break;
        }
        else
        {
            Call c;
            c.code = static_cast<uint32_t>(codes.size() - 1u);
            c.data.resize(PS2_VU1_DATA_SIZE);
            if (std::fread(c.rec, 4, 5, f) != 5 || std::fread(&c.state, 1, sizeof(VU1State), f) != sizeof(VU1State) ||
                std::fread(c.data.data(), 1, PS2_VU1_DATA_SIZE, f) != PS2_VU1_DATA_SIZE)
                break;
            calls.push_back(std::move(c));
        }
    }
    std::fclose(f);

    auto mem = std::make_unique<PS2Memory>();
    mem->initialize();
    auto gs = std::make_unique<GS>();
    gs->init(mem->getGSVRAM(), static_cast<uint32_t>(PS2_GS_VRAM_SIZE), &mem->gs());
    std::vector<uint8_t> *gifSink = nullptr;
    mem->setGifPacketCallback([&](const uint8_t *data, uint32_t size)
                              {
        if (gifSink)
        {
            const uint8_t *s = reinterpret_cast<const uint8_t *>(&size);
            gifSink->insert(gifSink->end(), s, s + 4);
            gifSink->insert(gifSink->end(), data, data + size);
        } });

    auto interp = std::make_unique<VU1Interpreter>();
    auto recomp = std::make_unique<VU1Interpreter>();
    uint32_t loadedCode = ~0u;

    uint64_t endCycle[2] = {0, 0};
    const auto run = [&](VU1Interpreter &vu, const Call &c, bool useCompiled, Result &out)
    {
        ps2vu::setMicroImagesEnabled(useCompiled);
        std::memcpy(mem->getVU1Data(), c.data.data(), PS2_VU1_DATA_SIZE);
        vu.state() = c.state;
        vu.state().dBitEnabled = c.rec[3] != 0u;
        vu.state().tBitEnabled = c.rec[4] != 0u;
        out.gif.clear();
        gifSink = &out.gif;
        const auto t0 = std::chrono::steady_clock::now();
        vu.execute(mem->getVU1Code(), PS2_VU1_CODE_SIZE, mem->getVU1Data(), PS2_VU1_DATA_SIZE, *gs, mem.get(),
                   c.rec[0], c.rec[1], c.rec[2], 65536);
        out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        gifSink = nullptr;
        uint64_t &previous = endCycle[&vu == interp.get() ? 0 : 1];
        out.cycles = vu.state().cycles - previous;
        previous = vu.state().cycles;
        out.state = vu.state();
        out.data.assign(mem->getVU1Data(), mem->getVU1Data() + PS2_VU1_DATA_SIZE);
    };

    if (discover)
    {
        const std::string dir = argv[3];
        struct Snapshot
        {
            std::set<uint32_t> entries, targets;
        };
        std::map<uint64_t, Snapshot> snapshots;
        std::vector<uint64_t> order;
        VU1Interpreter::setJumpObserver(observeJump, nullptr);
        for (const Call &c : calls)
        {
            if (c.code != loadedCode)
            {
                for (uint32_t off = 0; off < PS2_VU1_CODE_SIZE; off += 8)
                {
                    uint64_t w;
                    std::memcpy(&w, codes[c.code].data() + off, 8);
                    mem->write64(PS2_VU1_CODE_BASE + off, w);
                }
                loadedCode = c.code;
            }
            const uint64_t h = fnv(codes[c.code].data(), PS2_VU1_CODE_SIZE);
            if (!snapshots.count(h))
            {
                order.push_back(h);
                char name[64];
                std::snprintf(name, sizeof(name), "%s/vu1_%016llx.bin", dir.c_str(), static_cast<unsigned long long>(h));
                std::ofstream(name, std::ios::binary).write(reinterpret_cast<const char *>(codes[c.code].data()), PS2_VU1_CODE_SIZE);
            }
            Snapshot &snap = snapshots[h];
            snap.entries.insert(c.rec[0] & 0x3FFFu);
            g_jumpTargets = &snap.targets;
            Result r;
            run(*interp, c, false, r);
            g_jumpTargets = nullptr;
        }
        VU1Interpreter::setJumpObserver(nullptr, nullptr);
        std::ofstream m(dir + "/manifest.toml");
        m << "# Written by ps2x_vu_replay --discover from " << argv[1] << "\n";
        for (uint64_t h : order)
        {
            const Snapshot &snap = snapshots[h];
            char name[32];
            std::snprintf(name, sizeof(name), "vu1_%016llx", static_cast<unsigned long long>(h));
            m << "\n[[image]]\nname = \"" << name << "\"\nunit = 1\ncode = \"" << name << ".bin\"\nentries = [";
            for (uint32_t e : snap.entries)
                m << "0x" << std::hex << e << std::dec << ", ";
            m << "]\njr_targets = [";
            for (uint32_t t : snap.targets)
                m << "0x" << std::hex << t << std::dec << ", ";
            m << "]\n";
        }
        std::printf("%zu calls, %zu code snapshots -> %s/manifest.toml\n", calls.size(), order.size(), dir.c_str());
        return 0;
    }

    // PS2X_VU_REPLAY_ONLY_RECOMPILED=1: after the first (checked) rep, run only recompiled code
    // (for profiling it).
    const bool onlyRecompiled = std::getenv("PS2X_VU_REPLAY_ONLY_RECOMPILED") != nullptr;
    std::map<uint32_t, Stats> stats;
    uint64_t mismatches = 0;
    double totalInterp = 0.0, totalCompiled = 0.0;
    for (int rep = 0; rep < reps; ++rep)
    {
        for (size_t n = 0; n < calls.size(); ++n)
        {
            const Call &c = calls[n];
            if (c.code != loadedCode)
            {
                for (uint32_t off = 0; off < PS2_VU1_CODE_SIZE; off += 8)
                {
                    uint64_t w;
                    std::memcpy(&w, codes[c.code].data() + off, 8);
                    mem->write64(PS2_VU1_CODE_BASE + off, w);
                }
                loadedCode = c.code;
            }
            Stats &s = stats[c.rec[0]];
            const ps2vu::MicroRegion *image = ps2vu::findMicroRegion(1, mem->getVU1Code(), PS2_VU1_CODE_SIZE,
                                                                     mem->getVU1CodeGeneration(), c.rec[0] & 0x3FFFu);
            Result a, b;
            if (onlyRecompiled && rep != 0)
            {
                run(*recomp, c, true, b);
                totalCompiled += b.seconds;
                continue;
            }
            run(*interp, c, false, a);
            run(*recomp, c, true, b);
            totalInterp += a.seconds;
            totalCompiled += b.seconds;
            if (rep != 0)
                continue;
            ++s.calls;
            s.interpCycles += a.cycles;
            s.interpSeconds += a.seconds;
            s.compiledSeconds += b.seconds;
            if (!image)
                continue;
            ++s.compiled;
            const bool same = sameState(a.state, b.state, image) && a.data == b.data && a.gif == b.gif;
            if (same)
                ++s.same;
            if (a.cycles != b.cycles)
                ++s.cyclesDiffer;
            if ((!same || a.cycles != b.cycles) && s.reported < 3)
            {
                ++s.reported;
                ++mismatches;
                std::printf("MISMATCH call %zu pc=0x%x (%s): cycles interp=%llu recompiled=%llu%s%s%s\n", n, c.rec[0], image->name,
                            (unsigned long long)a.cycles, (unsigned long long)b.cycles,
                            sameState(a.state, b.state, image) ? "" : " state",
                            a.data == b.data ? "" : " data", a.gif == b.gif ? "" : " gif");
                describeStateDiff(a.state, b.state);
                if (a.data != b.data)
                {
                    int shown = 0;
                    for (uint32_t q = 0; q < PS2_VU1_DATA_SIZE && shown < 6; q += 4)
                        if (std::memcmp(&a.data[q], &b.data[q], 4) != 0)
                        {
                            uint32_t x, y;
                            std::memcpy(&x, &a.data[q], 4);
                            std::memcpy(&y, &b.data[q], 4);
                            std::printf("      data[0x%04x] interp=%08x recompiled=%08x\n", q, x, y);
                            ++shown;
                        }
                }
                if (a.gif != b.gif)
                    std::printf("      gif bytes interp=%zu recompiled=%zu\n", a.gif.size(), b.gif.size());
            }
        }
    }

    std::printf("\n%-8s %7s %8s %8s %8s %12s %10s %10s %8s\n", "pc", "calls", "compiled", "same", "cycDiff", "vuCycles", "interp ms", "recomp ms", "speedup");
    uint64_t allCalls = 0, allCompiled = 0, allSame = 0;
    for (const auto &[pc, s] : stats)
    {
        std::printf("0x%-6x %7llu %8llu %8llu %8llu %12llu %10.2f %10.2f %7.1fx\n", pc, (unsigned long long)s.calls,
                    (unsigned long long)s.compiled, (unsigned long long)s.same, (unsigned long long)s.cyclesDiffer,
                    (unsigned long long)s.interpCycles, s.interpSeconds * 1e3, s.compiledSeconds * 1e3,
                    s.compiledSeconds > 0 ? s.interpSeconds / s.compiledSeconds : 0.0);
        allCalls += s.calls;
        allCompiled += s.compiled;
        allSame += s.same;
    }
    std::printf("\ncalls=%llu compiled=%llu identical=%llu  interpreter %.1f ms, recompiled %.1f ms (%d rep%s): %.1fx\n",
                (unsigned long long)allCalls, (unsigned long long)allCompiled, (unsigned long long)allSame, totalInterp * 1e3,
                totalCompiled * 1e3, reps, reps == 1 ? "" : "s", totalCompiled > 0 ? totalInterp / totalCompiled : 0.0);
    return mismatches == 0 && allSame == allCompiled ? 0 : 1;
}
