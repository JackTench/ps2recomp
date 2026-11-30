#include <sstream>
#include <map>
#include <tuple>
#include <set>
#include "runtime/ee_scheduler.h"
#include "runtime/ps2_timing.h"
#include "runtime/ps2_control.h"

#include "ps2_log.h"
#include "ps2_runtime_macros.h"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
    std::atomic<uint64_t> g_vsyncCount{0};
    const bool s_diagIrqTrace = std::getenv("PS2X_IOP_THREADS") != nullptr; // [lcs-diag] TEMPORARY
    const bool s_diagWatches = std::getenv("PS2X_LCS_WATCH") != nullptr; // [lcs-diag] TEMPORARY: RAM watches on the hot path
    const bool s_noEieGate = std::getenv("PS2X_NO_EIE_GATE") != nullptr; // [lcs-diag] TEMPORARY

    // COP0 Status.EIE: the EE takes interrupts only while it is set (DI clears it, EI sets it).
    constexpr uint32_t kCop0StatusEie = 0x10000u;
    constexpr int KE_OK = 0;
    constexpr int KE_ERROR = -1;
    constexpr int KE_ILLEGAL_PRIORITY = -403;
    constexpr int KE_ILLEGAL_THID = -406;
    constexpr int KE_UNKNOWN_THID = -407;
    constexpr int KE_UNKNOWN_SEMID = -408;
    constexpr int KE_UNKNOWN_EVFID = -409;
    constexpr int KE_DORMANT = -413;
    constexpr int KE_NOT_DORMANT = -414;
    constexpr int KE_NOT_SUSPEND = -415;
    constexpr int KE_NOT_WAIT = -416;
    constexpr int KE_RELEASE_WAIT = -418;
    constexpr int KE_SEMA_ZERO = -419;
    constexpr int KE_SEMA_OVF = -420;
    constexpr int KE_EVF_COND = -421;
    constexpr int KE_WAIT_DELETE = -425;

    constexpr uint32_t WEF_OR = 0x01u;
    constexpr uint32_t WEF_CLEAR = 0x10u;
    constexpr uint32_t WEF_CLEAR_ALL = 0x20u;
    constexpr auto kVBlankPeriod = std::chrono::microseconds(16667);
    constexpr auto kVBlankDuration = std::chrono::microseconds(500);
    constexpr uint64_t kAlarmTickMicroseconds = 64u;
    constexpr uint32_t kDebugPublishDispatchInterval = 4096u;

    constexpr uint64_t microsecondsToEeCycles(uint64_t microseconds)
    {
        return (microseconds * EeScheduler::kEeClockHz + 999999ull) / 1000000ull;
    }

    std::chrono::nanoseconds eeCyclesToHostDuration(uint64_t cycles)
    {
        constexpr uint64_t kNanosecondsPerSecond = 1000000000ull;
        const uint64_t wholeSeconds = cycles / EeScheduler::kEeClockHz;
        const uint64_t remainingCycles = cycles % EeScheduler::kEeClockHz;
        const uint64_t remainingNanoseconds = (remainingCycles * kNanosecondsPerSecond + EeScheduler::kEeClockHz - 1u) / EeScheduler::kEeClockHz;
        return std::chrono::seconds(wholeSeconds) + std::chrono::nanoseconds(remainingNanoseconds);
    }

    constexpr uint64_t kVBlankPeriodCycles = microsecondsToEeCycles(16667u);
    constexpr uint64_t kVBlankDurationCycles = microsecondsToEeCycles(500u);
    constexpr uint64_t kAlarmTickCycles = microsecondsToEeCycles(kAlarmTickMicroseconds);

    template <typename Map>
    int allocatePositiveId(int &nextId, const Map &objects)
    {
        const int first = std::max(1, nextId);
        int candidate = first;
        do
        {
            if (!objects.contains(candidate))
            {
                nextId = (candidate == std::numeric_limits<int>::max()) ? 1 : candidate + 1;
                return candidate;
            }
            candidate = (candidate == std::numeric_limits<int>::max()) ? 1 : candidate + 1;
        } while (candidate != first);
        return 0;
    }
}

EeScheduler::EeScheduler(PS2Runtime &runtime)
    : m_runtime(runtime)
{
}

EeScheduler::~EeScheduler()
{
    requestStop();
}

void EeScheduler::reset(uint8_t *rdram, const R5900Context &mainContext)
{
    m_executorThread = std::this_thread::get_id();
    m_rdram = rdram;
    m_readyQueues = {};
    m_threads.clear();
    m_semaphores.clear();
    m_eventFlags.clear();
    m_alarms.clear();
    m_intcHandlers.clear();
    m_dmacHandlers.clear();
    m_nextThreadId = kFirstThreadId;
    m_nextInvocationThreadId = -1;
    m_nextSemaphoreId = 1;
    m_nextEventFlagId = 1;
    m_nextAlarmId = 1;
    m_nextIntcHandlerId = 1;
    m_nextDmacHandlerId = 1;
    m_intcHeadOrder = 0;
    m_intcTailOrder = 1000;
    m_dmacHeadOrder = 0;
    m_dmacTailOrder = 1000;
    m_enabledIntcMask = 0xFFFFFFFFu;
    m_enabledDmacMask = 0xFFFFFFFFu;
    m_currentThreadId = 0;
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
    m_insideInterrupt = false;
    m_pendingEeTimerInterrupts = 0u;
    m_eeCycle = 0u;
    m_iopPendingEeCycles = 0u;
    m_sliceEndCycle = kDefaultTimeSliceCycles;
    m_stopRequested.store(false, std::memory_order_release);
    m_checkpointPending.store(false, std::memory_order_release);
    m_debugPublishCountdown = 0u;
    {
        std::lock_guard lock(m_eventMutex);
        m_events.clear();
        m_deadlines.clear();
        m_pendingInvocations.clear();
    }
    m_eventSequence = 0;
    m_invocationSequence = 0;
    m_vsyncTick = 0;
    m_vsyncFlagAddress = 0;
    m_vsyncTickAddress = 0;
    m_gsVSyncCallback = 0;
    m_gsVSyncCallbackGp = 0;
    m_gsVSyncCallbackSp = 0;
    m_runtime.memory().gs().vsyncTick.store(0u, std::memory_order_release);
    m_runtime.memory().resetEeTimers();

    GuestThread main{};
    main.id = kMainThreadId;
    main.context = mainContext;
    main.entry = mainContext.pc;
    // $sp is live execution state, not the stable initial stack descriptor
    // returned by ReferThreadStatus. SetupThread records that metadata.
    main.stack = 0u;
    main.gp = getRegU32(&mainContext, 28);
    main.initialPriority = 0;
    main.currentPriority = 0;
    main.status = EeThreadStatus::Ready;
    m_threads.emplace(main.id, std::move(main));
    m_readyQueues[0].push_back(kMainThreadId);
    scheduleEvent(m_eeCycle + kVBlankPeriodCycles,
                  std::chrono::steady_clock::now() + kVBlankPeriod,
                  EeEvent{EeEventType::VBlankStart, 0, 0});
    publishSnapshot();
}

void EeScheduler::run()
{
    assertExecutor();
    m_running.store(true, std::memory_order_release);

    while (!m_stopRequested.load(std::memory_order_acquire))
    {
        if (ps2_control::Channel *control = ps2_control::active())
        {
            control->waitWhilePaused();
        }
        processPendingEvents();
        if (m_stopRequested.load(std::memory_order_acquire))
        {
            break;
        }

        if (m_currentThreadId == 0)
        {
            GuestThread *next = selectReady();
            if (!next && m_pendingInvocations.empty())
            {
                copyMainContextToRuntime();
                publishIdleDebugContext();
                publishSnapshot();
                waitForEvent();
                continue;
            }
            if (next)
            {
                makeRunning(*next);
            }
            else
            {
                GuestThread *owner = &acquireInvocationThread();
                GuestInvocation invocation = std::move(m_pendingInvocations.front());
                m_pendingInvocations.pop_front();
                if (s_diagIrqTrace && m_vsyncTick >= 1656u && m_vsyncTick < 1660u)
                    std::cerr << "[lcs-diag-inv] start idle pc=0x" << std::hex << invocation.context.pc << std::dec << " at=" << m_eeCycle << std::endl;
                owner->status = EeThreadStatus::Running;
                m_currentThreadId = owner->id;
                renewTimeSlice();
                if (getRegU32(&invocation.context, 29) == 0u)
                {
                    SET_GPR_U32(&invocation.context, 29, invocationStackTop());
                }
                owner->invocations.push_back(std::move(invocation));
            }
        }

        GuestThread *running = currentThread();
        assert(running != nullptr);
        if (running->resumeCompletion)
        {
            auto completion = std::move(running->resumeCompletion);
            running->resumeCompletion = {};
            try
            {
                completion(running->activeContext());
            }
            catch (const EeDispatcherTransfer &)
            {
            }
            if (m_currentThreadId == 0)
            {
                continue;
            }
        }
        R5900Context &context = running->activeContext();
        if (m_debugPublishCountdown == 0u)
        {
            copyMainContextToRuntime();
            publishSnapshot();
            m_debugPublishCountdown = kDebugPublishDispatchInterval - 1u;
        }
        else
        {
            --m_debugPublishCountdown;
        }

        publishDebugContext(context);

        if (context.pc == 0u)
        {
            if (!running->invocations.empty())
            {
                GuestInvocation completed = std::move(running->invocations.back());
                running->invocations.pop_back();
                if (completed.onComplete)
                {
                    try
                    {
                        completed.onComplete(completed.context, running->activeContext());
                    }
                    catch (const EeDispatcherTransfer &)
                    {
                    }
                }
                continue;
            }
            // Returning from the entry point is a normal exit, but a null call or corrupt $ra lands here too.
            if (running->id > 0)
                std::cerr << "[EeScheduler] thread " << running->id << " reached pc=0 from branch_pc=0x" << std::hex
                      << context.branch_pc << " ra=0x" << getRegU32(&context, 31) << std::dec
                      << "; treating as thread exit" << std::endl;
            makeDormant(*running);
            m_currentThreadId = 0;
            copyMainContextToRuntime();
            publishIdleDebugContext();
            publishSnapshot();
            continue;
        }

        // Queued invocations (interrupt handlers, alarms, GS/SIF callbacks) run in interrupt
        // context, which the EE only enters while Status.EIE is set: inside a DI ... EI critical
        // section they wait until the thread re-enables interrupts.
        if (!m_pendingInvocations.empty() && running->invocations.empty() &&
            ((running->activeContext().cop0_status & kCop0StatusEie) != 0u || s_noEieGate))
        {
            GuestInvocation invocation = std::move(m_pendingInvocations.front());
            m_pendingInvocations.pop_front();
            if (s_diagIrqTrace && m_vsyncTick >= 1656u && m_vsyncTick < 1660u)
                std::cerr << "[lcs-diag-inv] start on th" << running->id << " pc=0x" << std::hex << invocation.context.pc << std::dec << " at=" << m_eeCycle << std::endl;
            if (getRegU32(&invocation.context, 29) == 0u)
            {
                SET_GPR_U32(&invocation.context, 29, invocationStackTop());
            }
            running->invocations.push_back(std::move(invocation));
            continue;
        }

        if (!m_runtime.hasFunction(context.pc))
        {
            if (!running->invocations.empty())
            {
                context.pc = 0u;
            }
            else
            {
                m_runtime.reportMissingFunction(m_rdram,
                                                &context,
                                                context.pc,
                                                context.pc,
                                                PS2Runtime::GuestBranchKind::DirectJump,
                                                "EE scheduler");
                makeDormant(*running);
                m_currentThreadId = 0;
            }
            continue;
        }
        PS2Runtime::RecompiledFunction function = m_runtime.lookupFunction(context.pc);

        if (checkpointDue(kGuestDispatchCycles))
        {
            continue;
        }

        try
        {
            m_insideInterrupt = !running->invocations.empty() && running->invocations.back().kind == GuestInvocationKind::Interrupt;
            m_guestExecuting.store(true, std::memory_order_release);
            function(m_rdram, &context, &m_runtime);
            m_guestExecuting.store(false, std::memory_order_release);
            m_insideInterrupt = false;
        }
        catch (const EeDispatcherTransfer &)
        {
            m_guestExecuting.store(false, std::memory_order_release);
            m_insideInterrupt = false;
        }
        catch (...)
        {
            m_guestExecuting.store(false, std::memory_order_release);
            m_running.store(false, std::memory_order_release);
            publishSnapshot();
            throw;
        }

        processPendingEvents();
        // An EE interrupt handler runs to completion with interrupts masked; a thread
        // switch requested meanwhile (time slice, iWakeupThread, iSignalSema) takes effect
        // after it returns. Preempting mid-handler let another thread start a queued
        // handler (e.g. a DMAC end handler) before this one finished its bookkeeping.
        const GuestThread *runningNow = currentThread();
        const bool handlerInFlight = runningNow != nullptr && !runningNow->invocations.empty() &&
                                     runningNow->invocations.back().kind == GuestInvocationKind::Interrupt;
        if (m_rescheduleRequested && m_currentThreadId != 0 && !handlerInFlight)
        {
            GuestThread *preempted = currentThread();
            assert(preempted != nullptr);
            enqueueReady(*preempted, !m_timeSliceExpired);
            m_currentThreadId = 0;
            m_rescheduleRequested = false;
            m_timeSliceExpired = false;
        }
    }

    m_guestExecuting.store(false, std::memory_order_release);
    m_running.store(false, std::memory_order_release);
    copyMainContextToRuntime();
    publishSnapshot();
}

void EeScheduler::requestStop()
{
    m_stopRequested.store(true, std::memory_order_release);
    m_checkpointPending.store(true, std::memory_order_release);
    m_eventCv.notify_all();
}

void EeScheduler::postEvent(EeEvent event)
{
    if (event.type == EeEventType::Stop)
    {
        requestStop();
        return;
    }

    {
        std::lock_guard lock(m_eventMutex);
        m_events.push_back(event);
        m_checkpointPending.store(true, std::memory_order_release);
    }
    m_eventCv.notify_one();
}

bool EeScheduler::checkpointDue(uint32_t cycles) noexcept
{
    advanceGuestCycles(cycles);
    if (m_iopPendingEeCycles >= kIopBatchEeCycles)
    {
        flushIopCycles();
    }

    if (m_checkpointPending.load(std::memory_order_acquire) ||
        m_stopRequested.load(std::memory_order_acquire))
    {
        return true;
    }

    const uint64_t nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
    if (nextEventCycle != 0u && m_eeCycle >= nextEventCycle)
    {
        m_checkpointPending.store(true, std::memory_order_release);
        return true;
    }

    if (m_eeCycle < m_sliceEndCycle)
    {
        return false;
    }

    const GuestThread *running = currentThread();
    if (running != nullptr && hasReadyAtOrAbovePriority(running->currentPriority))
    {
        m_rescheduleRequested = true;
        m_timeSliceExpired = true;
        return true;
    }

    renewTimeSlice();
    return false;
}

std::string lcsDiagWritesNear(uint32_t lo, uint32_t hi); // [lcs-diag] ps2_iop_host.cpp
extern std::atomic<uint64_t> g_lcsDiagVif1Ops[128];
extern std::atomic<uint64_t> g_lcsDiagMscals;
std::atomic<uint64_t> g_lcsFnCount[8]; // [lcs-diag] TEMPORARY: entries into instrumented guest functions
extern std::atomic<uint64_t> g_lcsDiagXgkicks;

void EeScheduler::accountCycles(uint32_t cycles) noexcept
{
    advanceGuestCycles(cycles);
    flushIopCycles();
}

void EeScheduler::advanceGuestCycles(uint32_t cycles) noexcept
{
    if (ps2_control::Channel *control = ps2_control::active())
    {
        control->waitWhilePaused();
    }
    if (m_rdram && s_diagWatches)
    {
        // [lcs-diag] TEMPORARY: watch entity 0x1423090 (+0x00..+0x60) and list node 0x1376274 for changes.
        {
            struct Watch { uint32_t addr, size; uint8_t last[0x60]; bool init; };
            static Watch s_w[2] = {{0x17a0000u, 0x4u, {}, false}, {0x179ffc0u, 0x4u, {}, false}};
            static int s_logs = 0;
            static uint32_t s_ring[32][2] = {};
            static uint32_t s_ringPos = 0u;
            if (GuestThread *t = currentThread())
            {
                const uint32_t cpc = t->activeContext().pc;
                const uint32_t cra = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[31], 0));
                const uint32_t prev = (s_ringPos + 31u) & 31u;
                if (s_ring[prev][0] != cpc || s_ring[prev][1] != cra)
                {
                    s_ring[s_ringPos][0] = cpc;
                    s_ring[s_ringPos][1] = cra;
                    s_ringPos = (s_ringPos + 1u) & 31u;
                }
            }
            for (Watch &w : s_w)
            {
                if (!w.init)
                {
                    std::memcpy(w.last, m_rdram + w.addr, w.size);
                    w.init = true;
                    continue;
                }
                if (std::memcmp(w.last, m_rdram + w.addr, w.size) != 0 && m_vsyncTick < 3600u) std::memcpy(w.last, m_rdram + w.addr, w.size);
                else if (std::memcmp(w.last, m_rdram + w.addr, w.size) != 0 && s_logs < 400)
                {
                    ++s_logs;
                    uint32_t pc = 0u, ra = 0u;
                    if (GuestThread *t = currentThread())
                    {
                        pc = t->activeContext().pc;
                        ra = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[31], 0));
                    }
                    std::ostringstream o;
                    o << std::hex << "[lcs-diag-ewatch] vs=" << std::dec << m_vsyncTick << std::hex << " pc=0x" << pc << " ra=0x" << ra
                      << " 0x" << w.addr << ":";
                    for (uint32_t off = 0; off < w.size; off += 4)
                    {
                        uint32_t was, now;
                        std::memcpy(&was, w.last + off, 4);
                        std::memcpy(&now, m_rdram + w.addr + off, 4);
                        if (was != now)
                            o << " +" << off << " " << was << "->" << now;
                    }
                    o << " recent(pc/ra):";
                    for (uint32_t k = 0; k < 32u; ++k)
                    {
                        const uint32_t e = (s_ringPos + k) & 31u;
                        o << " " << s_ring[e][0] << "/" << s_ring[e][1];
                    }
                    if (s_logs <= 6)
                    {
                        o << "\n[lcs-diag-ewatch] dump 0x179ff80:";
                        for (uint32_t off = 0; off < 0x100u; off += 4)
                        {
                            uint32_t v;
                            std::memcpy(&v, m_rdram + 0x179ff80u + off, 4);
                            o << (off % 32 == 0 ? "\n  " : " ") << v;
                        }
                    }
                    std::cerr << o.str() << std::endl;
                    std::memcpy(w.last, m_rdram + w.addr, w.size);
                }
            }
        }
        // [lcs-diag] TEMPORARY: who sets the cWorldStream singleton pointer at 0x3CEF78?
        static uint32_t s_last = 0u;
        static uint32_t s_logs = 0u;
        uint32_t now;
        std::memcpy(&now, m_rdram + 0x3cef78u, 4);
        if (now != s_last && s_logs < 20u)
        {
            ++s_logs;
            uint32_t pc = 0u, ra = 0u;
            if (GuestThread *t = currentThread())
            {
                pc = t->activeContext().pc;
                ra = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[31], 0));
            }
            std::ostringstream o;
            o << std::hex << "[lcs-diag-wsptr] vs=" << std::dec << m_vsyncTick << std::hex << " pc=0x" << pc << " ra=0x" << ra
              << " 0x3cef78: 0x" << s_last << " -> 0x" << now;
            RUNTIME_LOG(o.str());
            s_last = now;
        }
    }
    if (m_rdram && s_diagWatches)
    {
        // [lcs-diag] TEMPORARY: watch pool descriptor 0x1FDFFE0 (16 bytes) and size-class entry 0x634250.
        static uint32_t s_desc[5];
        static bool s_init = false;
        static uint32_t s_logs = 0u;
        uint32_t now[5];
        std::memcpy(now, m_rdram + 0x1fdffe0u, 16);
        std::memcpy(now + 4, m_rdram + 0x634250u, 4);
        if (!s_init || (s_logs < 200u && std::memcmp(now, s_desc, sizeof(now)) != 0))
        {
            if (s_init)
            {
                ++s_logs;
                uint32_t pc = 0u, ra = 0u, sp = 0u;
                if (GuestThread *t = currentThread())
                {
                    pc = t->activeContext().pc;
                    ra = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[31], 0));
                    sp = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[29], 0));
                }
                std::ostringstream o;
                o << std::hex << "[lcs-diag-pool] vs=" << std::dec << m_vsyncTick << std::hex << " pc=0x" << pc << " ra=0x" << ra
                  << " sp=0x" << sp << " desc=" << now[0] << " " << now[1] << " " << now[2] << " " << now[3] << " class59=" << now[4];
                RUNTIME_LOG(o.str());
            }
            std::memcpy(s_desc, now, sizeof(now));
            s_init = true;
        }
    }
    if (m_rdram && s_diagWatches)
    {
        // [lcs-diag] TEMPORARY: watch LCS's shared "last CdStream read size" global (0x3D9AC0)
        static uint32_t s_lastSize = 0u;
        static uint32_t s_sizeLogs = 0u;
        uint32_t cur;
        std::memcpy(&cur, m_rdram + 0x3d9ac0u, 4);
        if (cur != s_lastSize && s_sizeLogs < 3000u)
        {
            ++s_sizeLogs;
            uint32_t pc = 0u, ra = 0u, tid = 0u, a0 = 0u, a1 = 0u, a2 = 0u;
            if (GuestThread *t = currentThread())
            {
                const R5900Context &c = t->activeContext();
                pc = c.pc;
                ra = static_cast<uint32_t>(_mm_extract_epi32(c.r[31], 0));
                a0 = static_cast<uint32_t>(_mm_extract_epi32(c.r[21], 0));
                a1 = static_cast<uint32_t>(_mm_extract_epi32(c.r[22], 0));
                a2 = static_cast<uint32_t>(_mm_extract_epi32(c.r[19], 0));
                tid = static_cast<uint32_t>(t->id);
            }
            std::ostringstream o;
            o << std::hex << "[lcs-diag-rdsize] vs=" << std::dec << m_vsyncTick << std::hex << " th=" << tid << " size 0x" << s_lastSize
              << " -> 0x" << cur << " pc=0x" << pc << " ra=0x" << ra << " handle(s5)=0x" << a0 << " buf(s6)=0x" << a1 << " len(s3)=0x" << a2;
            RUNTIME_LOG(o.str());
            s_lastSize = cur;
        }
    }
    if (m_rdram && s_diagWatches)
    {
        // [lcs-diag] TEMPORARY: watch the quadword at 0x1BE7EB8 (free-tree node that gets clobbered) and log
        // every change with the guest pc/ra.
        static uint8_t s_last[16];
        static bool s_init = false;
        static uint32_t s_logs = 0u;
        constexpr uint32_t kWatch = 0x6738c0u; // cWorldStream +0x140 (pending read)
        if (!s_init)
        {
            std::memcpy(s_last, m_rdram + kWatch, 16);
            s_init = true;
        }
        else if (s_logs < 400u && std::memcmp(s_last, m_rdram + kWatch, 16) != 0)
        {
            ++s_logs;
            uint32_t w[4];
            std::memcpy(w, m_rdram + kWatch, 16);
            uint32_t pc = 0u, ra = 0u, tid = 0u;
            if (GuestThread *t = currentThread())
            {
                pc = t->activeContext().pc;
                ra = static_cast<uint32_t>(_mm_extract_epi32(t->activeContext().r[31], 0));
                tid = static_cast<uint32_t>(t->id);
            }
            std::ostringstream o;
            o << std::hex << "[lcs-diag-watch] vs=" << std::dec << m_vsyncTick << " cyc=" << m_eeCycle << std::hex
              << " th=" << tid << " pc=0x" << pc << " ra=0x" << ra << " now=" << w[0] << " " << w[1] << " " << w[2] << " " << w[3];
            if (GuestThread *t = currentThread())
            {
                const R5900Context &c = t->activeContext();
                auto reg = [&](int i) { return static_cast<uint32_t>(_mm_extract_epi32(c.r[i], 0)); };
                auto rd = [&](uint32_t a) -> uint32_t {
                    const uint32_t ph = a & 0x1FFFFFFFu;
                    uint32_t v = 0xDEADDEADu;
                    if (ph + 4u <= PS2_RAM_SIZE)
                        std::memcpy(&v, m_rdram + ph, 4);
                    return v;
                };
                const uint32_t seq = reg(17), sp = reg(29);
                const uint32_t base = rd(seq + 4u);
                o << "\n[lcs-diag-watch]   r16(dst)=0x" << reg(16) << " r17(seq)=0x" << seq << " r18(i)=0x" << reg(18)
                  << " seq.flags/count=0x" << rd(seq) << " seq.base=0x" << base << " seq+8=0x" << rd(seq + 8u)
                  << " off1a4=0x" << rd(sp + 0x1a4u) << " n(sp+4c)=0x" << rd(sp + 0x4cu)
                  << " baseHdr(size,flags)=0x" << rd(base - 8u) << ",0x" << rd(base - 4u);
                if (pc == 0x14f7b8u)
                {
                    o << "\n[lcs-diag-watch]   stack@0x" << sp << ":";
                    for (uint32_t off = 0; off < 0xe0u; off += 4)
                        o << ((off % 32u) == 0u ? "\n[lcs-diag-watch]     " : " ") << "+" << off << "=" << rd(sp + off);
                    o << "\n[lcs-diag-watch]   regs:";
                    for (int i = 2; i < 32; ++i)
                        o << " r" << std::dec << i << std::hex << "=" << reg(i);
                }
            }
            RUNTIME_LOG(o.str());
            std::memcpy(s_last, w, 16);
        }
    }
    {
        // [lcs-diag] TEMPORARY: validate LCS's main heap free tree (root slot 0x634148) as the game runs and
        // report the first moment it breaks.
        static uint64_t s_nextCheck = 0u;
        static bool s_reported = false;
        if (s_diagWatches && !s_reported && m_eeCycle >= s_nextCheck && m_rdram)
        {
            s_nextCheck = m_eeCycle + 2000u;
            auto rd = [&](uint32_t a) -> uint32_t {
                const uint32_t p = a & 0x1FFFFFFFu;
                uint32_t v = 0xDEADDEADu;
                if (p + 4u <= PS2_RAM_SIZE)
                    std::memcpy(&v, m_rdram + p, 4);
                return v;
            };
            auto it = m_threads.find(1);
            const uint32_t pc = it != m_threads.end() ? it->second.activeContext().pc : 0u;
            const bool inAllocator = pc >= 0x14f600u && pc < 0x150700u;
            if (!inAllocator && rd(0x634148u) != 0u)
            {
                std::vector<std::pair<uint32_t, uint32_t>> todo{{rd(0x634148u), 0x634148u}};
                uint32_t count = 0u;
                while (!todo.empty() && count < 2000u)
                {
                    const auto [n, from] = todo.back();
                    todo.pop_back();
                    if (n == 0u)
                        continue;
                    ++count;
                    const uint32_t back = rd(n + 0x10u);
                    if (n < 0x100000u || n >= 0x2000000u || back != from)
                    {
                        s_reported = true;
                        const R5900Context &c = it->second.activeContext();
                        std::ostringstream o;
                        o << std::hex << "[lcs-diag-heapcheck] BROKEN at eeCycle=" << std::dec << m_eeCycle << " vs=" << m_vsyncTick
                          << std::hex << " pc=0x" << pc << " ra=0x" << static_cast<uint32_t>(_mm_extract_epi32(c.r[31], 0))
                          << " node=0x" << n << " fromSlot=0x" << from << " back=0x" << back << " parentNode=0x" << (from & ~0xFu) - 8u
                          << "\n[lcs-diag-heapcheck] regs:";
                        for (int i : {3, 4, 5, 6, 7, 8, 16, 17, 18, 19, 20, 21, 22, 29})
                            o << " r" << std::dec << i << std::hex << "=0x" << static_cast<uint32_t>(_mm_extract_epi32(c.r[i], 0));
                        o << "\n[lcs-diag-heapcheck] stack code ptrs:";
                        const uint32_t sp = static_cast<uint32_t>(_mm_extract_epi32(c.r[29], 0));
                        for (uint32_t off = 0; off < 0x300u; off += 4)
                        {
                            const uint32_t v = rd(sp + off);
                            if (v >= 0x100000u && v < 0x3865f0u && (v & 3u) == 0u)
                                o << " sp+" << off << "=0x" << v;
                        }
                        o << "\n[lcs-diag-heapcheck] stream struct(r17):";
                        for (uint32_t off = 0; off < 0x18u; off += 4)
                            o << " 0x" << rd(static_cast<uint32_t>(_mm_extract_epi32(c.r[17], 0)) + off);
                        o << "\n[lcs-diag-heapcheck] slot owner words:";
                        for (uint32_t off = 0; off < 0x20u; off += 4)
                            o << " 0x" << rd((from & ~0x7u) - 8u + off);
                        o << "\n[lcs-diag-heapcheck] IOP writes near slot:" << lcsDiagWritesNear((from & 0x1FFFFFFFu) - 0x10000u, (from & 0x1FFFFFFFu) + 0x10000u);
                        o << "\n[lcs-diag-heapcheck] IOP writes over node 0x" << n << ":" << lcsDiagWritesNear(n & 0x1FFFFFFFu, (n & 0x1FFFFFFFu) + 0x18u);
                        RUNTIME_LOG(o.str());
                        break;
                    }
                    todo.push_back({rd(n + 8u), n + 8u});
                    todo.push_back({rd(n + 0xCu), n + 0xCu});
                }
            }
        }
    }
    const uint64_t elapsed = std::max<uint64_t>(1u, cycles);
    m_eeCycle += elapsed;
    m_pendingEeTimerInterrupts |= m_runtime.memory().advanceEeTimers(elapsed);
    m_iopPendingEeCycles += elapsed;
    if (m_pendingEeTimerInterrupts != 0u)
    {
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::flushIopCycles() noexcept
{
    if (m_iopPendingEeCycles == 0u)
    {
        return;
    }
    const uint64_t pending = m_iopPendingEeCycles;
    m_iopPendingEeCycles = 0u;
    m_runtime.advanceIopEeCycles(pending);
}

bool EeScheduler::isExecutingGuest() const noexcept
{
    return m_guestExecuting.load(std::memory_order_acquire);
}

void EeScheduler::setupCurrentThread(uint32_t stack, uint32_t stackSize, uint32_t gp)
{
    assertExecutor();
    GuestThread *target = currentThread();
    if (!target)
    {
        return;
    }

    target->stack = stack;
    target->stackSize = stackSize;
    target->gp = gp;
    publishSnapshot();
}

int EeScheduler::createThread(const EeThreadCreateParams &params)
{
    assertExecutor();
    if (params.priority < 1 || params.priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }

    const int id = allocateThreadId();
    if (id == 0)
    {
        return KE_ERROR;
    }

    GuestThread thread{};
    thread.id = id;
    thread.entry = params.entry;
    thread.stack = params.stack;
    thread.stackSize = params.stackSize;
    thread.gp = params.gp;
    thread.attr = params.attr;
    thread.option = params.option;
    thread.initialPriority = params.priority;
    thread.currentPriority = params.priority;
    thread.status = EeThreadStatus::Dormant;
    m_threads.emplace(id, std::move(thread));
    publishSnapshot();
    return id;
}

int EeScheduler::deleteThread(int id, uint32_t &ownedStack)
{
    assertExecutor();
    ownedStack = 0;
    if (id <= kMainThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    auto it = m_threads.find(id);
    if (it == m_threads.end())
    {
        return KE_UNKNOWN_THID;
    }
    if (it->second.status != EeThreadStatus::Dormant)
    {
        return KE_NOT_DORMANT;
    }
    if (it->second.ownsStack)
    {
        ownedStack = it->second.stack;
    }
    m_threads.erase(it);
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::startThread(int id, uint32_t arg, const R5900Context &caller, bool interruptSafe)
{
    assertExecutor();
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status != EeThreadStatus::Dormant)
    {
        return KE_NOT_DORMANT;
    }

    target->context = R5900Context{};
    target->context.pc = target->entry;
    target->arg = arg;
    target->suspendCount = 0;
    target->wakeupCount = 0;
    target->wait = {};
    SET_GPR_U32(&target->context, 4, arg);
    SET_GPR_U32(&target->context, 28, target->gp != 0u ? target->gp : getRegU32(&caller, 28));
    const uint32_t stackTop = target->stack != 0u
                                  ? (target->stack + target->stackSize) & ~0xFu
                                  : getRegU32(&caller, 29);
    SET_GPR_U32(&target->context, 29, stackTop);
    SET_GPR_U32(&target->context, 31, 0u);
    enqueueReady(*target);
    requestPreemptionIfHigher(*target, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

[[noreturn]] void EeScheduler::exitCurrent(bool deleteThreadRecord)
{
    assertExecutor();
    GuestThread *exiting = currentThread();
    assert(exiting != nullptr);
    const int id = exiting->id;
    const uint32_t ownedStack = deleteThreadRecord && exiting->ownsStack ? exiting->stack : 0u;
    makeDormant(*exiting);
    m_currentThreadId = 0;
    if (deleteThreadRecord && id != kMainThreadId)
    {
        m_threads.erase(id);
    }
    if (ownedStack != 0u)
    {
        m_runtime.guestFree(ownedStack);
    }
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

int EeScheduler::terminateThread(int id, uint32_t &ownedStack, bool interruptSafe)
{
    assertExecutor();
    ownedStack = 0;
    if (id == 0 || id == m_currentThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }
    if (target->ownsStack)
    {
        ownedStack = target->stack;
        target->ownsStack = false;
    }
    makeDormant(*target);
    (void)interruptSafe;
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::suspendThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }

    ++target->suspendCount;
    switch (target->status)
    {
    case EeThreadStatus::Running:
        target->status = EeThreadStatus::Suspended;
        m_currentThreadId = 0;
        m_rescheduleRequested = true;
        break;
    case EeThreadStatus::Ready:
        removeReady(*target);
        target->status = EeThreadStatus::Suspended;
        break;
    case EeThreadStatus::Waiting:
        target->status = EeThreadStatus::WaitingSuspended;
        break;
    case EeThreadStatus::WaitingSuspended:
    case EeThreadStatus::Suspended:
        break;
    case EeThreadStatus::Dormant:
        break;
    }
    if (interruptSafe && m_insideInterrupt)
    {
        m_rescheduleRequested = true;
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::resumeThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->suspendCount == 0)
    {
        return KE_NOT_SUSPEND;
    }
    --target->suspendCount;
    if (target->suspendCount != 0)
    {
        return KE_OK;
    }
    if (target->status == EeThreadStatus::WaitingSuspended)
    {
        target->status = EeThreadStatus::Waiting;
    }
    else if (target->status == EeThreadStatus::Suspended)
    {
        enqueueReady(*target);
        requestPreemptionIfHigher(*target, interruptSafe);
    }
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::sleepCurrent()
{
    assertExecutor();
    GuestThread *self = currentThread();
    assert(self != nullptr);
    if (self->wakeupCount != 0u)
    {
        --self->wakeupCount;
        setReturnS32(&self->activeContext(), KE_OK);
        return;
    }
    blockCurrent(EeWaitState{EeWaitReason::Sleep, std::monostate{}});
}

int EeScheduler::wakeupThread(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0 || id == m_currentThreadId)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status == EeThreadStatus::Dormant)
    {
        return KE_DORMANT;
    }
    if ((target->status == EeThreadStatus::Waiting || target->status == EeThreadStatus::WaitingSuspended) &&
        target->wait.reason == EeWaitReason::Sleep)
    {
        makeReady(*target, KE_OK, interruptSafe);
    }
    else
    {
        ++target->wakeupCount;
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::cancelWakeup(int id)
{
    assertExecutor();
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    const int old = static_cast<int>(target->wakeupCount);
    target->wakeupCount = 0;
    publishSnapshot();
    return old;
}

int EeScheduler::changePriority(int id, int priority, bool interruptSafe, int &oldPriority)
{
    assertExecutor();
    if (priority < 1 || priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }
    if (id == 0)
    {
        id = m_currentThreadId;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    oldPriority = target->currentPriority;
    if (target->status == EeThreadStatus::Ready)
    {
        removeReady(*target);
        target->currentPriority = priority;
        enqueueReady(*target);
        requestPreemptionIfHigher(*target, interruptSafe);
    }
    else
    {
        target->currentPriority = priority;
        if (target->status == EeThreadStatus::Running)
        {
            for (int p = 0; p < target->currentPriority; ++p)
            {
                if (!m_readyQueues[p].empty())
                {
                    m_rescheduleRequested = true;
                    break;
                }
            }
        }
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::rotateReadyQueue(int priority, bool interruptSafe)
{
    assertExecutor();
    if (priority == 0)
    {
        const GuestThread *self = currentThread();
        priority = self ? self->currentPriority : 0;
    }
    if (priority < 0 || priority >= kPriorityCount)
    {
        return KE_ILLEGAL_PRIORITY;
    }

    GuestThread *self = currentThread();
    if (self && self->currentPriority == priority)
    {
        enqueueReady(*self);
        m_currentThreadId = 0;
        m_rescheduleRequested = true;
    }
    else
    {
        auto &queue = m_readyQueues[priority];
        if (queue.size() > 1u)
        {
            const int head = queue.front();
            queue.pop_front();
            queue.push_back(head);
        }
    }
    (void)interruptSafe;
    // A kernel call plus ready-queue switch costs the EE a few microseconds. Charge it,
    // or threads that idle by yielding to each other (LCS's movie player, decoder and
    // idle thread all spin on RotateThreadReadyQueue(1)) burn host time while emulated
    // time - and with it every cycle-scheduled VBlank - barely advances.
    constexpr uint32_t kRotateReadyQueueCycles = 2048u;
    advanceGuestCycles(kRotateReadyQueueCycles);
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::releaseWait(int id, bool interruptSafe)
{
    assertExecutor();
    if (id == 0)
    {
        return KE_ILLEGAL_THID;
    }
    GuestThread *target = thread(id);
    if (!target)
    {
        return KE_UNKNOWN_THID;
    }
    if (target->status != EeThreadStatus::Waiting && target->status != EeThreadStatus::WaitingSuspended)
    {
        return KE_NOT_WAIT;
    }
    removeFromWaitObject(*target);
    makeReady(*target, KE_RELEASE_WAIT, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::transferIfRequested(bool interruptSafe)
{
    assertExecutor();
    if (interruptSafe || m_insideInterrupt || !m_rescheduleRequested)
    {
        return;
    }
    if (m_currentThreadId != 0)
    {
        GuestThread *self = currentThread();
        assert(self != nullptr);
        enqueueReady(*self, true);
        m_currentThreadId = 0;
    }
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

int EeScheduler::createSemaphore(int initCount, int maxCount, uint32_t attr, uint32_t option)
{
    assertExecutor();
    if (maxCount <= 0 || initCount < 0 || initCount > maxCount)
    {
        return KE_ERROR;
    }
    const int id = allocatePositiveId(m_nextSemaphoreId, m_semaphores);
    if (id == 0)
    {
        return KE_ERROR;
    }
    EeSemaphore semaphore{};
    semaphore.id = id;
    semaphore.count = initCount;
    semaphore.maxCount = maxCount;
    semaphore.initCount = initCount;
    semaphore.attr = attr;
    semaphore.option = option;
    m_semaphores.emplace(id, std::move(semaphore));
    {
        // [lcs-diag] TEMPORARY: who calls DelayThread (0x37E2B0)? It saves the caller's ra at sp+0x40.
        const GuestThread *self = currentThread();
        if (self && m_rdram)
        {
            const R5900Context &c = self->activeContext();
            const uint32_t ra = getRegU32(&c, 31);
            uint32_t caller = 0u, usec = 0u;
            const uint32_t sp = getRegU32(&c, 29) & 0x1FFFFFFFu;
            if (ra == 0x37E300u && sp + 0x44u <= PS2_RAM_SIZE)
            {
                std::memcpy(&caller, m_rdram + sp + 0x40u, 4);
                usec = getRegU32(&c, 17);
            }
            static std::map<std::pair<uint32_t, uint32_t>, uint32_t> s_counts;
            const uint32_t n = ++s_counts[{ra, caller}];
            if (n == 1u || (n % 500u) == 0u)
                RUNTIME_LOG("[lcs-diag-sema] create thread=" << self->id << " ra=0x" << std::hex << ra
                            << " delayCaller=0x" << caller << std::dec << " usec=" << usec << " count=" << n
                            << " vsync=" << m_vsyncTick);
        }
    }
    publishSnapshot();
    return id;
}

int EeScheduler::deleteSemaphore(int id, bool interruptSafe)
{
    assertExecutor();
    auto it = m_semaphores.find(id);
    if (it == m_semaphores.end())
    {
        return KE_UNKNOWN_SEMID;
    }
    std::deque<int> waiters = std::move(it->second.waiters);
    m_semaphores.erase(it);
    for (const int threadId : waiters)
    {
        if (GuestThread *waiter = thread(threadId))
        {
            makeReady(*waiter, KE_WAIT_DELETE, interruptSafe);
        }
    }
    publishSnapshot();
    return id;
}

int EeScheduler::signalSemaphore(int id, bool interruptSafe)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        return KE_UNKNOWN_SEMID;
    }
    if (!object->waiters.empty())
    {
        const int waiterId = object->waiters.front();
        object->waiters.pop_front();
        GuestThread *waiter = thread(waiterId);
        assert(waiter != nullptr);
        makeReady(*waiter, id, interruptSafe);
        publishSnapshot();
        return id;
    }
    if (object->count == object->maxCount)
    {
        return KE_SEMA_OVF;
    }
    ++object->count;
    publishSnapshot();
    return id;
}

int EeScheduler::pollSemaphore(int id)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        return KE_UNKNOWN_SEMID;
    }
    if (object->count == 0)
    {
        return KE_SEMA_ZERO;
    }
    --object->count;
    publishSnapshot();
    return id;
}

void EeScheduler::waitSemaphore(int id)
{
    assertExecutor();
    EeSemaphore *object = semaphore(id);
    if (!object)
    {
        GuestThread *self = currentThread();
        assert(self != nullptr);
        setReturnS32(&self->activeContext(), KE_UNKNOWN_SEMID);
        return;
    }
    if (object->count != 0)
    {
        --object->count;
        GuestThread *self = currentThread();
        assert(self != nullptr);
        setReturnS32(&self->activeContext(), id);
        publishSnapshot();
        return;
    }
    GuestThread *self = currentThread();
    assert(self != nullptr);
    {
        // [lcs-diag] TEMPORARY: first block per (thread, sema, caller)
        static std::set<std::tuple<int, int, uint32_t>> s_seen;
        const uint32_t ra = getRegU32(&self->activeContext(), 31);
        if (s_seen.insert({self->id, id, ra}).second)
            RUNTIME_LOG("[lcs-diag-sema] block thread=" << self->id << " sema=" << id << " ra=0x" << std::hex << ra << std::dec
                        << " vsync=" << m_vsyncTick);
    }
    object->waiters.push_back(self->id);
    blockCurrent(EeWaitState{EeWaitReason::Semaphore, EeSemaphoreWait{id}});
}

int EeScheduler::createEventFlag(uint32_t initialBits, uint32_t attr, uint32_t option)
{
    assertExecutor();
    const int id = allocatePositiveId(m_nextEventFlagId, m_eventFlags);
    if (id == 0)
    {
        return KE_ERROR;
    }
    EeEventFlag flag{};
    flag.id = id;
    flag.attr = attr;
    flag.option = option;
    flag.initBits = initialBits;
    flag.bits = initialBits;
    m_eventFlags.emplace(id, std::move(flag));
    publishSnapshot();
    return id;
}

int EeScheduler::deleteEventFlag(int id, bool interruptSafe)
{
    assertExecutor();
    auto it = m_eventFlags.find(id);
    if (it == m_eventFlags.end())
    {
        return KE_UNKNOWN_EVFID;
    }
    std::deque<int> waiters = std::move(it->second.waiters);
    m_eventFlags.erase(it);
    for (const int threadId : waiters)
    {
        if (GuestThread *waiter = thread(threadId))
        {
            makeReady(*waiter, KE_WAIT_DELETE, interruptSafe);
        }
    }
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::setEventFlag(int id, uint32_t bits, bool interruptSafe)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    flag->bits |= bits;
    finishEventWaiters(*flag, interruptSafe);
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::clearEventFlag(int id, uint32_t mask)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    flag->bits &= mask;
    publishSnapshot();
    return KE_OK;
}

int EeScheduler::pollEventFlag(int id, uint32_t bits, uint32_t mode, uint32_t &observedBits)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    if (!flag)
    {
        return KE_UNKNOWN_EVFID;
    }
    if (!eventCondition(flag->bits, bits, mode))
    {
        return KE_EVF_COND;
    }
    observedBits = flag->bits;
    if ((mode & WEF_CLEAR_ALL) != 0u)
    {
        flag->bits = 0;
    }
    else if ((mode & WEF_CLEAR) != 0u)
    {
        flag->bits &= ~bits;
    }
    publishSnapshot();
    return KE_OK;
}

void EeScheduler::waitEventFlag(int id, uint32_t bits, uint32_t mode, uint32_t resultAddress)
{
    assertExecutor();
    EeEventFlag *flag = eventFlag(id);
    GuestThread *self = currentThread();
    assert(self != nullptr);
    if (!flag)
    {
        setReturnS32(&self->activeContext(), KE_UNKNOWN_EVFID);
        return;
    }
    if (eventCondition(flag->bits, bits, mode))
    {
        const uint32_t observed = flag->bits;
        writeGuestU32(resultAddress, observed);
        if ((mode & WEF_CLEAR_ALL) != 0u)
        {
            flag->bits = 0;
        }
        else if ((mode & WEF_CLEAR) != 0u)
        {
            flag->bits &= ~bits;
        }
        setReturnS32(&self->activeContext(), KE_OK);
        publishSnapshot();
        return;
    }
    flag->waiters.push_back(self->id);
    blockCurrent(EeWaitState{EeWaitReason::EventFlag,
                             EeEventFlagWait{id, bits, mode, resultAddress}});
}

int EeScheduler::setAlarm(uint16_t ticks,
                          uint32_t handler,
                          uint32_t argument,
                          uint32_t gp,
                          uint32_t sp)
{
    assertExecutor();
    if (handler == 0u || !m_runtime.hasFunction(handler))
    {
        return KE_ERROR;
    }
    const int id = allocatePositiveId(m_nextAlarmId, m_alarms);
    if (id == 0)
    {
        return KE_ERROR;
    }
    m_alarms.emplace(id, EeAlarm{id, ticks, handler, argument, gp, sp});
    const uint64_t tickCount = ticks == 0u ? 1u : static_cast<uint64_t>(ticks);
    if (std::getenv("PS2X_IOP_THREADS")) // [lcs-diag] TEMPORARY
        std::cerr << "[lcs-diag-alarm] set id=" << id << " ticks=" << ticks << " at=" << m_eeCycle << " due=" << (m_eeCycle + tickCount * kAlarmTickCycles) << std::endl;
    scheduleEvent(m_eeCycle + tickCount * kAlarmTickCycles,
                  std::chrono::steady_clock::now() + std::chrono::microseconds(tickCount * kAlarmTickMicroseconds),
                  EeEvent{EeEventType::Alarm, static_cast<uint32_t>(id), 0});
    return id;
}

int EeScheduler::cancelAlarm(int id)
{
    assertExecutor();
    if (m_alarms.erase(id) == 0u)
    {
        return KE_ERROR;
    }
    {
        std::lock_guard lock(m_eventMutex);
        std::erase_if(m_deadlines, [id](const ScheduledEvent &scheduled)
                      { return scheduled.event.type == EeEventType::Alarm &&
                               scheduled.event.id == static_cast<uint32_t>(id); });
        updateNextDeadline();
    }
    return KE_OK;
}

void EeScheduler::queueInvocation(GuestInvocation invocation)
{
    assertExecutor();
    invocation.sequence = ++m_invocationSequence;
    m_pendingInvocations.push_back(std::move(invocation));
    m_checkpointPending.store(true, std::memory_order_release);
}

[[noreturn]] void EeScheduler::invokeCurrent(GuestInvocation invocation)
{
    assertExecutor();
    GuestThread *owner = currentThread();
    assert(owner != nullptr);
    if (getRegU32(&invocation.context, 29) == 0u)
    {
        SET_GPR_U32(&invocation.context, 29, invocationStackTop());
    }
    invocation.sequence = ++m_invocationSequence;
    owner->invocations.push_back(std::move(invocation));
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

[[noreturn]] void EeScheduler::invokeCurrentSequence(std::vector<GuestInvocation> invocations)
{
    assertExecutor();
    GuestThread *owner = currentThread();
    assert(owner != nullptr);
    assert(!invocations.empty());
    for (auto it = invocations.rbegin(); it != invocations.rend(); ++it)
    {
        if (getRegU32(&it->context, 29) == 0u)
        {
            SET_GPR_U32(&it->context, 29, invocationStackTop());
        }
        it->sequence = ++m_invocationSequence;
        owner->invocations.push_back(std::move(*it));
    }
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

bool EeScheduler::hasInvocation(GuestInvocationKind kind, uint64_t tag) const
{
    const GuestThread *owner = currentThread();
    if (!owner)
    {
        return false;
    }
    return std::any_of(owner->invocations.begin(), owner->invocations.end(),
                       [kind, tag](const GuestInvocation &invocation)
                       {
                           return invocation.kind == kind && invocation.tag == tag;
                       });
}

uint32_t EeScheduler::invocationStackTop()
{
    assertExecutor();
    const GuestThread *owner = currentThread();
    if (!owner)
    {
        throw std::logic_error("EE invocation stack requested without a current guest context");
    }
    const size_t depth = owner ? owner->invocations.size() : 0u;
    const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(owner->id)) << 32u) |
                         static_cast<uint32_t>(depth);
    const auto existing = m_invocationStackTops.find(key);
    if (existing != m_invocationStackTops.end())
    {
        return existing->second;
    }
    constexpr uint32_t kInvocationStackSize = 0x4000u;
    const uint32_t top = m_runtime.reserveAsyncCallbackStack(kInvocationStackSize, 16u);
    if (top == 0u)
    {
        throw std::runtime_error("EE invocation stack space exhausted");
    }
    m_invocationStackTops.emplace(key, top);
    return top;
}

int EeScheduler::addIrqHandler(bool dmac,
                               uint32_t cause,
                               uint32_t handler,
                               bool append,
                               uint32_t argument,
                               uint32_t gp,
                               uint32_t sp)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    int &nextId = dmac ? m_nextDmacHandlerId : m_nextIntcHandlerId;
    const int id = allocatePositiveId(nextId, handlers);
    if (id == 0)
    {
        return KE_ERROR;
    }
    int &head = dmac ? m_dmacHeadOrder : m_intcHeadOrder;
    int &tail = dmac ? m_dmacTailOrder : m_intcTailOrder;
    handlers.emplace(id,
                     EeIrqHandler{id,
                                  cause,
                                  handler,
                                  argument,
                                  gp,
                                  sp,
                                  true,
                                  append ? ++tail : --head});
    return id;
}

int EeScheduler::removeIrqHandler(bool dmac, uint32_t cause, int id)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    auto it = handlers.find(id);
    if (it != handlers.end() && it->second.cause == cause)
    {
        handlers.erase(it);
    }
    return KE_OK;
}

int EeScheduler::setIrqHandlerEnabled(bool dmac, int id, bool enabled)
{
    assertExecutor();
    auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    auto it = handlers.find(id);
    if (it != handlers.end())
    {
        it->second.enabled = enabled;
    }
    return KE_OK;
}

int EeScheduler::setIrqCauseEnabled(bool dmac, uint32_t cause, bool enabled)
{
    assertExecutor();
    if (cause < 32u)
    {
        uint32_t &mask = dmac ? m_enabledDmacMask : m_enabledIntcMask;
        if (enabled)
        {
            mask |= 1u << cause;
        }
        else
        {
            mask &= ~(1u << cause);
        }
    }
    return KE_OK;
}

void EeScheduler::dispatchIrq(bool dmac, uint32_t cause)
{
    assertExecutor();
    const uint32_t mask = dmac ? m_enabledDmacMask : m_enabledIntcMask;
    if (cause < 32u && (mask & (1u << cause)) == 0u)
    {
        return;
    }
    const auto &handlers = dmac ? m_dmacHandlers : m_intcHandlers;
    std::vector<EeIrqHandler> matching;
    for (const auto &[id, handler] : handlers)
    {
        (void)id;
        if (handler.enabled && handler.cause == cause && handler.handler != 0u &&
            m_runtime.hasFunction(handler.handler))
        {
            matching.push_back(handler);
        }
    }
    std::sort(matching.begin(), matching.end(), [](const EeIrqHandler &left, const EeIrqHandler &right)
              { return left.order < right.order; });
    for (const EeIrqHandler &handler : matching)
    {
        GuestInvocation invocation{};
        invocation.kind = GuestInvocationKind::Interrupt;
        invocation.context.pc = handler.handler;
        SET_GPR_U32(&invocation.context, 4, cause);
        SET_GPR_U32(&invocation.context, 5, handler.argument);
        SET_GPR_U32(&invocation.context, 28, handler.gp);
        SET_GPR_U32(&invocation.context, 29, 0u);
        SET_GPR_U32(&invocation.context, 31, 0u);
        queueInvocation(std::move(invocation));
    }
}

void EeScheduler::setVSyncFlag(uint32_t flagAddress, uint32_t tickAddress)
{
    assertExecutor();
    m_vsyncFlagAddress = flagAddress;
    m_vsyncTickAddress = tickAddress;
    writeGuestU32(flagAddress, 0u);
    if (tickAddress != 0u)
    {
        const uint32_t physical = tickAddress & 0x1FFFFFFFu;
        if (m_rdram && physical <= PS2_RAM_SIZE - sizeof(uint64_t))
        {
            const uint64_t zero = 0u;
            std::memcpy(m_rdram + physical, &zero, sizeof(zero));
        }
    }
}

uint64_t EeScheduler::currentVSyncTick() const noexcept
{
    return m_vsyncTick;
}

uint32_t EeScheduler::setGsVSyncCallback(uint32_t callback, uint32_t gp, uint32_t sp)
{
    assertExecutor();
    (void)sp;
    const uint32_t previous = m_gsVSyncCallback;
    m_gsVSyncCallback = callback;
    m_gsVSyncCallbackGp = gp;
    m_gsVSyncCallbackSp = 0u;
    return previous;
}

[[noreturn]] void EeScheduler::waitVSync(uint64_t afterTick, int fixedResult, std::function<void(R5900Context &)> completion)
{
    blockCurrent(EeWaitState{
        EeWaitReason::VSync,
        EeVSyncWait{afterTick, fixedResult},
        std::move(completion)});
}

void EeScheduler::completeVSync(uint64_t tick)
{
    assertExecutor();
    std::vector<int> completed;
    for (const auto &[id, candidate] : m_threads)
    {
        if ((candidate.status == EeThreadStatus::Waiting || candidate.status == EeThreadStatus::WaitingSuspended) &&
            candidate.wait.reason == EeWaitReason::VSync &&
            std::get<EeVSyncWait>(candidate.wait.payload).afterTick < tick)
        {
            completed.push_back(id);
        }
    }
    std::sort(completed.begin(), completed.end());
    for (const int id : completed)
    {
        GuestThread *waiter = thread(id);
        assert(waiter != nullptr);
        const EeVSyncWait wait = std::get<EeVSyncWait>(waiter->wait.payload);
        const int result = wait.fixedResult >= 0
                               ? wait.fixedResult
                               : static_cast<int>((tick - 1u) & 1u);
        makeReady(*waiter, result, false);
    }
    publishSnapshot();
}

void EeScheduler::completeExternalWait(uint32_t type, uint64_t token, int result)
{
    assertExecutor();
    std::vector<int> completed;
    for (const auto &[id, candidate] : m_threads)
    {
        if ((candidate.status != EeThreadStatus::Waiting && candidate.status != EeThreadStatus::WaitingSuspended) ||
            (candidate.wait.reason != EeWaitReason::External &&
             candidate.wait.reason != EeWaitReason::Mpeg))
        {
            continue;
        }
        const auto &external = std::get<EeExternalWait>(candidate.wait.payload);
        if (external.type == type && external.token == token)
        {
            completed.push_back(id);
        }
    }
    std::sort(completed.begin(), completed.end());
    for (const int id : completed)
    {
        GuestThread *waiter = thread(id);
        assert(waiter != nullptr);
        makeReady(*waiter, result, false);
    }
    publishSnapshot();
}

[[noreturn]] void EeScheduler::waitExternal(EeWaitReason reason,
                                            uint32_t type,
                                            uint64_t token,
                                            std::function<void(R5900Context &)> completion)
{
    EeWaitState wait{reason, EeExternalWait{type, token}, std::move(completion)};
    blockCurrent(std::move(wait));
}

GuestThread *EeScheduler::thread(int id)
{
    auto it = m_threads.find(id);
    return it == m_threads.end() ? nullptr : &it->second;
}

const GuestThread *EeScheduler::thread(int id) const
{
    auto it = m_threads.find(id);
    return it == m_threads.end() ? nullptr : &it->second;
}

EeSemaphore *EeScheduler::semaphore(int id)
{
    auto it = m_semaphores.find(id);
    return it == m_semaphores.end() ? nullptr : &it->second;
}

const EeSemaphore *EeScheduler::semaphore(int id) const
{
    auto it = m_semaphores.find(id);
    return it == m_semaphores.end() ? nullptr : &it->second;
}

EeEventFlag *EeScheduler::eventFlag(int id)
{
    auto it = m_eventFlags.find(id);
    return it == m_eventFlags.end() ? nullptr : &it->second;
}

const EeEventFlag *EeScheduler::eventFlag(int id) const
{
    auto it = m_eventFlags.find(id);
    return it == m_eventFlags.end() ? nullptr : &it->second;
}

GuestThread *EeScheduler::currentThread()
{
    return thread(m_currentThreadId);
}

const GuestThread *EeScheduler::currentThread() const
{
    return thread(m_currentThreadId);
}

int EeScheduler::currentThreadId() const noexcept
{
    return m_currentThreadId;
}

R5900Context *EeScheduler::currentContext()
{
    GuestThread *self = currentThread();
    return self ? &self->activeContext() : nullptr;
}

uint8_t *EeScheduler::rdram() const noexcept
{
    return m_rdram;
}

void EeScheduler::bindMainContextForSyscall(R5900Context &ctx, uint8_t *rdram)
{
    if (m_executorThread == std::thread::id{})
    {
        reset(rdram, ctx);
        GuestThread *main = selectReady();
        assert(main != nullptr);
        makeRunning(*main);
        return;
    }
    assertExecutor();
    m_rdram = rdram;
    if (m_currentThreadId == 0)
    {
        GuestThread *main = thread(kMainThreadId);
        assert(main != nullptr);
        assert(main->status == EeThreadStatus::Ready);
        removeReady(*main);
        makeRunning(*main);
    }
}

EeKernelSnapshot EeScheduler::snapshot() const
{
    std::lock_guard lock(m_snapshotMutex);
    return m_snapshot;
}

void EeScheduler::publishSnapshot()
{
    EeKernelSnapshot next{};
    next.sequence = ++m_snapshotSequence;
    next.eeCycle = m_eeCycle;
    next.sliceEndCycle = m_sliceEndCycle;
    next.nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
    next.runningThreadId = m_currentThreadId;
    next.threads.reserve(m_threads.size());
    for (const auto &[id, item] : m_threads)
    {
        if (id < 0)
        {
            continue;
        }
        EeThreadSnapshot snapshot{};
        snapshot.id = id;
        const R5900Context &context = item.activeContext();
        snapshot.pc = context.pc;
        snapshot.ra = getRegU32(&context, 31);
        snapshot.sp = getRegU32(&context, 29);
        snapshot.contextGp = getRegU32(&context, 28);
        snapshot.entry = item.entry;
        snapshot.stack = item.stack;
        snapshot.stackSize = item.stackSize;
        snapshot.gp = item.gp;
        snapshot.initialPriority = item.initialPriority;
        snapshot.currentPriority = item.currentPriority;
        snapshot.status = item.status;
        snapshot.waitReason = item.wait.reason;
        snapshot.waitId = waitObjectId(item.wait);
        snapshot.suspendCount = item.suspendCount;
        snapshot.wakeupCount = item.wakeupCount;
        snapshot.invocationDepth = static_cast<uint32_t>(item.invocations.size());
        next.threads.push_back(snapshot);
    }
    std::sort(next.threads.begin(), next.threads.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    next.semaphores.reserve(m_semaphores.size());
    for (const auto &[id, item] : m_semaphores)
    {
        next.semaphores.push_back(EeSemaphoreSnapshot{id,
                                                      item.count,
                                                      item.maxCount,
                                                      static_cast<uint32_t>(item.waiters.size())});
    }
    std::sort(next.semaphores.begin(), next.semaphores.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    next.eventFlags.reserve(m_eventFlags.size());
    for (const auto &[id, item] : m_eventFlags)
    {
        next.eventFlags.push_back(EeEventFlagSnapshot{id,
                                                      item.bits,
                                                      item.initBits,
                                                      item.attr,
                                                      static_cast<uint32_t>(item.waiters.size())});
    }
    std::sort(next.eventFlags.begin(), next.eventFlags.end(), [](const auto &left, const auto &right)
              { return left.id < right.id; });
    {
        std::lock_guard lock(m_snapshotMutex);
        m_snapshot = std::move(next);
    }
}

void EeScheduler::assertExecutor() const
{
    assert(m_executorThread == std::this_thread::get_id());
}

int EeScheduler::allocateThreadId()
{
    for (int attempts = 0; attempts <= kLastThreadId - kFirstThreadId; ++attempts)
    {
        const int candidate = m_nextThreadId;
        m_nextThreadId = candidate == kLastThreadId ? kFirstThreadId : candidate + 1;
        if (!m_threads.contains(candidate))
        {
            return candidate;
        }
    }
    return 0;
}

GuestThread &EeScheduler::acquireInvocationThread()
{
    for (auto &[id, candidate] : m_threads)
    {
        if (id < 0 && candidate.status == EeThreadStatus::Dormant && candidate.invocations.empty())
        {
            return candidate;
        }
    }

    GuestThread dispatcher{};
    dispatcher.id = m_nextInvocationThreadId--;
    dispatcher.initialPriority = 0;
    dispatcher.currentPriority = 0;
    dispatcher.status = EeThreadStatus::Dormant;
    return m_threads.emplace(dispatcher.id, std::move(dispatcher)).first->second;
}

void EeScheduler::enqueueReady(GuestThread &item, bool front)
{
    assert(item.currentPriority >= 0 && item.currentPriority < kPriorityCount);
    item.status = EeThreadStatus::Ready;
    auto &queue = m_readyQueues[item.currentPriority];
    if (front)
    {
        queue.push_front(item.id);
    }
    else
    {
        queue.push_back(item.id);
    }
}

void EeScheduler::removeReady(GuestThread &item)
{
    if (item.status != EeThreadStatus::Ready)
    {
        return;
    }
    auto &queue = m_readyQueues[item.currentPriority];
    auto it = std::find(queue.begin(), queue.end(), item.id);
    assert(it != queue.end());
    queue.erase(it);
}

GuestThread *EeScheduler::selectReady()
{
    for (auto &queue : m_readyQueues)
    {
        if (queue.empty())
        {
            continue;
        }
        const int id = queue.front();
        queue.pop_front();
        GuestThread *selected = thread(id);
        assert(selected != nullptr);
        assert(selected->status == EeThreadStatus::Ready);
        return selected;
    }
    return nullptr;
}

void EeScheduler::makeRunning(GuestThread &item)
{
    assert(m_currentThreadId == 0);
    assert(item.status == EeThreadStatus::Ready);
    item.status = EeThreadStatus::Running;
    m_currentThreadId = item.id;
    renewTimeSlice();
}

void EeScheduler::makeDormant(GuestThread &item)
{
    removeReady(item);
    removeFromWaitObject(item);
    item.status = EeThreadStatus::Dormant;
    item.wait = {};
    item.resumeCompletion = {};
    item.suspendCount = 0;
    item.wakeupCount = 0;
    item.invocations.clear();
}

void EeScheduler::removeFromWaitObject(GuestThread &item)
{
    const int id = item.id;
    if (item.wait.reason == EeWaitReason::Semaphore)
    {
        const int objectId = std::get<EeSemaphoreWait>(item.wait.payload).id;
        if (EeSemaphore *object = semaphore(objectId))
        {
            auto it = std::find(object->waiters.begin(), object->waiters.end(), id);
            if (it != object->waiters.end())
            {
                object->waiters.erase(it);
            }
        }
    }
    else if (item.wait.reason == EeWaitReason::EventFlag)
    {
        const int objectId = std::get<EeEventFlagWait>(item.wait.payload).id;
        if (EeEventFlag *object = eventFlag(objectId))
        {
            auto it = std::find(object->waiters.begin(), object->waiters.end(), id);
            if (it != object->waiters.end())
            {
                object->waiters.erase(it);
            }
        }
    }
    item.wait = {};
}

void EeScheduler::blockCurrent(EeWaitState wait)
{
    GuestThread *self = currentThread();
    assert(self != nullptr);
    self->wait = std::move(wait);
    self->status = self->suspendCount == 0 ? EeThreadStatus::Waiting : EeThreadStatus::WaitingSuspended;
    m_currentThreadId = 0;
    publishSnapshot();
    throw EeDispatcherTransfer{};
}

void EeScheduler::makeReady(GuestThread &item, int result, bool interruptSafe)
{
    auto completion = std::move(item.wait.completion);
    item.wait = {};
    setReturnS32(&item.activeContext(), result);
    item.resumeCompletion = std::move(completion);
    if (item.suspendCount != 0)
    {
        item.status = EeThreadStatus::Suspended;
        return;
    }
    enqueueReady(item);
    requestPreemptionIfHigher(item, interruptSafe);
}

void EeScheduler::requestPreemptionIfHigher(const GuestThread &readyThread, bool interruptSafe)
{
    const GuestThread *running = currentThread();
    if (!running || readyThread.currentPriority >= running->currentPriority)
    {
        return;
    }
    m_rescheduleRequested = true;
    if (interruptSafe || m_insideInterrupt)
    {
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::applyPendingPreemption()
{
    if (!m_rescheduleRequested)
    {
        return;
    }
    if (m_currentThreadId == 0)
    {
        m_rescheduleRequested = false;
        m_timeSliceExpired = false;
        return;
    }
    GuestThread *self = currentThread();
    assert(self != nullptr);
    enqueueReady(*self, !m_timeSliceExpired);
    m_currentThreadId = 0;
    m_rescheduleRequested = false;
    m_timeSliceExpired = false;
}

static uint64_t g_lcsDiagTimerIrqs[4] = {}; // [lcs-diag] TEMPORARY

void EeScheduler::processPendingEvents()
{
    assertExecutor();
    processDueDeadlines();
    const uint32_t timerInterrupts = m_pendingEeTimerInterrupts;
    m_pendingEeTimerInterrupts = 0u;
    for (uint32_t timer = 0u; timer < 4u; ++timer)
    {
        if ((timerInterrupts & (1u << timer)) != 0u)
        {
            ++g_lcsDiagTimerIrqs[timer]; // [lcs-diag] TEMPORARY
            if (s_diagIrqTrace && m_vsyncTick >= 1656u && m_vsyncTick < 1660u)
                std::cerr << "[lcs-diag-tirq] T" << timer << " at=" << m_eeCycle << " cur=" << m_currentThreadId << " pendInv=" << m_pendingInvocations.size() << std::endl;
            dispatchIrq(false, 9u + timer);
        }
    }
    std::deque<EeEvent> pending;
    {
        std::lock_guard lock(m_eventMutex);
        pending.swap(m_events);
    }
    for (const EeEvent &event : pending)
    {
        processEvent(event);
    }

    {
        std::lock_guard lock(m_eventMutex);
        const uint64_t nextEventCycle = m_nextDeadlineCycle.load(std::memory_order_acquire);
        const bool cycleEventDue = nextEventCycle != 0u && m_eeCycle >= nextEventCycle;
        const bool pendingWork = !m_events.empty() || cycleEventDue || m_stopRequested.load(std::memory_order_acquire);
        m_checkpointPending.store(pendingWork, std::memory_order_release);
    }
    applyPendingPreemption();
}

void EeScheduler::processDueDeadlines()
{
    for (;;)
    {
        std::vector<ScheduledEvent> due;
        std::chrono::steady_clock::time_point pacingDeadline{};
        {
            std::unique_lock lock(m_eventMutex);
            if (ps2timing::deterministic())
            {
                // Emulated time only: everything whose cycle has come is due now.
                auto firstFuture = std::partition(m_deadlines.begin(), m_deadlines.end(),
                                                  [this](const ScheduledEvent &item)
                                                  { return item.deadlineCycle <= m_eeCycle; });
                due.insert(due.end(), std::make_move_iterator(m_deadlines.begin()), std::make_move_iterator(firstFuture));
                m_deadlines.erase(m_deadlines.begin(), firstFuture);
                updateNextDeadline();
                if (due.empty())
                    return;
            }
            else
            {
            const auto now = std::chrono::steady_clock::now();
            for (const ScheduledEvent &item : m_deadlines)
            {
                if (item.deadlineCycle <= m_eeCycle &&
                    (pacingDeadline == std::chrono::steady_clock::time_point{} ||
                     item.hostDeadline < pacingDeadline))
                {
                    pacingDeadline = item.hostDeadline;
                }
            }

            if (pacingDeadline == std::chrono::steady_clock::time_point{})
            {
                updateNextDeadline();
                return;
            }

            if (now < pacingDeadline)
            {
                m_eventCv.wait_until(lock, pacingDeadline, [this]()
                                     { return !m_events.empty() ||
                                              m_stopRequested.load(std::memory_order_acquire); });
                if (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
                {
                    updateNextDeadline();
                    return;
                }
            }

            const auto pacedNow = std::chrono::steady_clock::now();
            auto firstFuture = std::partition(m_deadlines.begin(), m_deadlines.end(),
                                              [this, pacedNow](const ScheduledEvent &item)
                                              { return item.deadlineCycle <= m_eeCycle &&
                                                       item.hostDeadline <= pacedNow; });
            due.insert(due.end(),
                       std::make_move_iterator(m_deadlines.begin()),
                       std::make_move_iterator(firstFuture));
            m_deadlines.erase(m_deadlines.begin(), firstFuture);
            updateNextDeadline();
            }
        }

        std::sort(due.begin(), due.end(), [](const ScheduledEvent &left, const ScheduledEvent &right)
                  {
                      if (left.deadlineCycle != right.deadlineCycle)
                      {
                          return left.deadlineCycle < right.deadlineCycle;
                      }
                      if (left.event.type != right.event.type)
                      {
                          return left.event.type < right.event.type;
                      }
                      if (left.event.id != right.event.id)
                      {
                          return left.event.id < right.event.id;
                      }
                      return left.sequence < right.sequence; });

        if (due.empty())
        {
            return;
        }

        for (ScheduledEvent &scheduled : due)
        {
            if (scheduled.event.type == EeEventType::VBlankStart)
            {
                // A vblank that fired more than a period late (the GS or EE fell behind real
                // time) is re-anchored to now. Chaining from the missed deadline would leave a
                // backlog of past deadlines that fire back-to-back once the load drops, running
                // the game faster than real time until the debt is repaid.
                const auto now = std::chrono::steady_clock::now();
                const auto hostBase = (!ps2timing::deterministic() && now - scheduled.hostDeadline > kVBlankPeriod)
                                          ? now
                                          : scheduled.hostDeadline;
                scheduleEvent(scheduled.deadlineCycle + kVBlankDurationCycles,
                              hostBase + kVBlankDuration,
                              EeEvent{EeEventType::VBlankEnd, 0, m_vsyncTick + 1u});
                scheduleEvent(scheduled.deadlineCycle + kVBlankPeriodCycles,
                              hostBase + kVBlankPeriod,
                              EeEvent{EeEventType::VBlankStart, 0, 0});
            }
            processEvent(scheduled.event);
        }
    }
}

void EeScheduler::processEvent(const EeEvent &event)
{
    switch (event.type)
    {
    case EeEventType::Stop:
        requestStop();
        break;
    case EeEventType::VBlankStart:
        ++m_vsyncTick;
        g_vsyncCount.store(m_vsyncTick, std::memory_order_relaxed);
        if (ps2timing::deterministic() && m_rdram && m_vsyncTick >= 600u && !std::getenv("PS2X_DET_NOHASH")) // [lcs-diag] TEMPORARY: RAM hash per vblank
        {
            uint64_t h[8] = {};
            const uint64_t *w = reinterpret_cast<const uint64_t *>(m_rdram);
            uint32_t firstMb = 0xffffffffu;
            static uint64_t s_mb[32] = {};
            std::ostringstream o;
            o << "[lcs-diag-hash] vs=" << m_vsyncTick << std::hex;
            for (uint32_t mb = 0; mb < 32u; ++mb)
            {
                uint64_t a = 0x9e3779b97f4a7c15ull;
                for (uint32_t i = mb * 131072u; i < (mb + 1u) * 131072u; ++i)
                    a = (a ^ w[i]) * 0x100000001b3ull;
                if ((mb & 7u) == 0u) o << " ";
                o << (a & 0xfu);
                (void)firstMb; (void)h; s_mb[mb] = a;
            }
            std::cerr << o.str() << std::endl;
        }
        {
            // [lcs-diag] TEMPORARY: PS2X_LCS_RAMDUMP=<vblank> writes EE RAM to ee_ram_<vblank>.bin once
            static const uint64_t s_ramDumpAt = []() -> uint64_t {
                const char *v = std::getenv("PS2X_LCS_RAMDUMP");
                return v ? std::strtoull(v, nullptr, 10) : 0u;
            }();
            if (s_ramDumpAt != 0u && m_vsyncTick == s_ramDumpAt && m_rdram)
            {
                char name[64];
                std::snprintf(name, sizeof(name), "ee_ram_%llu.bin", static_cast<unsigned long long>(m_vsyncTick));
                if (FILE *f = std::fopen(name, "wb"))
                {
                    std::fwrite(m_rdram, 1, PS2_RAM_SIZE, f);
                    std::fclose(f);
                }
                RUNTIME_LOG(std::string("[lcs-diag-ram] dumped ") + name);
            }
        }
        {
            extern std::atomic<uint64_t> g_lcsDiagFlips; // [lcs-diag] TEMPORARY: game frames per 60 vblanks
            extern std::atomic<uint64_t> g_lcsDiagKickDraw, g_lcsDiagKickNoDraw;
            static uint64_t s_lastFn[8] = {};
            static uint64_t s_lastFlips = 0u, s_lastDraw = 0u, s_lastNoDraw = 0u;
            if ((m_vsyncTick % 60u) == 0u)
            {
                const uint64_t f = g_lcsDiagFlips.load(std::memory_order_relaxed);
                std::ostringstream o;
                const uint64_t kd = g_lcsDiagKickDraw.load(), kn = g_lcsDiagKickNoDraw.load();
                o << "[lcs-diag-fps] vs=" << m_vsyncTick << " frames/60vbl=" << (f - s_lastFlips) << " eeCycle=" << m_eeCycle
                  << " vtxDraw=" << (kd - s_lastDraw) << " vtxNoDraw=" << (kn - s_lastNoDraw);
                o << " fn[worldRender,instRender,buildChain,1ff9e0,1ff130,cull0,in1,part2]=";
                for (int k = 0; k < 8; ++k)
                {
                    const uint64_t v = g_lcsFnCount[k].load();
                    o << (v - s_lastFn[k]) << (k < 7 ? "," : "");
                    s_lastFn[k] = v;
                }
                s_lastDraw = kd;
                s_lastNoDraw = kn;
                RUNTIME_LOG(o.str());
                s_lastFlips = f;
            }
        }
        m_runtime.memory().gs().vsyncTick.store(m_vsyncTick, std::memory_order_release);
        m_runtime.gs().vsync(); // a presentation point in the GS command stream
        if ((m_vsyncTick & 1u) != 0u)
        {
            m_runtime.memory().gs().csr.fetch_or(0x2000ull, std::memory_order_acq_rel);
        }
        else
        {
            m_runtime.memory().gs().csr.fetch_and(~0x2000ull, std::memory_order_acq_rel);
        }
        if (ps2_control::Channel *control = ps2_control::active())
        {
            control->onVBlank(m_vsyncTick);
        }
        if ((m_vsyncTick % 300u) == 0u)
        {
            // [lcs-diag] TEMPORARY: timers, INTC mask and threads
            std::ostringstream o;
            o << "[lcs-diag-timer] vs=" << m_vsyncTick << " eeCycle=" << m_eeCycle << " intcMask=0x" << std::hex << m_enabledIntcMask;
            for (uint32_t t = 0; t < 4u; ++t)
            {
                const uint32_t base = 0x10000000u + t * 0x800u;
                o << " T" << t << "{mode=0x" << m_runtime.memory().readIORegister(base + 0x10u)
                  << " count=0x" << m_runtime.memory().readIORegister(base)
                  << " comp=0x" << m_runtime.memory().readIORegister(base + 0x20u) << std::dec
                  << " irqs=" << g_lcsDiagTimerIrqs[t] << std::hex << "}";
            }
            o << std::dec;
            for (const auto &[tid, th] : m_threads)
                o << " [th" << tid << " st=" << static_cast<int>(th.status) << " w=" << static_cast<int>(th.wait.reason)
                  << " pc=0x" << std::hex << th.activeContext().pc << " st=0x" << th.activeContext().cop0_status << std::dec << " inv=" << th.invocations.size() << "]";
            RUNTIME_LOG(o.str());
            {
                // [lcs-diag] TEMPORARY: VIF1/VU1 activity since the last report
                static uint64_t s_lastOps[128] = {};
                static uint64_t s_lastMscal = 0u, s_lastKick = 0u;
                std::ostringstream v;
                v << "[lcs-diag-vu] vs=" << m_vsyncTick << " mscal=" << (g_lcsDiagMscals.load() - s_lastMscal)
                  << " xgkick=" << (g_lcsDiagXgkicks.load() - s_lastKick) << " vif1ops:";
                s_lastMscal = g_lcsDiagMscals.load();
                s_lastKick = g_lcsDiagXgkicks.load();
                for (int op = 0; op < 128; ++op)
                {
                    const uint64_t now = g_lcsDiagVif1Ops[op].load();
                    if (now != s_lastOps[op])
                        v << " " << std::hex << "0x" << op << std::dec << "=" << (now - s_lastOps[op]);
                    s_lastOps[op] = now;
                }
                RUNTIME_LOG(v.str());
            }
        }
        {
            // [lcs-diag] TEMPORARY: frame flip wait at 0x2B54A8 (loop until obj->state >= 2)
            static uint32_t s_flipDumps = 0u;
            auto it = m_threads.find(1);
            if (it != m_threads.end() && s_flipDumps < 4u && (m_vsyncTick % 240u) == 0u)
            {
                const R5900Context &c = it->second.activeContext();
                if (c.pc >= 0x2b5400u && c.pc < 0x2b54c0u)
                {
                    ++s_flipDumps;
                    auto rd = [&](uint32_t a) -> uint32_t {
                        const uint32_t ph = a & 0x1FFFFFFFu;
                        uint32_t v = 0xDEADDEADu;
                        if (m_rdram && ph + 4u <= PS2_RAM_SIZE)
                            std::memcpy(&v, m_rdram + ph, 4);
                        return v;
                    };
                    const uint32_t obj = static_cast<uint32_t>(_mm_extract_epi32(c.r[18], 0));
                    std::ostringstream o;
                    o << std::hex << "[lcs-diag-flip] vs=" << std::dec << m_vsyncTick << std::hex << " pc=0x" << c.pc << " obj=0x" << obj << ":";
                    for (uint32_t off = 0; off < 0x30u; off += 4)
                        o << " +" << off << "=" << rd(obj + off);
                    o << " frames(gp+8e4)=" << rd(0x3d6ef0u + 0x8e4u) << " flag=" << rd(0x3d9a44u) << "\n[lcs-diag-flip] stack code ptrs:";
                    {
                        const uint32_t sp = static_cast<uint32_t>(_mm_extract_epi32(c.r[29], 0));
                        for (uint32_t off = 0; off < 0x600u; off += 4)
                        {
                            const uint32_t v = rd(sp + off);
                            if (v >= 0x100000u && v < 0x3865f0u && (v & 3u) == 0u)
                                o << " sp+" << off << "=" << v;
                        }
                    }
                    o << "\n[lcs-diag-flip] vblank subhandlers:";
                    for (uint32_t i = 0; i < 8u; ++i)
                        o << " [" << rd(0x60e540u + i * 4u) << " arg " << rd(0x670798u + i * 4u) << "]";
                    RUNTIME_LOG(o.str());
                }
            }
        }
        {
            // [lcs-diag] TEMPORARY: heap tree walk hang at 0x14F898 (tree remove 0x14F828)
            static uint32_t s_heapDumps = 0u;
            static uint64_t s_lastDump = 0u;
            auto it = m_threads.find(1);
            if (it != m_threads.end() && s_heapDumps < 3u && m_vsyncTick >= s_lastDump + 120u)
            {
                const R5900Context &c = it->second.activeContext();
                if (c.pc >= 0x14f828u && c.pc < 0x14f920u)
                {
                    ++s_heapDumps;
                    s_lastDump = m_vsyncTick;
                    auto reg = [&](int i) { return static_cast<uint32_t>(_mm_extract_epi32(c.r[i], 0)); };
                    auto rd = [&](uint32_t a) -> uint32_t {
                        const uint32_t p = a & 0x1FFFFFFFu;
                        uint32_t v = 0xDEADDEADu;
                        if (m_rdram && p + 4u <= PS2_RAM_SIZE)
                            std::memcpy(&v, m_rdram + p, 4);
                        return v;
                    };
                    std::ostringstream o;
                    o << std::hex << "[lcs-diag-heap] vs=" << std::dec << m_vsyncTick << std::hex << " pc=0x" << c.pc;
                    for (int i : {2, 3, 4, 5, 6, 7, 8, 16, 17, 18, 29, 31})
                        o << " r" << std::dec << i << std::hex << "=0x" << reg(i);
                    const uint32_t sp = reg(29);
                    o << "\n[lcs-diag-heap] stack code ptrs:";
                    for (uint32_t off = 0; off < 0x200u; off += 4)
                    {
                        const uint32_t v = rd(sp + off);
                        if (v >= 0x100000u && v < 0x3865f0u && (v & 3u) == 0u)
                            o << " sp+" << off << "=0x" << v;
                    }
                    auto node = [&](const char *tag, uint32_t n) {
                        o << "\n[lcs-diag-heap] " << tag << " 0x" << n << ":";
                        for (uint32_t off = 0; off < 0x18u; off += 4)
                            o << " +" << off << "=0x" << rd(n + off);
                        o << " hdr(-8)=0x" << rd(n - 8u) << " hdr(-4)=0x" << rd(n - 4u);
                    };
                    o << "\n[lcs-diag-heap] heap obj 0x634140:";
                    for (uint32_t off = 0; off < 0x40u; off += 4)
                        o << " +" << off << "=0x" << rd(0x634140u + off);
                    {
                        // Walk the free tree from the root, flagging nodes outside the game's heap RAM.
                        std::vector<std::pair<uint32_t, uint32_t>> todo{{rd(0x634148u), 0x634148u}};
                        std::set<uint32_t> seen;
                        uint32_t count = 0u;
                        while (!todo.empty() && count < 4000u)
                        {
                            const auto [n, from] = todo.back();
                            todo.pop_back();
                            if (n == 0u)
                                continue;
                            ++count;
                            const bool bad = n < 0x100000u || n >= 0x2000000u;
                            if (bad || !seen.insert(n).second)
                            {
                                o << "\n[lcs-diag-heap] tree " << (bad ? "BAD" : "REVISIT") << " node 0x" << n << " reached from slot 0x" << from;
                                node("  parent-slot-owner", from & ~0xFu);
                                continue;
                            }
                            const uint32_t slot = rd(n + 0x10u);
                            const uint32_t expectSlot = from;
                            if (slot != expectSlot)
                                o << "\n[lcs-diag-heap] tree node 0x" << n << " back-slot 0x" << slot << " != 0x" << expectSlot;
                            todo.push_back({rd(n + 8u), n + 8u});
                            todo.push_back({rd(n + 0xCu), n + 0xCu});
                        }
                        o << "\n[lcs-diag-heap] tree nodes visited " << std::dec << count << std::hex;
                    }
                    node("removing(a3)", reg(7));
                    node("cur(a2)", reg(6));
                    node("prev(t0)", reg(8));
                    uint32_t n = reg(7) ? rd(reg(7) + 8u) : 0u;
                    for (int step = 0; step < 8 && n; ++step)
                    {
                        node("chain", n);
                        const uint32_t next = rd(n + 0xCu);
                        if (next == n)
                        {
                            o << " (self loop)";
                            break;
                        }
                        n = next;
                    }
                    RUNTIME_LOG(o.str());
                }
            }
        }
        writeGuestU32(m_vsyncFlagAddress, 1u);
        if (m_vsyncTickAddress != 0u)
        {
            const uint32_t physical = m_vsyncTickAddress & 0x1FFFFFFFu;
            if (m_rdram && physical <= PS2_RAM_SIZE - sizeof(uint64_t))
            {
                std::memcpy(m_rdram + physical, &m_vsyncTick, sizeof(m_vsyncTick));
            }
        }
        m_vsyncFlagAddress = 0u;
        m_vsyncTickAddress = 0u;
        completeVSync(m_vsyncTick);
        if (m_gsVSyncCallback != 0u && m_runtime.hasFunction(m_gsVSyncCallback))
        {
            GuestInvocation invocation{};
            invocation.kind = GuestInvocationKind::GsCallback;
            invocation.context.pc = m_gsVSyncCallback;
            SET_GPR_U32(&invocation.context, 4, static_cast<uint32_t>(m_vsyncTick));
            SET_GPR_U32(&invocation.context, 28, m_gsVSyncCallbackGp);
            SET_GPR_U32(&invocation.context, 29, m_gsVSyncCallbackSp);
            SET_GPR_U32(&invocation.context, 31, 0u);
            queueInvocation(std::move(invocation));
        }
        dispatchIrq(false, 2u);
        break;
    case EeEventType::ExternalWake:
        completeExternalWait(event.id, event.value, KE_OK);
        break;
    case EeEventType::VBlankEnd:
        dispatchIrq(false, 3u);
        break;
    case EeEventType::Dmac:
        break;
    case EeEventType::Alarm:
    {
        auto it = m_alarms.find(static_cast<int>(event.id));
        if (it == m_alarms.end())
        {
            break;
        }
        const EeAlarm alarm = it->second;
        m_alarms.erase(it);
        if (std::getenv("PS2X_IOP_THREADS")) // [lcs-diag] TEMPORARY
            std::cerr << "[lcs-diag-alarm] fire id=" << alarm.id << " at=" << m_eeCycle << std::endl;
        GuestInvocation invocation{};
        invocation.kind = GuestInvocationKind::Alarm;
        invocation.context.pc = alarm.handler;
        SET_GPR_U32(&invocation.context, 4, static_cast<uint32_t>(alarm.id));
        SET_GPR_U32(&invocation.context, 5, static_cast<uint32_t>(alarm.ticks));
        SET_GPR_U32(&invocation.context, 6, alarm.argument);
        SET_GPR_U32(&invocation.context, 28, alarm.gp);
        SET_GPR_U32(&invocation.context, 29, 0u);
        SET_GPR_U32(&invocation.context, 31, 0u);
        queueInvocation(std::move(invocation));
        break;
    }
    }
}

void EeScheduler::finishEventWaiters(EeEventFlag &flag, bool interruptSafe)
{
    for (auto it = flag.waiters.begin(); it != flag.waiters.end();)
    {
        GuestThread *waiter = thread(*it);
        assert(waiter != nullptr);
        const EeEventFlagWait wait = std::get<EeEventFlagWait>(waiter->wait.payload);
        if (!eventCondition(flag.bits, wait.bits, wait.mode))
        {
            ++it;
            continue;
        }
        const uint32_t observed = flag.bits;
        writeGuestU32(wait.resultAddress, observed);
        if ((wait.mode & WEF_CLEAR_ALL) != 0u)
        {
            flag.bits = 0;
        }
        else if ((wait.mode & WEF_CLEAR) != 0u)
        {
            flag.bits &= ~wait.bits;
        }
        it = flag.waiters.erase(it);
        makeReady(*waiter, KE_OK, interruptSafe);
    }
}

bool EeScheduler::eventCondition(uint32_t current, uint32_t requested, uint32_t mode)
{
    return (mode & WEF_OR) != 0u ? (current & requested) != 0u
                                 : (current & requested) == requested;
}

int EeScheduler::waitObjectId(const EeWaitState &wait)
{
    switch (wait.reason)
    {
    case EeWaitReason::Semaphore:
        return std::get<EeSemaphoreWait>(wait.payload).id;
    case EeWaitReason::EventFlag:
        return std::get<EeEventFlagWait>(wait.payload).id;
    default:
        return 0;
    }
}

void EeScheduler::writeGuestU32(uint32_t address, uint32_t value)
{
    if (address == 0u)
    {
        return;
    }
    const uint32_t physical = address & 0x1FFFFFFFu;
    if (!m_rdram || physical > PS2_RAM_SIZE - sizeof(value))
    {
        return;
    }
    std::memcpy(m_rdram + physical, &value, sizeof(value));
}

void EeScheduler::waitForEvent()
{
    std::unique_lock lock(m_eventMutex);
    if (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
    {
        return;
    }
    const uint64_t timerCycles = m_runtime.memory().cyclesUntilNextEeTimerInterrupt();
    const bool hasTimerDeadline = timerCycles != std::numeric_limits<uint64_t>::max();
    if (s_diagIrqTrace && m_vsyncTick >= 1656u && m_vsyncTick < 1658u) // [lcs-diag] TEMPORARY
    {
        std::ostringstream o;
        o << "[lcs-diag-idle] at=" << m_eeCycle << " timerCycles=" << (hasTimerDeadline ? (long long)timerCycles : -1ll) << std::hex;
        for (uint32_t t = 1; t < 3u; ++t)
        {
            const uint32_t base = 0x10000000u + t * 0x800u;
            o << " T" << t << "{mode=0x" << m_runtime.memory().readIORegister(base + 0x10u) << " count=0x" << m_runtime.memory().readIORegister(base)
              << " comp=0x" << m_runtime.memory().readIORegister(base + 0x20u) << "}";
        }
        std::cerr << o.str() << std::endl;
    }
    if (m_deadlines.empty() && !hasTimerDeadline)
    {
        m_eventCv.wait(lock, [this]()
                       { return !m_events.empty() || m_stopRequested.load(std::memory_order_acquire); });
        return;
    }

    uint64_t deadlineCycle = 0u;
    auto hostDeadline = std::chrono::steady_clock::time_point::max();
    if (!m_deadlines.empty())
    {
        const auto next = std::min_element(m_deadlines.begin(), m_deadlines.end(),
                                           [](const ScheduledEvent &left, const ScheduledEvent &right)
                                           {
                                               if (left.deadlineCycle != right.deadlineCycle)
                                               {
                                                   return left.deadlineCycle < right.deadlineCycle;
                                               }
                                               return left.sequence < right.sequence;
                                           });
        deadlineCycle = next->deadlineCycle;
        hostDeadline = next->hostDeadline;
    }
    // The next thing to happen is whichever comes first in emulated time. Comparing host deadlines
    // instead would let an overdue vblank (host behind real time) hide a nearer timer event, and the
    // idle skip would then jump over every timer interrupt up to that vblank.
    if (hasTimerDeadline && (m_deadlines.empty() || m_eeCycle + timerCycles < deadlineCycle))
    {
        deadlineCycle = m_eeCycle + timerCycles;
        hostDeadline = std::chrono::steady_clock::now() + eeCyclesToHostDuration(timerCycles);
    }

    // Deterministic: idle time is skipped, the next deadline is reached at once.
    const bool signaled = (ps2timing::deterministic() && !std::getenv("PS2X_DET_HOSTIDLE"))
                              ? (!m_events.empty() || m_stopRequested.load(std::memory_order_acquire))
                              : m_eventCv.wait_until(lock, hostDeadline, [this]()
                                                     { return !m_events.empty() ||
                                                              m_stopRequested.load(std::memory_order_acquire); });
    if (!signaled)
    {
        const uint64_t elapsed = deadlineCycle > m_eeCycle ? deadlineCycle - m_eeCycle : 0u;
        lock.unlock();
        uint64_t remaining = elapsed;
        while (remaining > 0u)
        {
            const uint32_t step = static_cast<uint32_t>(std::min<uint64_t>(remaining, std::numeric_limits<uint32_t>::max()));
            accountCycles(step);
            remaining -= step;
        }
        m_checkpointPending.store(true, std::memory_order_release);
    }
}

void EeScheduler::scheduleEvent(uint64_t deadlineCycle,
                                std::chrono::steady_clock::time_point hostDeadline,
                                EeEvent event)
{
    {
        std::lock_guard lock(m_eventMutex);
        m_deadlines.push_back(ScheduledEvent{deadlineCycle, hostDeadline, event, ++m_eventSequence});
        updateNextDeadline();
    }
    m_eventCv.notify_one();
}

void EeScheduler::updateNextDeadline()
{
    if (m_deadlines.empty())
    {
        m_nextDeadlineCycle.store(0u, std::memory_order_release);
        return;
    }
    const auto it = std::min_element(m_deadlines.begin(), m_deadlines.end(),
                                     [](const ScheduledEvent &left, const ScheduledEvent &right)
                                     {
                                         if (left.deadlineCycle != right.deadlineCycle)
                                         {
                                             return left.deadlineCycle < right.deadlineCycle;
                                         }
                                         return left.sequence < right.sequence;
                                     });
    m_nextDeadlineCycle.store(it->deadlineCycle, std::memory_order_release);
}

bool EeScheduler::hasReadyAtOrAbovePriority(int priority) const
{
    const int last = std::clamp(priority, 0, kPriorityCount - 1);
    for (int p = 0; p <= last; ++p)
    {
        if (!m_readyQueues[static_cast<size_t>(p)].empty())
        {
            return true;
        }
    }
    return false;
}

void EeScheduler::renewTimeSlice()
{
    m_sliceEndCycle = m_eeCycle + kDefaultTimeSliceCycles;
    m_timeSliceExpired = false;
}

void EeScheduler::copyMainContextToRuntime()
{
    const GuestThread *main = thread(kMainThreadId);
    if (main)
    {
        m_runtime.m_cpuContext = main->context;
    }
}

void EeScheduler::publishDebugContext(const R5900Context &context)
{
    m_runtime.m_debugPc.store(context.pc, std::memory_order_relaxed);
    m_runtime.m_debugRa.store(getRegU32(&context, 31), std::memory_order_relaxed);
    m_runtime.m_debugSp.store(getRegU32(&context, 29), std::memory_order_relaxed);
    m_runtime.m_debugGp.store(getRegU32(&context, 28), std::memory_order_relaxed);
}

void EeScheduler::publishIdleDebugContext()
{
    // Temporary IRQ/RPC/alarm invocations deliberately return to PC=0. Once
    // the scheduler is idle, show a real EE thread context instead of leaving
    // the debugger pinned to that completed dispatcher frame.
    const GuestThread *selected = thread(kMainThreadId);
    if (!selected)
    {
        for (const auto &[id, candidate] : m_threads)
        {
            if (id > 0 && candidate.status != EeThreadStatus::Dormant)
            {
                selected = &candidate;
                break;
            }
        }
    }

    if (selected)
    {
        publishDebugContext(selected->activeContext());
    }
}

namespace ps2timing
{
    bool deterministic()
    {
        static const bool enabled = []()
        {
            const char *v = std::getenv("PS2X_DETERMINISTIC");
            return v && *v && *v != '0';
        }();
        return enabled;
    }

    uint64_t vsyncCount()
    {
        return g_vsyncCount.load(std::memory_order_relaxed);
    }
}
