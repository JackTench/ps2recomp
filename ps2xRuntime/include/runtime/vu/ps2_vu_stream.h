#pragma once

// The VU1 stream: VIF1 command processing (unpacks into VU1 memory, microcode uploads, MSCAL/MSCNT
// running the VU1 microprograms), GIF arbitration and everything that feeds the GS, on a thread of
// its own (PCSX2's MTVU, plus VIF1 and the GIF).
//
// The EE thread is the producer. VIF1 DMA/FIFO data, GIF packets (PATH3 DMA, PATH2), arbiter
// drains and vblank presentation points are copied into a ring in program order and the worker runs
// them through the same PS2Memory/GS entry points, so the GS receives exactly the order it would
// receive with everything on the EE thread.
//
// State the stream owns (VIF1 registers, VU1 memory and registers, the GIF arbiter and PATH3 mask,
// GS privileged registers that PATH1/PATH2 packets set) is touched by the EE only after drain():
// PS2Memory calls ps2vustream::sync() before such accesses, and GS calls made directly from the EE
// (kernel HLE) drain first. VU1 never reports anything else back to the EE: microprograms run to
// completion (VPU_STAT VBS1 is never set). The one exception, a D/T stop (an instruction with a D or
// T bit while FBRST enables them; release microcode has none), cannot reach VPU_STAT from the stream
// and is reported on stderr.
//
// PS2X_VU_THREAD=0 keeps everything on the EE thread.

#include <cstdint>
#include <functional>

class PS2Memory;
class GS;
class GifArbiter;

namespace ps2vustream
{
    // fbrst() reads the EE's VU0 FBRST (the D/T enable bits for VU1) when data is queued.
    void start(PS2Memory &memory, GS &gs, GifArbiter &arbiter, std::function<uint32_t()> fbrst);
    void stop();

    // True while the stream thread is running and the caller is not it (or running stream work).
    bool queueing();
    // True on the stream thread, or on the EE while it runs stream work in place.
    bool onStream();
    // True only on the stream's worker thread (not for stream work run in place on the EE).
    bool onWorker();
    // On the worker: the FBRST value queued with the data being processed.
    uint32_t streamFbrst();
    // On the worker, after a microprogram: a D/T stop cannot reach the EE's VPU_STAT from here.
    void reportStop(bool stoppedByD, bool stoppedByT);

    // Producer side (call only when queueing()).
    // Returns false if the data must be processed in place; the caller then runs it inside
    // runInPlace().
    bool pushVif1(const uint8_t *data, uint32_t sizeBytes);
    void pushGif(uint8_t pathId, const uint8_t *data, uint32_t sizeBytes, bool drainImmediately, bool path2DirectHl);
    void pushArbiterDrain();
    void pushVsync();
    // Runs fn on the calling thread as stream work, after everything queued before it.
    void runInPlace(const std::function<void()> &fn);

    // Waits until everything queued so far has run. Cheap when the queue is empty.
    void drain();
    // Why the EE waited (statistics).
    enum class SyncSite : uint8_t
    {
        GsPrivileged,
        GsPrivilegedRead,
        Vu1Memory,
        StreamRegister,
        KernelHle,
        RingFull,
        Count
    };
    void drainFor(SyncSite site);
    // drain() if the stream is queueing (for EE-side accesses to stream-owned state).
    inline void sync(SyncSite site = SyncSite::KernelHle)
    {
        if (queueing())
            drainFor(site);
    }

    // EE reads of GS CSR/SIGLBLID. Stream work changes them only through SIGNAL/FINISH/LABEL
    // packets, which games rarely send (LCS: never), while some poll CSR every vblank: so a read
    // does not drain; it records how far the queue reached, and noteStreamSignal() reports (and
    // switches to draining reads from then on) if stream work queued before a read sets them.
    void syncCsrRead();
    // From the GS, when stream work sets SIGNAL/FINISH/LABEL (or the display registers).
    void noteStreamSignal(uint8_t gsRegister);
}
