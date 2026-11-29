#ifndef PS2_TIMING_H
#define PS2_TIMING_H

// Emulated-time helpers.
//
// PS2X_DETERMINISTIC=1 makes a run reproducible: the EE scheduler delivers timed events (vblanks,
// alarms, timers) by EE cycle only, never waiting for or re-anchoring to the host clock; idle
// time is skipped instead of slept; the GS draws on the game thread; scripted pad input
// (PS2X_PAD_SCRIPT) is timed in vblanks. The game then sees the same sequence of events on every
// run, at any host speed, which makes timing-dependent bugs reproducible. It runs as fast as the
// host allows (no 60 Hz pacing), so it is for testing, not for playing.

#include <cstdint>

namespace ps2timing
{
    bool deterministic();
    // Vblanks since boot (emulated time).
    uint64_t vsyncCount();
}

#endif
