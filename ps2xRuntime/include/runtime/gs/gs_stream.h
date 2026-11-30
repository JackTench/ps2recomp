#pragma once

#include <cstdint>

class GS;

// GS::vsync with display registers captured earlier (pmode, smode2, dispfb1, display1, dispfb2,
// display2, bgcolor, vsyncTick): for a producer that runs behind the EE (the VU1 stream), so the
// frame is latched with the registers the EE had set at that vblank.
void gsVsyncWithRegisters(GS &gs, const uint64_t regs[8]);
