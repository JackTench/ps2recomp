#pragma once

class GS;

// Runs a GS stream capture (PS2X_GS_CAPTURE=<file>,<first vblank>,<vblanks>) through `gs`, whose
// backend is already set, on the calling thread, `reps` times from the captured start state. Prints
// the time per run; with PS2X_GS_VRAMHASH=1 the Vulkan backend also prints a hash per present.
// Returns 0 on success.
int ps2gsReplay(GS &gs, const char *path, int reps);
