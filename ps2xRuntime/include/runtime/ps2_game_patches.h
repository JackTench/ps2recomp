#ifndef PS2_GAME_PATCHES_H
#define PS2_GAME_PATCHES_H

// Game patches: C++ shipped with a port that changes or extends the recompiled game (fixes,
// widescreen, quality-of-life features). A port compiles its patch sources into the runner
// (CMake: PS2X_GAME_SOURCES) and declares each patch with PS2X_GAME_PATCH.
//
//   static void myHook(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
//   {
//       ps2patch::callOriginal(0x1234560, rdram, ctx, runtime); // the game's own function
//       ...                                                       // then something extra
//   }
//
//   PS2X_GAME_PATCH(my_patch, "What it does", true, [](ps2patch::PatchContext &p)
//   {
//       p.hook(0x1234560, myHook);
//   });
//
// Patches are applied once, after the game's functions are registered and before it starts.
// Every guest call goes through the function table, so a replaced or hooked function is used by
// all callers. Users switch patches with ps2x_settings.ini (see ps2patch::settings()).
//
// Simple one-instruction fixes do not need C++: ps2_recomp's [patches] instructions table
// rewrites instructions before recompiling.

#include "ps2_runtime.h"

#include <cstdint>
#include <functional>
#include <string>

namespace ps2patch
{
    using GuestFunction = PS2Runtime::RecompiledFunction;

    // User settings: "key = value" lines from ps2x_settings.ini in the working directory, or the
    // file named by PS2X_SETTINGS. '#' and ';' start comments; [section] headers prefix keys
    // ("[widescreen]" then "fov = 1.2" is "widescreen.fov"). Patches are switched with
    // "patch.<id> = on|off" (or [patch] <id> = on|off).
    class Settings
    {
    public:
        bool has(const std::string &key) const;
        std::string string(const std::string &key, const std::string &fallback = {}) const;
        bool flag(const std::string &key, bool fallback) const; // on/off, true/false, yes/no, 1/0
        double number(const std::string &key, double fallback) const;
    };
    const Settings &settings();

    class PatchContext
    {
    public:
        PatchContext(PS2Runtime &runtime, const char *id) : m_runtime(runtime), m_id(id) {}

        PS2Runtime &runtime() { return m_runtime; }
        // Settings of this patch: key "x" reads "<id>.x".
        bool flag(const std::string &key, bool fallback) const;
        double number(const std::string &key, double fallback) const;
        std::string string(const std::string &key, const std::string &fallback = {}) const;

        // Replaces the game function at `address` with `fn`.
        bool replace(uint32_t address, GuestFunction fn);
        // Like replace, keeping the game's function reachable through callOriginal(address, ...).
        bool hook(uint32_t address, GuestFunction fn);

    private:
        PS2Runtime &m_runtime;
        const char *m_id;
    };

    // The function that was registered at `address` before it was hooked.
    GuestFunction original(uint32_t address);
    inline void callOriginal(uint32_t address, uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)
    {
        if (GuestFunction fn = original(address))
            fn(rdram, ctx, runtime);
    }

    // Work to do once a hooked function has returned to its caller.
    using AfterReturn = std::function<void(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime)>;

    // Like callOriginal, then runs `after` when the original has really returned. Code placed
    // after callOriginal is not enough when it must see the call finished: the guest can be
    // suspended inside the call (every guest call is an EE scheduler safe point: the host stack
    // unwinds and the dispatcher resumes the function later, maybe after other guest threads
    // ran), and callOriginal then comes back early. The return address is pointed at a
    // trampoline registered for the hooked function, so `after` runs at the real return either
    // way (right away when the call did not suspend). Pending calls are matched by the guest
    // stack pointer, so different guest threads cannot mix them up.
    void callOriginalThen(uint32_t address, uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime, AfterReturn after);

    struct Patch
    {
        const char *id;
        const char *description;
        bool enabledByDefault;
        void (*apply)(PatchContext &context);
    };

    // Called by PS2X_GAME_PATCH from a static initialiser.
    bool registerPatch(const Patch &patch);
    // Applies the enabled patches (once) and logs what was applied.
    void applyPatches(PS2Runtime &runtime);
}

#define PS2X_GAME_PATCH_CAT2(a, b) a##b
#define PS2X_GAME_PATCH_CAT(a, b) PS2X_GAME_PATCH_CAT2(a, b)
#define PS2X_GAME_PATCH(id, description, enabledByDefault, applyFn)                                     \
    static const bool PS2X_GAME_PATCH_CAT(s_ps2xGamePatch_, id) =                                      \
        ::ps2patch::registerPatch(::ps2patch::Patch{#id, description, enabledByDefault, applyFn})

#endif
