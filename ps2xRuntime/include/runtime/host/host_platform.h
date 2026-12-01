#ifndef PS2_HOST_PLATFORM_H
#define PS2_HOST_PLATFORM_H

// The host side of the runtime: window, presentation, input and the debug UI.
//
// Implemented with SDL3 (window, input) and Vulkan (presentation); the runtime talks only to this
// interface.
//
// Input is sampled on the main thread when events are pumped and published as a snapshot, so
// the game thread (pad emulation) reads it without touching the windowing library. The key and
// button names are the ones the pad code was written against.

#include <cstdint>
#include <functional>
#include <memory>

namespace ps2host
{
    enum Key : uint8_t
    {
        KEY_UP,
        KEY_DOWN,
        KEY_LEFT,
        KEY_RIGHT,
        KEY_A,
        KEY_C,
        KEY_D,
        KEY_E,
        KEY_Q,
        KEY_S,
        KEY_V,
        KEY_W,
        KEY_X,
        KEY_Z,
        KEY_ONE,
        KEY_THREE,
        KEY_ENTER,
        KEY_ESCAPE,
        KEY_SPACE,
        KEY_TAB,
        KEY_LEFT_SHIFT,
        KEY_RIGHT_SHIFT,
        KEY_LEFT_CONTROL,
        KEY_RIGHT_CONTROL,
        KEY_KP_0,
        KEY_KP_1,
        KEY_F1,
        KEY_COUNT
    };

    enum GamepadButton : uint8_t
    {
        GAMEPAD_BUTTON_LEFT_FACE_UP,
        GAMEPAD_BUTTON_LEFT_FACE_DOWN,
        GAMEPAD_BUTTON_LEFT_FACE_LEFT,
        GAMEPAD_BUTTON_LEFT_FACE_RIGHT,
        GAMEPAD_BUTTON_RIGHT_FACE_UP,    // triangle
        GAMEPAD_BUTTON_RIGHT_FACE_DOWN,  // cross
        GAMEPAD_BUTTON_RIGHT_FACE_LEFT,  // square
        GAMEPAD_BUTTON_RIGHT_FACE_RIGHT, // circle
        GAMEPAD_BUTTON_LEFT_TRIGGER_1,
        GAMEPAD_BUTTON_RIGHT_TRIGGER_1,
        GAMEPAD_BUTTON_LEFT_TRIGGER_2,
        GAMEPAD_BUTTON_RIGHT_TRIGGER_2,
        GAMEPAD_BUTTON_LEFT_THUMB,
        GAMEPAD_BUTTON_RIGHT_THUMB,
        GAMEPAD_BUTTON_MIDDLE_LEFT,  // select
        GAMEPAD_BUTTON_MIDDLE_RIGHT, // start
        GAMEPAD_BUTTON_COUNT
    };

    enum GamepadAxis : uint8_t
    {
        GAMEPAD_AXIS_LEFT_X,
        GAMEPAD_AXIS_LEFT_Y,
        GAMEPAD_AXIS_RIGHT_X,
        GAMEPAD_AXIS_RIGHT_Y,
        GAMEPAD_AXIS_COUNT
    };

    constexpr int kMaxGamepads = 4;

    // Snapshot of the host input, published by the platform after each event pump.
    struct InputState
    {
        uint64_t keys = 0;        // bit per Key
        uint64_t keysPressed = 0; // went down since the previous snapshot
        bool gamepadConnected[kMaxGamepads] = {};
        uint32_t gamepadButtons[kMaxGamepads] = {}; // bit per GamepadButton
        float gamepadAxes[kMaxGamepads][GAMEPAD_AXIS_COUNT] = {};
        uint32_t windowWidth = 0;  // window size in pixels (0 before the window exists)
        uint32_t windowHeight = 0;
    };

    void publishInput(const InputState &state);
    InputState currentInput();

    // Width / height of the window in pixels, or 0 when there is no window yet (always 0 in
    // deterministic mode, so emulated state never depends on the window).
    float windowAspect();
    // Shape the presenter gives the frame: width / height of the picture on screen. The PS2
    // drew for a 4:3 TV whatever its framebuffer size (640x448 is not 4:3), so that is the
    // default; game patches set 16:9 and other ratios for widescreen.
    void setDisplayAspect(float aspect);
    float displayAspect();

    // Queries over the latest snapshot (any thread).
    bool WindowReady();
    bool IsKeyDown(Key key);
    bool IsKeyPressed(Key key);
    bool IsGamepadAvailable(int gamepad);
    bool IsGamepadButtonDown(int gamepad, GamepadButton button);
    float GetGamepadAxisMovement(int gamepad, GamepadAxis axis);

    // A frame to show: tightly packed RGBA8 pixels (the latched GS display output).
    struct FrameView
    {
        const uint8_t *rgba = nullptr;
        uint32_t width = 0;
        uint32_t height = 0;
    };

    class Platform
    {
    public:
        virtual ~Platform() = default;

        virtual const char *name() const = 0;
        // Opens the window. debugUi: create the ImGui context and backends.
        virtual bool initialize(const char *title, int width, int height, bool debugUi) = 0;
        virtual void shutdown() = 0;
        // Processes window/input events and publishes the input snapshot. False once the user
        // asked to close the window.
        virtual bool pumpEvents() = 0;
        // Shows the frame letterboxed in the window, then the debug UI (drawUi builds ImGui
        // widgets between the platform's NewFrame and Render; may be empty). A frame with no
        // pixels shows the previous one.
        virtual void present(const FrameView &frame, const std::function<void()> &drawUi) = 0;
    };

    std::unique_ptr<Platform> createPlatform();

    // Host audio (SDL3). initAudio opens the audio subsystem (safe to call more than once);
    // PS2X_MUTE=1 keeps everything silent while audio is still decoded and timed.
    bool initAudio();
    bool audioMuted();

    // Uncompressed PNG of tightly packed RGBA8 pixels (screenshots).
    bool writePng(const char *path, const uint8_t *rgba, uint32_t width, uint32_t height);
}

#endif
