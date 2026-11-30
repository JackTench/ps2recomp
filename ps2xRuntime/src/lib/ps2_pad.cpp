#include "runtime/ps2_pad.h"
#include "runtime/ps2_timing.h"
#include "runtime/ps2_control.h"
#include "runtime/host/host_platform.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
    constexpr uint8_t kPadAnalogMarker = 0x73;
    constexpr uint8_t kPadStickCenter = 0x80;

    constexpr uint16_t PAD_LEFT = 0x0080u;
    constexpr uint16_t PAD_DOWN = 0x0040u;
    constexpr uint16_t PAD_RIGHT = 0x0020u;
    constexpr uint16_t PAD_UP = 0x0010u;
    constexpr uint16_t PAD_START = 0x0008u;
    constexpr uint16_t PAD_R3 = 0x0004u;
    constexpr uint16_t PAD_L3 = 0x0002u;
    constexpr uint16_t PAD_SELECT = 0x0001u;
    constexpr uint16_t PAD_SQUARE = 0x8000u;
    constexpr uint16_t PAD_CROSS = 0x4000u;
    constexpr uint16_t PAD_CIRCLE = 0x2000u;
    constexpr uint16_t PAD_TRIANGLE = 0x1000u;
    constexpr uint16_t PAD_R1 = 0x0800u;
    constexpr uint16_t PAD_L1 = 0x0400u;
    constexpr uint16_t PAD_R2 = 0x0200u;
    constexpr uint16_t PAD_L2 = 0x0100u;

    const auto kRuntimeStart = std::chrono::steady_clock::now();

    uint16_t buttonMaskByName(const std::string &name)
    {
        static const struct { const char *name; uint16_t mask; } kButtons[] = {
            {"up", PAD_UP}, {"down", PAD_DOWN}, {"left", PAD_LEFT}, {"right", PAD_RIGHT},
            {"cross", PAD_CROSS}, {"circle", PAD_CIRCLE}, {"square", PAD_SQUARE}, {"triangle", PAD_TRIANGLE},
            {"l1", PAD_L1}, {"r1", PAD_R1}, {"l2", PAD_L2}, {"r2", PAD_R2},
            {"l3", PAD_L3}, {"r3", PAD_R3}, {"start", PAD_START}, {"select", PAD_SELECT},
        };
        for (const auto &button : kButtons)
        {
            if (name == button.name)
                return button.mask;
        }
        return 0u;
    }

    int stickAxisByName(const std::string &name)
    {
        static const char *const kAxes[ps2_pad_script::kStickAxisCount] = {"lx", "ly", "rx", "ry"};
        for (int axis = 0; axis < ps2_pad_script::kStickAxisCount; ++axis)
        {
            if (name == kAxes[axis])
                return axis;
        }
        return -1;
    }

    uint8_t stickByteFromUnit(float value)
    {
        value = std::clamp(value, -1.0f, 1.0f);
        return static_cast<uint8_t>(128 + value * 127);
    }

    ps2_pad_script::State scriptedState()
    {
        static const std::vector<ps2_pad_script::Entry> s_script = []()
        {
            const char *env = std::getenv("PS2X_PAD_SCRIPT");
            std::vector<ps2_pad_script::Entry> script = ps2_pad_script::parse(env ? env : "", &std::cerr);
            if (env && *env)
                std::cerr << "[PS2X_PAD_SCRIPT] " << script.size() << " scripted entr" << (script.size() == 1 ? "y" : "ies") << std::endl;
            return script;
        }();
        // Script times are seconds since start: host time, or emulated time (vblanks) when deterministic.
        const double now = (ps2timing::deterministic() && !std::getenv("PS2X_DET_HOSTPAD"))
                               ? static_cast<double>(ps2timing::vsyncCount()) / 59.94
                               : std::chrono::duration<double>(std::chrono::steady_clock::now() - kRuntimeStart).count();
        return ps2_pad_script::stateAt(s_script, now);
    }
}

namespace ps2_pad_script
{
    std::vector<Entry> parse(const std::string &text, std::ostream *errors)
    {
        std::vector<Entry> script;
        std::stringstream entries(text);
        std::string entryText;
        while (std::getline(entries, entryText, ','))
        {
            std::stringstream fields(entryText);
            std::string at, inputs, hold;
            std::getline(fields, at, ':');
            std::getline(fields, inputs, ':');
            std::getline(fields, hold, ':');
            Entry entry;
            entry.atSeconds = std::atof(at.c_str());
            if (!hold.empty())
                entry.holdSeconds = std::atof(hold.c_str()) / 1000.0;
            std::stringstream names(inputs);
            std::string name;
            while (std::getline(names, name, '+'))
            {
                const size_t eq = name.find('=');
                if (eq != std::string::npos)
                {
                    const int axis = stickAxisByName(name.substr(0, eq));
                    if (axis >= 0)
                    {
                        entry.stickMask |= static_cast<uint8_t>(1u << axis);
                        entry.stick[axis] = stickByteFromUnit(static_cast<float>(std::atof(name.c_str() + eq + 1)));
                        continue;
                    }
                }
                else if (const uint16_t mask = buttonMaskByName(name); mask != 0u)
                {
                    entry.buttons |= mask;
                    continue;
                }
                if (errors)
                    *errors << "[PS2X_PAD_SCRIPT] unknown input '" << name << "' in '" << entryText << "'" << std::endl;
            }
            if (entry.buttons != 0u || entry.stickMask != 0u)
                script.push_back(entry);
        }
        return script;
    }

    State stateAt(const std::vector<Entry> &script, double seconds)
    {
        State state;
        for (const Entry &entry : script)
        {
            if (seconds < entry.atSeconds || seconds >= entry.atSeconds + entry.holdSeconds)
                continue;
            state.buttons |= entry.buttons;
            for (int axis = 0; axis < kStickAxisCount; ++axis)
            {
                if (entry.stickMask & (1u << axis))
                    state.stick[axis] = entry.stick[axis];
            }
            state.stickMask |= entry.stickMask;
        }
        return state;
    }
}

bool PSPadBackend::readState(int /*port*/, int /*slot*/, uint8_t *data, size_t size)
{
    if (!data || size < 32)
        return false;

    std::memset(data, 0, 32);
    data[0] = 0x01;
    data[1] = kPadAnalogMarker;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = data[5] = data[6] = data[7] = kPadStickCenter;

    uint16_t btns = 0xFFFFu;
    constexpr int kGamepad = 0;
    const bool useGamepad = ps2host::IsGamepadAvailable(kGamepad);
    auto clearBit = [&btns](uint16_t mask)
    { btns &= ~mask; };

    if (useGamepad)
    {
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_FACE_UP))
            clearBit(PAD_UP);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_FACE_DOWN))
            clearBit(PAD_DOWN);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_FACE_LEFT))
            clearBit(PAD_LEFT);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_FACE_RIGHT))
            clearBit(PAD_RIGHT);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_FACE_DOWN))
            clearBit(PAD_CROSS);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_FACE_RIGHT))
            clearBit(PAD_CIRCLE);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_FACE_LEFT))
            clearBit(PAD_SQUARE);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_FACE_UP))
            clearBit(PAD_TRIANGLE);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_TRIGGER_1))
            clearBit(PAD_L1);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_TRIGGER_1))
            clearBit(PAD_R1);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_TRIGGER_2))
            clearBit(PAD_L2);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_TRIGGER_2))
            clearBit(PAD_R2);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_MIDDLE_RIGHT))
            clearBit(PAD_START);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_MIDDLE_LEFT))
            clearBit(PAD_SELECT);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_LEFT_THUMB))
            clearBit(PAD_L3);
        if (ps2host::IsGamepadButtonDown(kGamepad, ps2host::GAMEPAD_BUTTON_RIGHT_THUMB))
            clearBit(PAD_R3);

        float lx = ps2host::GetGamepadAxisMovement(kGamepad, ps2host::GAMEPAD_AXIS_LEFT_X);
        float ly = ps2host::GetGamepadAxisMovement(kGamepad, ps2host::GAMEPAD_AXIS_LEFT_Y);
        float rx = ps2host::GetGamepadAxisMovement(kGamepad, ps2host::GAMEPAD_AXIS_RIGHT_X);
        float ry = ps2host::GetGamepadAxisMovement(kGamepad, ps2host::GAMEPAD_AXIS_RIGHT_Y);
        data[6] = static_cast<uint8_t>(128 + lx * 127);
        data[7] = static_cast<uint8_t>(128 + ly * 127);
        data[4] = static_cast<uint8_t>(128 + rx * 127);
        data[5] = static_cast<uint8_t>(128 + ry * 127);
    }
    else
    {
        if (ps2host::IsKeyDown(ps2host::KEY_UP) || ps2host::IsKeyDown(ps2host::KEY_W))
            clearBit(PAD_UP);
        if (ps2host::IsKeyDown(ps2host::KEY_DOWN) || ps2host::IsKeyDown(ps2host::KEY_S))
            clearBit(PAD_DOWN);
        if (ps2host::IsKeyDown(ps2host::KEY_LEFT) || ps2host::IsKeyDown(ps2host::KEY_A))
            clearBit(PAD_LEFT);
        if (ps2host::IsKeyDown(ps2host::KEY_RIGHT) || ps2host::IsKeyDown(ps2host::KEY_D))
            clearBit(PAD_RIGHT);
        if (ps2host::IsKeyDown(ps2host::KEY_X) || ps2host::IsKeyDown(ps2host::KEY_SPACE))
            clearBit(PAD_CROSS);
        if (ps2host::IsKeyDown(ps2host::KEY_C) || ps2host::IsKeyDown(ps2host::KEY_ESCAPE))
            clearBit(PAD_CIRCLE);
        if (ps2host::IsKeyDown(ps2host::KEY_Z) || ps2host::IsKeyDown(ps2host::KEY_KP_0))
            clearBit(PAD_SQUARE);
        if (ps2host::IsKeyDown(ps2host::KEY_V) || ps2host::IsKeyDown(ps2host::KEY_KP_1))
            clearBit(PAD_TRIANGLE);
        if (ps2host::IsKeyDown(ps2host::KEY_Q))
            clearBit(PAD_L1);
        if (ps2host::IsKeyDown(ps2host::KEY_E))
            clearBit(PAD_R1);
        if (ps2host::IsKeyDown(ps2host::KEY_LEFT_SHIFT))
            clearBit(PAD_L2);
        if (ps2host::IsKeyDown(ps2host::KEY_RIGHT_SHIFT))
            clearBit(PAD_R2);
        if (ps2host::IsKeyDown(ps2host::KEY_ENTER))
            clearBit(PAD_START);
        if (ps2host::IsKeyDown(ps2host::KEY_TAB))
            clearBit(PAD_SELECT);
    }

    const ps2_pad_script::State scripted = scriptedState();
    btns &= static_cast<uint16_t>(~scripted.buttons);
    // Pad bytes 4..7 are rx, ry, lx, ly.
    static constexpr int kStickByte[ps2_pad_script::kStickAxisCount] = {6, 7, 4, 5};
    for (int axis = 0; axis < ps2_pad_script::kStickAxisCount; ++axis)
    {
        if (scripted.stickMask & (1u << axis))
            data[kStickByte[axis]] = scripted.stick[axis];
    }
    if (const ps2_control::Channel *control = ps2_control::active())
    {
        control->applyPad(btns, data);
    }

    data[2] = static_cast<uint8_t>(btns & 0xFF);
    data[3] = static_cast<uint8_t>(btns >> 8);
    return true;
}
