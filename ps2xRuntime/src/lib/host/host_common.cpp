#include "runtime/host/host_platform.h"
#include "runtime/ps2_timing.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace ps2host
{
    namespace
    {
        std::mutex g_inputLock;
        InputState g_input;
        bool g_windowReady = false;
        std::atomic<float> g_displayAspect{4.0f / 3.0f};
    }

    float windowAspect()
    {
        // Deterministic runs must not depend on the window's shape (a tiling window manager gives
        // every run a different one): report "no window" so callers use their default.
        if (ps2timing::deterministic())
            return 0.0f;
        std::lock_guard<std::mutex> guard(g_inputLock);
        return g_input.windowHeight ? static_cast<float>(g_input.windowWidth) / static_cast<float>(g_input.windowHeight) : 0.0f;
    }

    void setDisplayAspect(float aspect)
    {
        if (aspect > 0.1f && aspect < 10.0f)
            g_displayAspect.store(aspect, std::memory_order_relaxed);
    }

    float displayAspect()
    {
        return g_displayAspect.load(std::memory_order_relaxed);
    }

    void publishInput(const InputState &state)
    {
        std::lock_guard<std::mutex> guard(g_inputLock);
        g_input = state;
        g_windowReady = true;
    }

    InputState currentInput()
    {
        std::lock_guard<std::mutex> guard(g_inputLock);
        return g_input;
    }

    bool WindowReady()
    {
        std::lock_guard<std::mutex> guard(g_inputLock);
        return g_windowReady;
    }

    bool IsKeyDown(Key key)
    {
        std::lock_guard<std::mutex> guard(g_inputLock);
        return (g_input.keys >> key) & 1u;
    }

    bool IsKeyPressed(Key key)
    {
        std::lock_guard<std::mutex> guard(g_inputLock);
        return (g_input.keysPressed >> key) & 1u;
    }

    bool IsGamepadAvailable(int gamepad)
    {
        if (gamepad < 0 || gamepad >= kMaxGamepads)
            return false;
        std::lock_guard<std::mutex> guard(g_inputLock);
        return g_input.gamepadConnected[gamepad];
    }

    bool IsGamepadButtonDown(int gamepad, GamepadButton button)
    {
        if (gamepad < 0 || gamepad >= kMaxGamepads)
            return false;
        std::lock_guard<std::mutex> guard(g_inputLock);
        return (g_input.gamepadButtons[gamepad] >> button) & 1u;
    }

    float GetGamepadAxisMovement(int gamepad, GamepadAxis axis)
    {
        if (gamepad < 0 || gamepad >= kMaxGamepads || axis >= GAMEPAD_AXIS_COUNT)
            return 0.0f;
        std::lock_guard<std::mutex> guard(g_inputLock);
        return g_input.gamepadAxes[gamepad][axis];
    }

    namespace
    {
        uint32_t crc32(const uint8_t *data, size_t size, uint32_t crc = 0)
        {
            static uint32_t table[256];
            static bool init = false;
            if (!init)
            {
                for (uint32_t n = 0; n < 256; ++n)
                {
                    uint32_t c = n;
                    for (int k = 0; k < 8; ++k)
                        c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
                    table[n] = c;
                }
                init = true;
            }
            crc = ~crc;
            for (size_t i = 0; i < size; ++i)
                crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
            return ~crc;
        }

        void put32(std::vector<uint8_t> &out, uint32_t v)
        {
            out.push_back(static_cast<uint8_t>(v >> 24));
            out.push_back(static_cast<uint8_t>(v >> 16));
            out.push_back(static_cast<uint8_t>(v >> 8));
            out.push_back(static_cast<uint8_t>(v));
        }

        void chunk(std::vector<uint8_t> &out, const char *type, const std::vector<uint8_t> &data)
        {
            put32(out, static_cast<uint32_t>(data.size()));
            const size_t start = out.size();
            out.insert(out.end(), type, type + 4);
            out.insert(out.end(), data.begin(), data.end());
            put32(out, crc32(out.data() + start, out.size() - start));
        }
    }

    bool writePng(const char *path, const uint8_t *rgba, uint32_t width, uint32_t height)
    {
        if (!path || !rgba || width == 0 || height == 0)
            return false;
        // Raw scanlines (filter 0) in stored deflate blocks, wrapped in zlib.
        std::vector<uint8_t> raw;
        raw.reserve(static_cast<size_t>(height) * (width * 4u + 1u));
        for (uint32_t y = 0; y < height; ++y)
        {
            raw.push_back(0);
            const uint8_t *row = rgba + static_cast<size_t>(y) * width * 4u;
            raw.insert(raw.end(), row, row + static_cast<size_t>(width) * 4u);
        }
        std::vector<uint8_t> z{0x78, 0x01};
        for (size_t pos = 0; pos < raw.size() || pos == 0;)
        {
            const size_t n = std::min<size_t>(65535, raw.size() - pos);
            const bool last = pos + n == raw.size();
            z.push_back(last ? 1 : 0);
            z.push_back(static_cast<uint8_t>(n));
            z.push_back(static_cast<uint8_t>(n >> 8));
            z.push_back(static_cast<uint8_t>(~n));
            z.push_back(static_cast<uint8_t>(~n >> 8));
            z.insert(z.end(), raw.begin() + static_cast<long>(pos), raw.begin() + static_cast<long>(pos + n));
            pos += n;
            if (last)
                break;
        }
        uint32_t a = 1, b = 0;
        for (uint8_t v : raw)
        {
            a = (a + v) % 65521u;
            b = (b + a) % 65521u;
        }
        put32(z, (b << 16) | a);

        std::vector<uint8_t> png{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
        std::vector<uint8_t> ihdr;
        put32(ihdr, width);
        put32(ihdr, height);
        ihdr.insert(ihdr.end(), {8, 6, 0, 0, 0}); // 8-bit RGBA
        chunk(png, "IHDR", ihdr);
        chunk(png, "IDAT", z);
        chunk(png, "IEND", {});

        std::FILE *f = std::fopen(path, "wb");
        if (!f)
            return false;
        const bool ok = std::fwrite(png.data(), 1, png.size(), f) == png.size();
        return std::fclose(f) == 0 && ok;
    }
}
