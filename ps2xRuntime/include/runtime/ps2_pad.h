#ifndef PS2_PAD_H
#define PS2_PAD_H

#include <cstddef>
#include <cstdint>
#include <ostream>
#include <string>
#include <vector>

class PSPadBackend
{
public:
    PSPadBackend() = default;
    ~PSPadBackend() = default;

    bool readState(int port, int slot, uint8_t *data, size_t size);
};

// Scripted input for unattended runs (PS2X_PAD_SCRIPT). Entries are comma-separated
// "seconds:input[+input...][:hold_ms]". An input is a button name (cross, start, l1, ...)
// or a stick axis "lx=", "ly=", "rx=", "ry=" with a value from -1 to 1 (ly=-1 pushes the
// left stick up). Example: "25:start,27:cross:250,60:ly=-1+lx=0.5:2000".
namespace ps2_pad_script
{
    enum StickAxis
    {
        kStickLX = 0,
        kStickLY,
        kStickRX,
        kStickRY,
        kStickAxisCount
    };

    struct Entry
    {
        double atSeconds = 0.0;
        double holdSeconds = 0.15;
        uint16_t buttons = 0u;  // PS2 button bits, set = pressed
        uint8_t stickMask = 0u; // bit n set = entry drives StickAxis n
        uint8_t stick[kStickAxisCount] = {0x80, 0x80, 0x80, 0x80};
    };

    struct State
    {
        uint16_t buttons = 0u;
        uint8_t stickMask = 0u;
        uint8_t stick[kStickAxisCount] = {0x80, 0x80, 0x80, 0x80};
    };

    // Unknown inputs are reported to errors (when given) and skipped.
    std::vector<Entry> parse(const std::string &text, std::ostream *errors = nullptr);

    // Buttons of all active entries are combined; for a stick axis the last active
    // entry in script order wins.
    State stateAt(const std::vector<Entry> &script, double seconds);
}

#endif
