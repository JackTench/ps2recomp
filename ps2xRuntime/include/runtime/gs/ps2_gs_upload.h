#pragma once

#include <cstdint>

namespace GSMem
{
    // Writes `count` pixels of one row of a host-to-local transfer, starting at (x, y), exactly as the
    // per-pixel Write<format> functions would. `src` holds the pixels as the transfer packs them: 4, 3
    // or 2 bytes per pixel, 1 byte (8-bit formats), or nibbles low first (4-bit formats), where
    // `srcNibble` is the index of the first pixel's nibble. Null for formats a transfer cannot write.
    using ImageRowWriteFn = void (*)(uint8_t *vram, uint32_t bp, uint32_t bw, uint32_t x, uint32_t y, const uint8_t *src,
                                     uint32_t srcNibble, uint32_t count);
    ImageRowWriteFn ImageRowWriter(uint32_t psm);
}
