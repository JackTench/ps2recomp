#!/usr/bin/env python3
"""Rewrite a ps2_vu_recomp manifest so its code comes from the game's ELF instead of snapshots.

    vu_elf_segments.py <manifest.toml> <game.elf> <out.toml> [--elf-name NAME]

A discovery manifest (PS2X_VU_DISCOVER) points at micro-memory snapshots, which are game data. Game
microcode is uploaded from the ELF verbatim (VIF MPG packets), so every snapshot can be described
as pieces of the ELF: this tool covers each snapshot greedily with the longest pair-aligned runs
that occur in the ELF and writes `elf`/`segments` images instead of `code` ones. The result holds
only addresses, so it can be committed; ps2_vu_recomp --elf <game.elf> rebuilds the code from it.
Code not found in the ELF is left out (the runtime interprets it) and reported.
"""
import argparse
import os
import re
import sys

try:
    import tomllib
except ImportError:  # Python < 3.11
    sys.exit("needs Python 3.11+ (tomllib)")


def longest_match(elf, image, pos, end):
    """Longest pair-aligned image[pos:pos+n] (n <= end-pos) found in elf: (n, offset)."""
    lo, hi = 0, (end - pos) // 8
    best = (0, -1)
    while lo < hi:
        mid = (lo + hi + 1) // 2
        off = elf.find(image[pos:pos + mid * 8])
        if off >= 0:
            lo = mid
            best = (mid * 8, off)
        else:
            hi = mid - 1
    return best


def cover(elf, image):
    segments, missing = [], 0
    pos = 0
    zero = b"\0" * 8
    while pos < len(image):
        if image[pos:pos + 8] == zero:
            pos += 8
            continue
        end = pos
        while end < len(image) and image[end:end + 8] != zero:
            end += 8
        while pos < end:
            n, off = longest_match(elf, image, pos, end)
            if n == 0:
                missing += 1
                pos += 8
                continue
            segments.append((pos, off, n))
            pos += n
    return segments, missing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("elf")
    ap.add_argument("out")
    ap.add_argument("--elf-name", default=None, help="elf path written into the output (default: as given)")
    args = ap.parse_args()

    with open(args.manifest, "rb") as f:
        manifest = tomllib.load(f)
    with open(args.elf, "rb") as f:
        elf = f.read()
    base = os.path.dirname(os.path.abspath(args.manifest))
    elf_name = args.elf_name or args.elf

    out = ["# Code images as pieces of the game ELF (vu_elf_segments.py from %s)." % os.path.basename(args.manifest),
           "# Build: ps2_vu_recomp <this file> <out.cpp> --elf <game elf>"]
    if "options" in manifest:
        out.append("\n[options]")
        for k, v in manifest["options"].items():
            out.append('%s = "%s"' % (k, v))
    total_missing = total_pairs = 0
    for img in manifest.get("image", []):
        if "code" not in img:
            sys.exit("%s: already ELF-sourced" % img["name"])
        with open(os.path.join(base, img["code"]), "rb") as f:
            image = f.read()
        segments, missing = cover(elf, image)
        total_missing += missing
        total_pairs += sum(n for _, _, n in segments) // 8 + missing
        out.append("\n[[image]]")
        out.append('name = "%s"' % img["name"])
        out.append("unit = %d" % img.get("unit", 1))
        out.append('elf = "%s"' % elf_name)
        out.append("segments = [%s]" % ", ".join("[0x%x, 0x%x, 0x%x]" % s for s in segments))
        out.append("entries = [%s]" % ", ".join("0x%x" % e for e in img.get("entries", [])))
        out.append("jr_targets = [%s]" % ", ".join("0x%x" % t for t in img.get("jr_targets", [])))
        if missing:
            print("%s: %d pair(s) not found in the ELF" % (img["name"], missing))
    with open(args.out, "w") as f:
        f.write("\n".join(out) + "\n")
    print("%d image(s): %d/%d non-empty pairs found in the ELF" % (len(manifest.get("image", [])),
                                                                  total_pairs - total_missing, total_pairs))


if __name__ == "__main__":
    main()
