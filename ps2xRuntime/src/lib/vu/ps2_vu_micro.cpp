#include "runtime/vu/ps2_vu_micro.h"

#include "runtime/gs/gs_frontend.h"
#include "runtime/gs/ps2_gif_arbiter.h"
#include "runtime/ps2_memory.h"

#include <array>
#include <map>
#include <string>
#include "runtime/ps2_vu1.h"
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <set>
#include <cstdio>
#include <utility>
#include <vector>

namespace ps2vu
{
    namespace
    {
        constexpr uint32_t kSlots = 0x4000u / 8u;

        struct UnitRegistry
        {
            std::vector<std::vector<const MicroRegion *>> byEntry = std::vector<std::vector<const MicroRegion *>>(kSlots);
            // Lookups resolved for one code generation.
            uint64_t generation = ~0ull;
            const uint8_t *codePtr = nullptr;
            std::array<const MicroRegion *, kSlots> resolved{};
            std::array<uint8_t, kSlots> state{}; // 0 unresolved, 1 resolved
            bool any = false;
        };

        UnitRegistry &registry(uint8_t unit)
        {
            static UnitRegistry units[2];
            return units[unit & 1u];
        }

        bool regionMatches(const MicroRegion *region, const uint8_t *code, uint32_t codeSize)
        {
            const uint8_t *expected = region->bytes;
            for (uint32_t i = 0; i < region->rangeCount; ++i)
            {
                const CodeRange &r = region->ranges[i];
                if (r.end > codeSize || r.begin >= r.end)
                    return false;
                if (std::memcmp(code + r.begin, expected, r.end - r.begin) != 0)
                    return false;
                expected += r.end - r.begin;
            }
            return true;
        }

        bool &enabledFlag()
        {
            static bool enabled = []()
            {
                const char *v = std::getenv("PS2X_VU_RECOMPILED");
                return !(v && v[0] == '0');
            }();
            return enabled;
        }

        // End of a program run: everything still in a pipeline retires and PATH1 finishes.
        void flush(MicroEnv &env, Timing &t)
        {
            VU1State &st = *env.st;
            int64_t fin = t.pp.drainCycle(t.cyc);
            for (const auto &reg : t.rf)
                for (int64_t r : reg)
                    fin = maxc(fin, r);
            for (int64_t r : t.ri)
                fin = maxc(fin, r);
            for (int64_t r : t.ra)
                fin = maxc(fin, r);
            Xgkick &xg = xgkickScratch();
            if (xg.active)
            {
                xg.progressTo(env, t.cyc);
                if (xg.active)
                    fin = maxc(fin, xg.finish(env));
            }
            t.pp.commit(st, fin);
            env.cycles = fin;
            env.workingClip = t.wc;
            st.vf[0][0] = 0.0f;
            st.vf[0][1] = 0.0f;
            st.vf[0][2] = 0.0f;
            st.vf[0][3] = 1.0f;
            st.vi[0] = 0;
        }
    }

    bool microImagesEnabled() { return enabledFlag(); }

    bool microVerifyEnabled()
    {
        static const bool enabled = []()
        {
            const char *v = std::getenv("PS2X_VU_VERIFY");
            return v && *v && *v != '0';
        }();
        return enabled;
    }
    void setMicroImagesEnabled(bool enabled) { enabledFlag() = enabled; }

    void registerMicroRegion(const MicroRegion *region)
    {
        UnitRegistry &r = registry(region->unit);
        r.byEntry[(region->entry / 8u) % kSlots].push_back(region);
        r.generation = ~0ull;
        r.any = true;
    }

    const MicroRegion *findMicroRegion(uint8_t unit, const uint8_t *code, uint32_t codeSize,
                                       uint64_t codeGeneration, uint32_t pc)
    {
        UnitRegistry &r = registry(unit);
        if (!r.any)
            return nullptr;
        if (r.generation != codeGeneration || r.codePtr != code)
        {
            r.generation = codeGeneration;
            r.codePtr = code;
            r.state.fill(0);
        }
        const uint32_t slot = (pc / 8u) % kSlots;
        if (r.state[slot])
            return r.resolved[slot];
        const MicroRegion *found = nullptr;
        for (const MicroRegion *region : r.byEntry[slot])
            if (region->entry == pc && regionMatches(region, code, codeSize))
            {
                found = region;
                break;
            }
        r.state[slot] = 1;
        r.resolved[slot] = found;
        return found;
    }

    namespace
    {
        struct Discovery
        {
            std::mutex lock;
            std::string dir;
            struct Snapshot
            {
                uint8_t unit;
                std::set<uint32_t> entries, targets;
            };
            std::map<std::string, Snapshot> snapshots; // by image name
            std::vector<std::string> order;
            uint64_t generation[2] = {~0ull, ~0ull};
            const uint8_t *code[2] = {nullptr, nullptr};
            std::string current[2];

            void writeManifest()
            {
                std::FILE *f = std::fopen((dir + "/manifest.toml").c_str(), "w");
                if (!f)
                    return;
                std::fprintf(f, "# Written by the runtime (PS2X_VU_DISCOVER) for ps2_vu_recomp\n");
                for (const std::string &name : order)
                {
                    const Snapshot &snap = snapshots[name];
                    std::fprintf(f, "\n[[image]]\nname = \"%s\"\nunit = %u\ncode = \"%s.bin\"\nentries = [", name.c_str(),
                                 unsigned(snap.unit), name.c_str());
                    for (uint32_t e : snap.entries)
                        std::fprintf(f, "0x%x, ", e);
                    std::fprintf(f, "]\njr_targets = [");
                    for (uint32_t t : snap.targets)
                        std::fprintf(f, "0x%x, ", t);
                    std::fprintf(f, "]\n");
                }
                std::fclose(f);
            }
        };

        Discovery *discovery()
        {
            static Discovery *d = []() -> Discovery *
            {
                const char *dir = std::getenv("PS2X_VU_DISCOVER");
                if (!dir || !*dir)
                    return nullptr;
                auto *disc = new Discovery;
                disc->dir = dir;
                std::cerr << "[vu-recomp] discovery: writing micro-memory snapshots to " << dir << std::endl;
                return disc;
            }();
            return d;
        }

        void observeInterpreterJump(void *, bool vu0, uint32_t, uint32_t target)
        {
            discoveryNoteTarget(vu0 ? 0u : 1u, target);
        }
    }

    bool discoveryEnabled()
    {
        static const bool enabled = [](){
            Discovery *d = discovery();
            if (d)
                VU1Interpreter::setJumpObserver(observeInterpreterJump, nullptr);
            return d != nullptr;
        }();
        return enabled;
    }

    void discoveryNoteStart(uint8_t unit, const uint8_t *code, uint32_t codeSize, uint64_t codeGeneration, uint32_t pc)
    {
        Discovery *d = discovery();
        if (!d)
            return;
        unit &= 1u;
        std::lock_guard<std::mutex> guard(d->lock);
        bool changed = false;
        if (d->generation[unit] != codeGeneration || d->code[unit] != code)
        {
            d->generation[unit] = codeGeneration;
            d->code[unit] = code;
            uint64_t h = 1469598103934665603ull;
            for (uint32_t i = 0; i < codeSize; ++i)
                h = (h ^ code[i]) * 1099511628211ull;
            char name[40];
            std::snprintf(name, sizeof(name), "vu%u_%016llx", unsigned(unit), static_cast<unsigned long long>(h));
            d->current[unit] = name;
            if (!d->snapshots.count(name))
            {
                if (std::FILE *f = std::fopen((d->dir + "/" + name + ".bin").c_str(), "wb"))
                {
                    std::fwrite(code, 1, codeSize, f);
                    std::fclose(f);
                }
                d->snapshots[name].unit = unit;
                d->order.push_back(name);
                changed = true;
            }
        }
        changed |= d->snapshots[d->current[unit]].entries.insert(pc).second;
        if (changed)
            d->writeManifest();
    }

    void discoveryNoteTarget(uint8_t unit, uint32_t pc)
    {
        Discovery *d = discovery();
        if (!d)
            return;
        unit &= 1u;
        std::lock_guard<std::mutex> guard(d->lock);
        if (d->current[unit].empty())
            return;
        if (d->snapshots[d->current[unit]].targets.insert(pc).second)
            d->writeManifest();
    }

    void reportMissingRegion(uint8_t unit, uint32_t pc)
    {
        discoveryNoteTarget(unit, pc);
        static std::mutex lock;
        static std::set<std::pair<uint8_t, uint32_t>> seen;
        std::lock_guard<std::mutex> guard(lock);
        if (!seen.insert({unit, pc}).second)
            return;
        std::cerr << "[vu-recomp] VU" << int(unit) << " code at 0x" << std::hex << pc << std::dec
                  << " has no recompiled region; the interpreter runs it" << std::endl;
        if (const char *path = std::getenv("PS2X_VU_MISSING"))
        {
            if (std::FILE *f = std::fopen(path, "a"))
            {
                std::fprintf(f, "%u 0x%x\n", unsigned(unit), pc);
                std::fclose(f);
            }
        }
    }

    bool runMicroProgram(MicroEnv &env, uint8_t unit, const uint8_t *code, uint32_t codeSize,
                         uint64_t codeGeneration, uint32_t startPc)
    {
        if (!enabledFlag())
            return false;
        const MicroRegion *region = findMicroRegion(unit, code, codeSize, codeGeneration, startPc);
        if (!region)
            return false;

        Timing t;
        t.wc = env.workingClip;
        xgkickScratch().active = false;
        VU1State &st = *env.st;
        for (;;)
        {
            const uint32_t next = region->fn(env, t);
            if (next == kRegionEnd)
            {
                flush(env, t);
                st.pc = t.endPc;
                st.branchPending = t.endPending;
                st.branchDelay = 0;
                st.ebit = false;
                st.haltAfterDelaySlot = false;
                st.stoppedByD = t.endD;
                st.stoppedByT = t.endT;
                return true;
            }
            uint32_t pc = next & 0xFFFFu;
            if ((next & kRegionHandBack) == 0u && t.cyc < env.cycleLimit)
            {
                region = findMicroRegion(unit, code, codeSize, codeGeneration, pc);
                if (region)
                    continue;
                reportMissingRegion(unit, pc);
            }
            // Hand the rest of the program to the interpreter.
            flush(env, t);
            env.handBack = true;
            env.handBackPc = pc;
            return true;
        }
    }

    Xgkick &xgkickScratch()
    {
        static thread_local Xgkick scratch;
        return scratch;
    }

    void Xgkick::progressTo(MicroEnv &env, int64_t c)
    {
        // One qword every 2 cycles. VU memory cannot change during this call, so the qwords of
        // the current tag that are due by cycle c are copied at once.
        const auto copyQwords = [&](uint32_t count)
        {
            uint32_t from = (sourceAddress + copiedBytes) % env.dataSize;
            uint32_t bytes = count * 16u;
            uint8_t *to = packet + copiedBytes;
            while (bytes != 0u)
            {
                const uint32_t chunk = std::min(bytes, env.dataSize - from);
                std::memcpy(to, env.data + from, chunk);
                to += chunk;
                bytes -= chunk;
                from = 0u;
            }
            copiedBytes += count * 16u;
        };
        while (active && nextCopyCycle <= c)
        {
            if (currentTagEnd != 0u)
            {
                // Payload of a tag already read: its end is inside the buffer (checked below).
                const uint64_t due = static_cast<uint64_t>(c - nextCopyCycle) / 2u + 1u;
                const uint32_t count = static_cast<uint32_t>(std::min<uint64_t>(due, (currentTagEnd - copiedBytes) / 16u));
                copyQwords(count);
                nextCopyCycle += 2 * static_cast<int64_t>(count);
            }
            else
            {
                nextCopyCycle += 2;
                if (copiedBytes > kBufferSize - 16u)
                {
                    env.error = true;
                    active = false;
                    return;
                }
                const uint32_t qwordOffset = copiedBytes;
                copyQwords(1u);
                uint64_t tagLo = 0;
                std::memcpy(&tagLo, packet + qwordOffset, sizeof(tagLo));
                const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
                const uint32_t format = static_cast<uint32_t>((tagLo >> 58) & 0x3u);
                uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
                if (nreg == 0u)
                    nreg = 16u;

                uint64_t tagBytes = 16u;
                if (format == 0u)
                    tagBytes += static_cast<uint64_t>(nloop) * nreg * 16u;
                else if (format == 1u)
                    tagBytes += ((static_cast<uint64_t>(nloop) * nreg + 1u) & ~1ull) * 8u;
                else
                    tagBytes += static_cast<uint64_t>(nloop) * 16u; // IMAGE, and FLG=3 behaves like it

                if (tagBytes > kBufferSize - qwordOffset)
                {
                    env.error = true;
                    active = false;
                    return;
                }
                currentTagEnd = qwordOffset + static_cast<uint32_t>(tagBytes);
                currentTagEop = ((tagLo >> 15) & 1u) != 0u;
                if (currentTagEop)
                    totalBytes = currentTagEnd;
            }

            const int64_t copyCycle = nextCopyCycle - 2; // cycle of the last qword copied
            if (copiedBytes >= currentTagEnd)
            {
                if (currentTagEop)
                {
                    if (env.packetCapture)
                    {
                        const uint8_t *size = reinterpret_cast<const uint8_t *>(&totalBytes);
                        env.packetCapture->insert(env.packetCapture->end(), size, size + 4);
                        env.packetCapture->insert(env.packetCapture->end(), packet, packet + totalBytes);
                    }
                    if (env.memory)
                        env.memory->submitGifPacket(GifPathId::Path1, packet, totalBytes);
                    else if (env.gs)
                        env.gs->processGIFPacket(packet, totalBytes);
                    active = false;
                    finishCycle = copyCycle;
                }
                else
                {
                    currentTagEnd = 0u;
                    currentTagEop = false;
                }
            }
        }
    }

    // Same polynomials as the interpreter's EFU.
    float efuEatan(float value)
    {
        constexpr float coefficients[] = {
            0.999999344348907f, -0.333298563957214f, 0.199465364217758f, -0.13085337519646f,
            0.096420042216778f, -0.055909886956215f, 0.021861229091883f, -0.004054057877511f};
        constexpr float quarterPi = 0.785398185253143f;
        const float squared = value * value;
        float polynomial = coefficients[7];
        for (int index = 6; index >= 0; --index)
            polynomial = coefficients[index] + squared * polynomial;
        return quarterPi + value * polynomial;
    }

    float efuEsin(float value)
    {
        constexpr float coefficients[] = {
            1.0f, -0.166666567325592f, 0.008333025500178f, -0.000198074136279f, 0.000002601886990f};
        const float squared = value * value;
        float polynomial = coefficients[4];
        for (int index = 3; index >= 0; --index)
            polynomial = coefficients[index] + squared * polynomial;
        return value * polynomial;
    }

    float efuEexp(float value)
    {
        constexpr float coefficients[] = {
            0.249998688697815f, 0.031257584691048f, 0.002591371303424f,
            0.000171562001924f, 0.000005430199963f, 0.000000690600018f};
        float polynomial = coefficients[5];
        for (int index = 4; index >= 0; --index)
            polynomial = coefficients[index] + value * polynomial;
        polynomial = 1.0f + value * polynomial;
        polynomial *= polynomial;
        polynomial *= polynomial;
        return polynomial != 0.0f ? 1.0f / polynomial : std::numeric_limits<float>::max();
    }
}
