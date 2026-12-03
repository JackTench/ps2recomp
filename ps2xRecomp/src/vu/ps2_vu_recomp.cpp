// ps2_vu_recomp: static recompiler for VU0/VU1 microprograms.
//
//   ps2_vu_recomp <manifest.toml> <output.cpp> [--elf <game elf>]
//
// The manifest lists code images, each a micro-memory snapshot (code = "file.bin") or pieces of
// the game's ELF (elf = "...", segments = [[vu_address, file_offset, size], ...]), with the entry
// points programs start at (MSCAL/MSCNT/VCALLMS addresses, `entries`) and the JR/JALR targets
// seen at run time (`jr_targets`). The runtime writes such a manifest with PS2X_VU_DISCOVER.
//
// From every entry the tool walks the code reachable without a register jump and emits it as one
// C++ function, a "region": one block per instruction pair with the operation inlined (helpers in
// runtime/vu/ps2_vu_micro.h), the stall computed from the interpreter's latency table
// (runtime/vu/ps2_vu_isa.h), delay slots and E-bit endings resolved statically. JR/JALR leave the
// region and the runtime continues in the region at the target. A region is keyed by its entry
// and its bytes, so it is used wherever micro memory holds the same code, whatever else is loaded.
//
// Flags are computed only where something can read them: status when some code of the unit has
// FSEQ/FSAND/FSOR, MAC for the FMAC ops a MAC reader can observe (all of them if a reader can see
// flags set before its region was entered). VU0 keeps MAC/status exact for the EE (CFC2) unless
// the manifest sets [options] vu0_ee_reads_flags = false.

#include "runtime/vu/ps2_vu_isa.h"

#include <toml.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <cctype>
#include <cstring>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace ps2vu;

namespace
{
    struct Image
    {
        std::string name;
        int unit = 1;
        std::vector<uint8_t> code;
        std::vector<uint32_t> entries;
        std::vector<uint32_t> jrTargets;
    };

    std::string hex(uint32_t v, int width = 4)
    {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%0*X", width, v);
        return buf;
    }

    std::string destSuffix(uint8_t dest)
    {
        std::string s;
        if (dest & 8)
            s += 'x';
        if (dest & 4)
            s += 'y';
        if (dest & 2)
            s += 'z';
        if (dest & 1)
            s += 'w';
        return s;
    }

    bool isBranch(const DecodedPair &d) { return !d.iBit && d.lowerUsage.pipeline == PipelineBranch; }
    uint8_t lowerOp(uint32_t lower) { return static_cast<uint8_t>((lower >> 25) & 0x7Fu); }
    bool isConditional(uint32_t lower)
    {
        const uint8_t op = lowerOp(lower);
        return op == 0x28 || op == 0x29 || (op >= 0x2C && op <= 0x2F);
    }
    bool isRegisterJump(uint32_t lower)
    {
        const uint8_t op = lowerOp(lower);
        return op == 0x24 || op == 0x25;
    }
    // VI registers a branch reads through the "previous instruction wrote it" backup.
    uint16_t branchViReads(const DecodedPair &d)
    {
        if (!isBranch(d))
            return 0;
        return d.lowerUsage.viRead & 0xFFFEu;
    }
    bool readsStatus(const DecodedPair &d)
    {
        if (d.iBit)
            return false;
        const uint8_t op = lowerOp(d.lower);
        return op == 0x14 || op == 0x16 || op == 0x17;
    }
    bool readsMac(const DecodedPair &d)
    {
        if (d.iBit)
            return false;
        const uint8_t op = lowerOp(d.lower);
        return op == 0x18 || op == 0x1A || op == 0x1B;
    }
    bool writesMacFlags(uint32_t upper);

    // ---------------------------------------------------------------------------------------
    // Generation-time pipeline timing.
    //
    // The generated code keeps the current VU cycle in `cyc`. What the generator knows about the
    // ready cycle of each timed resource is tracked relative to it, so stalls against results
    // produced earlier in straight-line code are resolved while generating, and only ready
    // cycles that really depend on the path taken are kept in Timing (T.rf/T.ri/T.ra) and
    // compared at run time. Labels with one predecessor inherit its knowledge; at joins (and
    // whenever the region is left) the pending ready cycles are stored to T, and the label
    // starts from the join of what every predecessor delivers (found by iterating to a fixpoint).
    // ---------------------------------------------------------------------------------------
    enum : int
    {
        kResVf = 0,     // 32 registers x 4 lanes (index reg * 4 + lane)
        kResVi = 128,   // 16
        kResAcc = 144,  // 4 lanes
        kResQ = 148,    // pp.qStall(): ready cycle of the pending FDIV result
        kResP = 149,    // pp.pStall(): ready cycle of the last EFU result
        kResEfu = 151,  // pp.efuResourceReady
        kResPMax = 150, // latest ready cycle of any pending EFU result (only decides commits)
        kResFlags = 152,// latest ready cycle of any pending flag entry (only decides commits)
        kResCount = 153
    };
    bool isPipeRes(int r) { return r >= kResQ; }

    // Largest ready distance a resource can have (bounds what a region entry can inherit).
    int16_t resTop(int r)
    {
        if (r < kResVi)
            return 4;  // FMAC / LSU loads
        if (r < kResAcc)
            return 4;  // ILW
        if (r < kResQ)
            return static_cast<int16_t>(kAccForwardLatency);
        if (r == kResQ)
            return 13; // RSQRT
        if (r == kResFlags)
            return static_cast<int16_t>(kFmacLatency);
        return 54;     // ERCPR..ESIN, EEXP
    }

    struct ResState
    {
        // exact: ready at exactly cyc + v (v > 0). Otherwise ready by cyc + v at the latest
        // (v >= 0, 0 = ready), and when v > 0 the run-time value holds it (inMem).
        // inMem: T holds the ready cycle; else T holds an older one, at most cyc + mem.
        // Pipe resources (Q, P, EFU, ...) are always in memory: Pipes keeps them.
        int16_t v = 0;
        int16_t mem = 0;
        bool exact = false;
        bool inMem = true;
        bool operator==(const ResState &o) const { return v == o.v && mem == o.mem && exact == o.exact && inMem == o.inMem; }
    };

    struct TimingState
    {
        std::array<ResState, kResCount> r{};
        // Something may be queued in the flag FIFO / Q / P pipeline (a commit is not a no-op).
        bool flagsMay = true, qMay = true, pMay = true;
        // Lanes (DEST bit order: x = 8 .. w = 1) known to hold normalised values (no denormal,
        // Inf or NaN), so FMAC ops can skip normalising them. Not timing, but it follows the same
        // control flow: a join keeps what every predecessor knows.
        std::array<uint8_t, 32> vfNorm{};
        uint8_t accNorm = 0;
        bool operator==(const TimingState &o) const
        {
            return r == o.r && flagsMay == o.flagsMay && qMay == o.qMay && pMay == o.pMay && vfNorm == o.vfNorm && accNorm == o.accNorm;
        }

        static TimingState top()
        {
            TimingState t;
            for (int i = 0; i < kResCount; ++i)
                t.r[i].v = resTop(i);
            t.vfNorm[0] = 0xF; // vf0 = (0, 0, 0, 1) always
            return t;
        }
        void advance(int n)
        {
            for (ResState &x : r)
            {
                if (x.exact)
                {
                    x.v = static_cast<int16_t>(x.v - n);
                    if (x.v <= 0)
                    {
                        x.exact = false;
                        x.v = 0;
                    }
                }
                else
                    x.v = static_cast<int16_t>(std::max(0, x.v - n));
                x.mem = static_cast<int16_t>(std::max(0, x.mem - n));
            }
        }
        // What a join label sees after materialize(): every ready cycle in T.
        TimingState stored() const
        {
            TimingState t = *this;
            for (ResState &x : t.r)
            {
                x.exact = false;
                x.inMem = true;
                x.mem = 0;
            }
            return t;
        }
        void joinWith(const TimingState &o)
        {
            for (int i = 0; i < kResCount; ++i)
                r[i].v = std::max(r[i].v, o.r[i].v);
            flagsMay = flagsMay || o.flagsMay;
            qMay = qMay || o.qMay;
            pMay = pMay || o.pMay;
            for (size_t i = 0; i < vfNorm.size(); ++i)
                vfNorm[i] &= o.vfNorm[i];
            accNorm &= o.accNorm;
        }
    };

    class Generator
    {
    public:
        // statusLive: some code of this unit reads the status flags, so every FMAC op maintains
        // them. macAll: MAC flags may be read across a region boundary, so every FMAC op
        // maintains MAC; otherwise only the ops a MAC reader in the region can observe do.
        Generator(const Image &image, uint32_t entry, bool statusLive, bool macAll, std::string &errors)
            : m_img(image), m_vu0(image.unit == 0), m_statusLive(statusLive), m_macAll(macAll), m_errors(errors)
        {
            m_entry = entry & (image.unit == 0 ? 0x0FFFu : 0x3FFFu);
            m_codeSize = static_cast<uint32_t>(image.code.size());
            m_pcMask = m_vu0 ? 0x0FFFu : 0x3FFFu;
            for (uint32_t pc = 0; pc + 8u <= m_codeSize; pc += 8u)
            {
                uint32_t lower, upper;
                std::memcpy(&lower, image.code.data() + pc, 4);
                std::memcpy(&upper, image.code.data() + pc + 4, 4);
                m_pairs.push_back(decodePair(lower, upper, m_vu0));
            }
        }

        bool analyze();
        std::string emit();
        uint32_t codeBegin() const { return m_touched.empty() ? 0u : *m_touched.begin(); }
        uint32_t codeEnd() const { return m_touched.empty() ? 0u : *m_touched.rbegin() + 8u; }
        std::string funcName() const { return m_name; }
        void setName(const std::string &name) { m_name = name; }
        uint32_t entry() const { return m_entry; }
        // Return addresses of BAL/JALR in this region: entry points of the regions a JR comes back to.
        const std::set<uint32_t> &returnPoints() const { return m_returnPoints; }
        bool macLiveIn() const { return m_macLiveIn; }
        void computeMacLiveness();
        const std::set<uint32_t> &touched() const { return m_touched; }
        const std::vector<DecodedPair> &pairs() const { return m_pairs; }

    private:
        const Image &m_img;
        bool m_vu0;
        bool m_statusLive;
        bool m_macAll;
        std::string &m_errors;
        std::map<uint32_t, std::set<uint32_t>> m_succ; // control-flow edges between pairs
        std::set<uint32_t> m_macLive;                  // FMAC ops whose MAC flags a reader can see
        bool m_macLiveIn = false;                      // a reader can see MAC flags from before the entry
        uint32_t m_entry = 0;
        std::string m_name;
        std::set<uint32_t> m_returnPoints;
        uint32_t m_codeSize = 0;
        uint32_t m_pcMask = 0;
        std::vector<DecodedPair> m_pairs;

        std::set<uint32_t> m_normal;     // pairs emitted as ordinary code
        std::set<uint32_t> m_labels;     // pairs that need a label
        std::set<uint32_t> m_loopHeads;  // labels targeted by backward branches
        std::set<uint32_t> m_touched;    // every pair the generated code depends on
        std::set<std::pair<int, int>> m_vfLanes; // (reg, component) with ready times
        std::set<int> m_viRegs;
        std::set<int> m_accLanes;
        std::set<std::pair<uint32_t, int>> m_variantsWanted; // (branch pc, backed-up VI reg)
        std::set<std::pair<uint32_t, int>> m_variantsEmitted;

        const DecodedPair &pair(uint32_t pc) const { return m_pairs[(pc & m_pcMask) / 8u]; }
        uint32_t next(uint32_t pc) const { return pc + 8u >= m_codeSize ? 0u : pc + 8u; }
        uint32_t branchTarget(uint32_t pc) const
        {
            return (pc + 8u + static_cast<uint32_t>(static_cast<int32_t>(fieldImm11(pair(pc).lower)) * 8)) & m_pcMask;
        }

        void fail(uint32_t pc, const std::string &why)
        {
            m_errors += m_img.name + " (region 0x" + hex(m_entry) + "): pc 0x" + hex(pc) + ": " + why + "\n";
        }

        bool checkPair(uint32_t pc);
        void noteTiming(const DecodedPair &d);

        // Generation-time timing (see TimingState).
        TimingState m_ts;
        bool m_counting = false;  // first pass: only count the gotos into each label
        bool m_unreached = false; // the label being emitted has no known entry state yet
        std::map<std::string, int> m_predCount;
        std::map<std::string, TimingState> m_labelIn;   // assumed entry states
        std::map<std::string, TimingState> m_labelNext; // what the predecessors delivered
        uint32_t m_pairQLatency = 0; // set by lowerCode: the pair pushes a Q / P result
        uint32_t m_pairPLatency = 0;
        std::string emitPass();
        std::string entryLabel() const { return "L_" + hex(m_entry); }
        void enterLabel(const std::string &label);
        std::string edgeTo(const std::string &label);
        std::string materialize() const;
        void writeRes(int r, uint32_t latency);
        std::string commitCode();
        std::string resTerm(int r) const;

        // Code emission.
        std::string stall(const DecodedPair &d, uint32_t pc);
        std::string body(uint32_t pc, int backupReg, bool saveBk);
        std::string upperCompute(uint32_t pc, const DecodedPair &d, std::string &write, std::string &push, bool &writesVf0);
        std::string lowerCode(uint32_t pc, const DecodedPair &d, int backupReg, std::string &push);
        std::string readyUpdates(const DecodedPair &d);
        void noteNormalised(const DecodedPair &d);
        std::string emitBranchPair(uint32_t pc, int backupReg);
        std::string emitPlainPair(uint32_t pc);
        std::string gotoPc(uint32_t from, uint32_t pc, const DecodedPair &prev);
        std::string dispatch(uint32_t fromPc, const std::string &targetExpr);
        std::string endAt(const std::string &pcExpr, bool pending, const std::string &pendingTarget);
        std::string terminal(uint32_t pc, int backupReg);
        std::string successor(uint32_t from, uint32_t to);
        int backupFor(uint32_t writerPc, uint32_t succPc) const;
    };

    bool Generator::checkPair(uint32_t pc)
    {
        if (pc + 8u > m_codeSize)
        {
            fail(pc, "outside code memory");
            return false;
        }
        const DecodedPair &d = pair(pc);
        if (d.upperUsage.reserved || d.lowerUsage.reserved)
        {
            fail(pc, "reserved instruction (upper " + hex(d.upper, 8) + ", lower " + hex(d.lower, 8) + ")");
            return false;
        }
        m_touched.insert(pc);
        noteTiming(d);
        return true;
    }

    void Generator::noteTiming(const DecodedPair &d)
    {
        for (const InstructionUsage *u : {&d.upperUsage, &d.lowerUsage})
        {
            for (uint32_t i = 0; i < u->vfReadCount; ++i)
                for (uint32_t c = 0; c < 4; ++c)
                    if (u->vfRead[i].reg != 0 && (u->vfRead[i].lanes & laneForComponent(c)))
                        m_vfLanes.insert({u->vfRead[i].reg, static_cast<int>(c)});
            if (u->vfWrite.reg != 0)
                for (uint32_t c = 0; c < 4; ++c)
                    if (u->vfWrite.lanes & laneForComponent(c))
                        m_vfLanes.insert({u->vfWrite.reg, static_cast<int>(c)});
            for (int r = 1; r < 16; ++r)
                if ((u->viRead | u->viWrite) & (1u << r))
                    m_viRegs.insert(r);
            for (uint32_t c = 0; c < 4; ++c)
                if ((u->accRead | u->accWrite) & laneForComponent(c))
                    m_accLanes.insert(static_cast<int>(c));
        }
    }

    bool Generator::analyze()
    {
        std::vector<uint32_t> work{m_entry};
        const size_t errorsBefore = m_errors.size();

        while (!work.empty())
        {
            uint32_t pc = work.back();
            work.pop_back();
            m_labels.insert(pc);
            while (true)
            {
                if (m_normal.count(pc))
                {
                    m_labels.insert(pc);
                    break;
                }
                if (!checkPair(pc))
                    return false;
                m_normal.insert(pc);
                const DecodedPair &d = pair(pc);

                if (isBranch(d))
                {
                    const uint32_t slot = next(pc);
                    if (!checkPair(slot))
                        return false;
                    const DecodedPair &ds = pair(slot);
                    if (isBranch(ds))
                    {
                        fail(pc, "branch in a branch delay slot");
                        return false;
                    }
                    const uint32_t after = next(slot);
                    std::vector<uint32_t> succ;
                    if (isRegisterJump(d.lower))
                    {
                        if (lowerOp(d.lower) == 0x25)
                            m_returnPoints.insert(after);
                    }
                    else
                    {
                        const uint32_t target = branchTarget(pc);
                        succ.push_back(target);
                        if (target <= pc)
                            m_loopHeads.insert(target);
                        if (lowerOp(d.lower) == 0x21)
                            m_returnPoints.insert(after);
                    }
                    if (isConditional(d.lower))
                        succ.push_back(after);
                    m_succ[pc].insert(slot);
                    if (!d.eBit)
                        for (uint32_t t : succ)
                            m_succ[slot].insert(t);

                    if (d.eBit)
                        break; // the delay slot is the last pair
                    if (ds.eBit)
                    {
                        // The pair after the delay slot (taken or not) is the last one.
                        if (isRegisterJump(d.lower))
                        {
                            fail(pc, "register jump whose delay slot has the E bit");
                            return false;
                        }
                        for (uint32_t s : succ)
                            if (!checkPair(s))
                                return false;
                        break;
                    }
                    for (uint32_t s : succ)
                        work.push_back(s);
                    break;
                }

                m_succ[pc].insert(next(pc));
                if (d.eBit)
                {
                    if (!checkPair(next(pc)))
                        return false;
                    break;
                }
                pc = next(pc);
            }
        }
        return m_errors.size() == errorsBefore;
    }

    // MAC flags are visible kFmacLatency cycles after the FMAC op that sets them, and every pair
    // takes at least one cycle. Walking back from a reader, each flag-setting op fewer than four
    // pairs away may be the visible one, and so may the first one at four or more pairs, which
    // has certainly retired and hides everything older.
    void Generator::computeMacLiveness()
    {
        std::map<uint32_t, std::set<uint32_t>> preds;
        for (const auto &[from, tos] : m_succ)
            for (uint32_t to : tos)
                preds[to].insert(from);
        for (uint32_t reader : m_touched)
        {
            if (!readsMac(pair(reader)))
                continue;
            std::set<std::pair<uint32_t, int>> seen;
            std::vector<std::pair<uint32_t, int>> work{{reader, 0}};
            while (!work.empty())
            {
                const auto [pc, dist] = work.back();
                work.pop_back();
                if (!seen.insert({pc, dist}).second)
                    continue;
                if (pc == m_entry)
                    m_macLiveIn = true; // flags may come from code before this region
                for (uint32_t p : preds[pc])
                {
                    const int d = dist + 1;
                    if (writesMacFlags(pair(p).upper))
                    {
                        m_macLive.insert(p);
                        if (d >= static_cast<int>(kFmacLatency))
                            continue;
                    }
                    if (d < 64)
                        work.push_back({p, std::min(d, static_cast<int>(kFmacLatency))});
                }
            }
        }
    }

    // ---------------------------------------------------------------------------------------
    // Emission helpers
    // ---------------------------------------------------------------------------------------
    std::string rf(int reg, int c) { return "T.rf[" + std::to_string(reg) + "][" + std::to_string(c) + "]"; }
    std::string ri(int reg) { return "T.ri[" + std::to_string(reg) + "]"; }
    std::string ra(int c) { return "T.ra[" + std::to_string(c) + "]"; }

    std::string Generator::resTerm(int r) const
    {
        if (r < kResVi)
            return rf(r / 4, r % 4);
        if (r < kResAcc)
            return ri(r - kResVi);
        if (r < kResQ)
            return ra(r - kResAcc);
        if (r == kResQ)
            return "pp.qStall()";
        if (r == kResP)
            return "pp.pStall()";
        if (r == kResEfu)
            return "pp.efuResourceReady";
        throw std::logic_error("resource without a run-time ready cycle");
    }

    // Stores every ready cycle T does not hold yet (or holds stale and not yet passed). Does not
    // change m_ts: used before leaving the region or jumping to a join label.
    std::string Generator::materialize() const
    {
        std::ostringstream o;
        for (int i = 0; i < kResQ; ++i)
        {
            const ResState &x = m_ts.r[i];
            if (x.inMem)
                continue;
            if (x.exact)
                o << "        " << resTerm(i) << " = cyc + " << x.v << ";\n";
            else if (x.mem > 0)
                o << "        " << resTerm(i) << " = 0;\n";
        }
        return o.str();
    }

    void Generator::writeRes(int r, uint32_t latency)
    {
        if (latency == 0u || static_cast<int>(latency) > resTop(r))
            throw std::logic_error("ready latency " + std::to_string(latency) + " outside the timing model");
        ResState &x = m_ts.r[r];
        if (isPipeRes(r))
        {
            x.v = static_cast<int16_t>(latency);
            x.exact = true;
            return;
        }
        const int16_t memBound = x.inMem ? x.v : x.mem;
        x.v = static_cast<int16_t>(latency);
        x.mem = memBound;
        x.exact = true;
        x.inMem = false;
    }

    // Retire the pipelines at cyc, skipped when nothing can be queued.
    std::string Generator::commitCode()
    {
        TimingState &t = m_ts;
        if (!t.flagsMay && !t.qMay && !t.pMay)
            return "";
        const auto due = [&](int r) { return !t.r[r].exact && t.r[r].v == 0; };
        std::string code;
        if (!t.flagsMay && !t.pMay && due(kResQ))
            code = "        pp.commitQ(st);\n"; // only a due Q result can be queued
        else
            code = "        pp.commit(st, cyc);\n";
        if (due(kResFlags))
            t.flagsMay = false;
        if (due(kResQ))
            t.qMay = false;
        if (due(kResPMax))
            t.pMay = false;
        return code;
    }

    // The stall before a pair. Ready cycles known while generating are folded into a constant;
    // only those that depend on the path taken are compared at run time.
    std::string Generator::stall(const DecodedPair &d, uint32_t pc)
    {
        (void)pc;
        std::set<int> reads;
        for (const InstructionUsage *u : {&d.upperUsage, &d.lowerUsage})
        {
            for (uint32_t i = 0; i < u->vfReadCount; ++i)
                for (uint32_t c = 0; c < 4; ++c)
                    if (u->vfRead[i].reg != 0 && (u->vfRead[i].lanes & laneForComponent(c)))
                        reads.insert(kResVf + u->vfRead[i].reg * 4 + static_cast<int>(c));
            for (int r = 1; r < 16; ++r)
                if (u->viRead & (1u << r))
                    reads.insert(kResVi + r);
            for (uint32_t c = 0; c < 4; ++c)
                if (u->accRead & laneForComponent(c))
                    reads.insert(kResAcc + static_cast<int>(c));
        }
        const InstructionUsage &lu = d.lowerUsage;
        if (lu.pipeline == PipelineFdiv || lu.waitQ)
            reads.insert(kResQ);
        if (lu.pipeline == PipelineEfu && !lu.waitP)
            reads.insert(kResEfu);
        if (lu.waitP)
            reads.insert(kResP);
        const bool kick = lu.pipeline == PipelineXgkick;

        int s = 0;
        for (int r : reads)
            if (m_ts.r[r].exact)
                s = std::max<int>(s, m_ts.r[r].v);
        std::vector<int> dyn;
        for (int r : reads)
            if (!m_ts.r[r].exact && m_ts.r[r].v > s)
                dyn.push_back(r);

        std::ostringstream o;
        if (dyn.empty() && !kick)
        {
            if (s > 0)
            {
                o << "    cyc += " << s << "; // stall\n";
                m_ts.advance(s);
            }
            return o.str();
        }
        // The stall's length is only known at run time: ready cycles that could still be in
        // the future afterwards go to T first.
        for (int i = 0; i < kResQ; ++i)
        {
            ResState &x = m_ts.r[i];
            if (x.exact && x.v > s && !x.inMem)
            {
                o << "    " << resTerm(i) << " = cyc + " << x.v << ";\n";
                x.inMem = true;
            }
        }
        o << "        {\n            int64_t t = cyc" << (s > 0 ? " + " + std::to_string(s) : std::string()) << ";\n";
        for (int r : dyn)
            o << "            t = ps2vu::maxc(t, " << resTerm(r) << ");\n";
        if (kick)
            o << "            if (xg.active) { xg.progressTo(env, cyc); if (xg.active) t = ps2vu::maxc(t, xg.finish(env)); }\n";
        o << "            cyc = t;\n        }\n";
        // cyc advanced by s or more.
        for (ResState &x : m_ts.r)
        {
            x.v = static_cast<int16_t>(std::max(0, x.v - s));
            x.exact = false;
            x.mem = static_cast<int16_t>(std::max(0, x.mem - s));
        }
        for (int r : dyn)
            m_ts.r[r].v = 0; // waited for
        return o.str();
    }

    // FMAC op table: returns false if the upper op is not an FMAC arithmetic op.
    struct FmacInfo
    {
        const char *op;
        const char *rhs;
        int bc;
        bool toAcc;
        bool flags; // writes MAC/status
    };

    bool fmacInfo(uint32_t upper, FmacInfo &info)
    {
        const uint8_t op = upper & 0x3Fu;
        const char *rbc = "ps2vu::RhsBc";
        const char *rq = "ps2vu::RhsQ";
        const char *rI = "ps2vu::RhsI";
        const char *rvt = "ps2vu::RhsVt";
        if (op < 0x3C)
        {
            info.toAcc = false;
            info.flags = true;
            info.bc = op & 3;
            switch (op & 0x3C)
            {
            case 0x00: info.op = "ps2vu::OpAdd"; info.rhs = rbc; return true;
            case 0x04: info.op = "ps2vu::OpSub"; info.rhs = rbc; return true;
            case 0x08: info.op = "ps2vu::OpMadd"; info.rhs = rbc; return true;
            case 0x0C: info.op = "ps2vu::OpMsub"; info.rhs = rbc; return true;
            case 0x10: info.op = "ps2vu::OpMax"; info.rhs = rbc; info.flags = false; return true;
            case 0x14: info.op = "ps2vu::OpMini"; info.rhs = rbc; info.flags = false; return true;
            case 0x18: info.op = "ps2vu::OpMul"; info.rhs = rbc; return true;
            default: break;
            }
            info.bc = 0;
            switch (op)
            {
            case 0x1C: info.op = "ps2vu::OpMul"; info.rhs = rq; return true;
            case 0x1D: info.op = "ps2vu::OpMax"; info.rhs = rI; info.flags = false; return true;
            case 0x1E: info.op = "ps2vu::OpMul"; info.rhs = rI; return true;
            case 0x1F: info.op = "ps2vu::OpMini"; info.rhs = rI; info.flags = false; return true;
            case 0x20: info.op = "ps2vu::OpAdd"; info.rhs = rq; return true;
            case 0x21: info.op = "ps2vu::OpMadd"; info.rhs = rq; return true;
            case 0x22: info.op = "ps2vu::OpAdd"; info.rhs = rI; return true;
            case 0x23: info.op = "ps2vu::OpMadd"; info.rhs = rI; return true;
            case 0x24: info.op = "ps2vu::OpSub"; info.rhs = rq; return true;
            case 0x25: info.op = "ps2vu::OpMsub"; info.rhs = rq; return true;
            case 0x26: info.op = "ps2vu::OpSub"; info.rhs = rI; return true;
            case 0x27: info.op = "ps2vu::OpMsub"; info.rhs = rI; return true;
            case 0x28: info.op = "ps2vu::OpAdd"; info.rhs = rvt; return true;
            case 0x29: info.op = "ps2vu::OpMadd"; info.rhs = rvt; return true;
            case 0x2A: info.op = "ps2vu::OpMul"; info.rhs = rvt; return true;
            case 0x2B: info.op = "ps2vu::OpMax"; info.rhs = rvt; info.flags = false; return true;
            case 0x2C: info.op = "ps2vu::OpSub"; info.rhs = rvt; return true;
            case 0x2D: info.op = "ps2vu::OpMsub"; info.rhs = rvt; return true;
            case 0x2E: info.op = "ps2vu::OpOpmsub"; info.rhs = rvt; return true;
            case 0x2F: info.op = "ps2vu::OpMini"; info.rhs = rvt; info.flags = false; return true;
            default: return false;
            }
        }
        const uint8_t sp = specialOp(upper);
        info.toAcc = true;
        info.flags = true;
        info.bc = sp & 3;
        switch (sp & 0x7C)
        {
        case 0x00: info.op = "ps2vu::OpAdd"; info.rhs = rbc; return true;
        case 0x04: info.op = "ps2vu::OpSub"; info.rhs = rbc; return true;
        case 0x08: info.op = "ps2vu::OpMadd"; info.rhs = rbc; return true;
        case 0x0C: info.op = "ps2vu::OpMsub"; info.rhs = rbc; return true;
        case 0x18: info.op = "ps2vu::OpMul"; info.rhs = rbc; return true;
        default: break;
        }
        info.bc = 0;
        switch (sp)
        {
        case 0x1C: info.op = "ps2vu::OpMul"; info.rhs = rq; return true;
        case 0x1E: info.op = "ps2vu::OpMul"; info.rhs = rI; return true;
        case 0x20: info.op = "ps2vu::OpAdd"; info.rhs = rq; return true;
        case 0x21: info.op = "ps2vu::OpMadd"; info.rhs = rq; return true;
        case 0x22: info.op = "ps2vu::OpAdd"; info.rhs = rI; return true;
        case 0x23: info.op = "ps2vu::OpMadd"; info.rhs = rI; return true;
        case 0x24: info.op = "ps2vu::OpSub"; info.rhs = rq; return true;
        case 0x25: info.op = "ps2vu::OpMsub"; info.rhs = rq; return true;
        case 0x26: info.op = "ps2vu::OpSub"; info.rhs = rI; return true;
        case 0x27: info.op = "ps2vu::OpMsub"; info.rhs = rI; return true;
        case 0x28: info.op = "ps2vu::OpAdd"; info.rhs = rvt; return true;
        case 0x29: info.op = "ps2vu::OpMadd"; info.rhs = rvt; return true;
        case 0x2A: info.op = "ps2vu::OpMul"; info.rhs = rvt; return true;
        case 0x2C: info.op = "ps2vu::OpSub"; info.rhs = rvt; return true;
        case 0x2D: info.op = "ps2vu::OpMsub"; info.rhs = rvt; return true;
        case 0x2E: info.op = "ps2vu::OpOpmula"; info.rhs = rvt; return true;
        default: return false;
        }
    }

    bool writesMacFlags(uint32_t upper)
    {
        FmacInfo f;
        return fmacInfo(upper, f) && f.flags && fieldDest(upper) != 0;
    }

    bool upperReadsQ(uint32_t upper)
    {
        FmacInfo f;
        return fmacInfo(upper, f) && std::string(f.rhs) == "ps2vu::RhsQ";
    }

    std::string Generator::upperCompute(uint32_t pc, const DecodedPair &d, std::string &write, std::string &push, bool &writesVf0)
    {
        const uint32_t up = d.upper;
        const uint8_t dest = fieldDest(up);
        const uint8_t fs = fieldFs(up), ft = fieldFt(up), fd = fieldFd(up);
        std::ostringstream o;
        writesVf0 = false;
        FmacInfo f;
        if (fmacInfo(up, f))
        {
            const bool status = f.flags && m_statusLive;
            const bool mac = f.flags && (status || m_macAll || m_macLive.count(pc));
            // Operands whose used lanes are not known to be normalised (value-only path).
            const std::string op = f.op, rhs = f.rhs;
            const bool opm = op == "ps2vu::OpOpmsub" || op == "ps2vu::OpOpmula";
            const uint8_t used = opm ? 0xE : dest;
            const auto unknown = [](uint8_t have, uint8_t need) { return (have & need) != need; };
            const uint8_t ftUsed = rhs == "ps2vu::RhsBc" ? laneForComponent(f.bc) : rhs == "ps2vu::RhsVt" ? used : 0;
            const bool accUsed = op == "ps2vu::OpMadd" || op == "ps2vu::OpMsub" || op == "ps2vu::OpOpmsub";
            uint32_t norm = 0;
            if (unknown(m_ts.vfNorm[fs], used))
                norm |= 1u;
            if (ftUsed != 0 && unknown(m_ts.vfNorm[ft], ftUsed))
                norm |= 2u;
            if (accUsed && unknown(m_ts.accNorm, dest))
                norm |= 4u;
            o << "        float u[4]; ps2vu::FmacFlags uf; (void)uf;\n";
            o << "        ps2vu::fmac<" << f.op << ", " << f.rhs << ", " << f.bc << ", 0x" << hex(dest, 1) << ", "
              << (mac ? "true" : "false") << ", " << (status ? "true" : "false") << ", " << norm << ">(st, " << int(fs) << ", " << int(ft)
              << ", u, uf);\n";
            if (f.toAcc)
                write = "        ps2vu::writeLanes<0x" + hex(dest, 1) + ">(st.acc, u);\n";
            else if (fd != 0)
                write = "        ps2vu::writeLanes<0x" + hex(dest, 1) + ">(st.vf[" + std::to_string(fd) + "], u);\n";
            else if (dest != 0)
            {
                writesVf0 = true;
                write = "        ps2vu::writeLanes<0x" + hex(dest, 1) + ">(st.vf[0], u);\n";
            }
            if (mac && dest != 0)
            {
                // A lower FSSET in the same pair takes over the status write.
                const bool fsset = !d.iBit && lowerOp(d.lower) == 0x15;
                push = std::string("        pp.pushFlags(st, cyc, uf.mac, uf.status, uf.extraSticky, 0, ps2vu::WritesMac") +
                       (status && !fsset ? " | ps2vu::WritesStatus" : "") + ");\n";
            }
            return o.str();
        }
        const uint8_t sp = specialOp(up);
        if ((up & 0x3Fu) < 0x3Cu)
            return "#error unexpected upper op\n";
        if (sp >= 0x10 && sp <= 0x17)
        {
            o << "        float u[4];\n";
            if (sp <= 0x13)
                o << "        ps2vu::itof<" << int(sp & 3) << ">(st, " << int(fs) << ", u);\n";
            else
                o << "        ps2vu::ftoi<" << int(sp & 3) << ", " << ((m_ts.vfNorm[fs] & dest) != dest ? "true" : "false") << ">(st, "
                  << int(fs) << ", u);\n";
        }
        else if (sp == 0x1D)
            o << "        float u[4];\n        ps2vu::absv<" << ((m_ts.vfNorm[fs] & dest) != dest ? "true" : "false") << ">(st, " << int(fs)
              << ", u);\n";
        else if (sp == 0x1F)
        {
            o << "        wc = ((wc << 6) | (ps2vu::clipFlags(st, " << int(fs) << ", " << int(ft) << ") & 0x3Fu)) & 0xFFFFFFu;\n";
            o << "        const uint32_t clipv = wc;\n";
            const bool fcset = !d.iBit && lowerOp(d.lower) == 0x11;
            if (!fcset)
                push = "        pp.pushFlags(st, cyc, 0, 0, 0, clipv, ps2vu::WritesClip);\n";
            else
                o << "        (void)clipv;\n";
            return o.str();
        }
        else
            return ""; // NOP
        if (ft != 0)
            write = "        ps2vu::writeLanes<0x" + hex(dest, 1) + ">(st.vf[" + std::to_string(ft) + "], u);\n";
        else if (dest != 0)
        {
            writesVf0 = true;
            write = "        ps2vu::writeLanes<0x" + hex(dest, 1) + ">(st.vf[0], u);\n";
        }
        return o.str();
    }

    std::string Generator::lowerCode(uint32_t pc, const DecodedPair &d, int backupReg, std::string &push)
    {
        std::ostringstream o;
        const uint32_t in = d.lower;
        if (d.iBit || in == 0u || in == kLowerNop)
            return "";
        const uint8_t opHi = lowerOp(in);
        const uint8_t dest = fieldDest(in);
        const std::string D = "0x" + hex(dest, 1);
        const uint8_t vfT = fieldFt(in), vfS = fieldFs(in);
        const uint8_t viT = fieldVit(in), viS = fieldVis(in), viD = fieldVid(in);
        const int imm11 = fieldImm11(in);
        const auto vi = [](int r) { return "st.vi[" + std::to_string(r) + "]"; };
        const auto vf = [](int r) { return "st.vf[" + std::to_string(r) + "]"; };
        const auto rb = [&](int r) -> std::string
        {
            if (r == 0)
                return "0";
            if (r == backupReg)
                return "bk";
            return "st.vi[" + std::to_string(r) + "]";
        };
        const std::string sync = "        if (xg.active) xg.progressTo(env, cyc);\n";
        const auto setVi = [&](int r, const std::string &expr) -> std::string
        {
            if (r == 0)
                return "";
            return "        " + vi(r) + " = ps2vu::vi16(" + expr + ");\n";
        };
        const uint32_t target = branchTarget(pc);
        const auto takenTo = [&](const std::string &cond)
        {
            return "        taken = " + cond + "; tgt = 0x" + hex(target) + "u;\n";
        };
        const std::string imm15 = "(int16_t)((int16_t)(0x" + hex(in & 0x7FFu, 3) + ") | (int16_t)(0x" + hex((in >> 10) & 0x7800u, 4) + "))";
        const std::string imm12 = std::to_string(((in >> 21) & 1u) << 11 | (in & 0x7FFu)) + "u";

        switch (opHi)
        {
        case 0x00: // LQ
            if (vfT != 0)
                o << "        ps2vu::loadQ<" << D << ">(env, " << vf(vfT) << ", (uint32_t)(int32_t)(" << vi(viS) << " + (" << imm11 << ")) * 16u);\n";
            return o.str();
        case 0x01: // SQ
            o << sync << "        { uint32_t w[4]; std::memcpy(w, " << vf(vfS) << ", 16); ps2vu::storeWords<" << D << ">(env, (uint32_t)(int32_t)("
              << vi(viT) << " + (" << imm11 << ")) * 16u, w); }\n";
            return o.str();
        case 0x04: // ILW
            if (viT != 0)
                o << setVi(viT, "ps2vu::loadWord<" + D + ">(env, (uint32_t)(int32_t)(" + vi(viS) + " + (" + std::to_string(imm11) + ")) * 16u)");
            return o.str();
        case 0x05: // ISW
            o << sync << "        { const uint32_t v = (uint32_t)(uint16_t)(" << vi(viT) << " & 0xFFFF); const uint32_t w[4] = {v, v, v, v}; ps2vu::storeWords<"
              << D << ">(env, (uint32_t)(int32_t)(" << vi(viS) << " + (" << imm11 << ")) * 16u, w); }\n";
            return o.str();
        case 0x08: // IADDIU
            return setVi(viT, "(int16_t)(" + vi(viS) + " + " + imm15 + ")");
        case 0x09: // ISUBIU
            return setVi(viT, "(int16_t)(" + vi(viS) + " - " + imm15 + ")");
        case 0x10: // FCEQ
            return commitCode() + "        st.vi[1] = ((st.clip & 0xFFFFFFu) == 0x" + hex(in & 0xFFFFFFu, 6) + "u) ? 1 : 0;\n";
        case 0x11: // FCSET
            push += "        pp.pushFlags(st, cyc, 0, 0, 0, 0x" + hex(in & 0xFFFFFFu, 6) + "u, ps2vu::WritesClip);\n";
            return "        wc = 0x" + hex(in & 0xFFFFFFu, 6) + "u;\n";
        case 0x12: // FCAND
            return commitCode() + "        st.vi[1] = ((st.clip & 0x" + hex(in & 0xFFFFFFu, 6) + "u) != 0) ? 1 : 0;\n";
        case 0x13: // FCOR
            return commitCode() + "        st.vi[1] = ((st.clip | 0x" + hex(in & 0xFFFFFFu, 6) + "u) == 0xFFFFFFu) ? 1 : 0;\n";
        case 0x14: // FSEQ
            return viT ? commitCode() + "        " + vi(viT) + " = ((st.status & 0xFFFu) == " + imm12 + ") ? 1 : 0;\n" : "";
        case 0x15: // FSSET
            if (m_statusLive)
                push += "        pp.pushFlags(st, cyc, 0, " + imm12 + " & 0xFC0u, 0, 0, ps2vu::WritesSticky);\n";
            return "";
        case 0x16: // FSAND
            return viT ? commitCode() + "        " + vi(viT) + " = (int32_t)((st.status & 0xFFFu) & " + imm12 + ");\n" : "";
        case 0x17: // FSOR
            return viT ? commitCode() + "        " + vi(viT) + " = (int32_t)((st.status & 0xFFFu) | " + imm12 + ");\n" : "";
        case 0x18: // FMEQ
            return viT ? commitCode() + "        " + vi(viT) + " = ((st.mac & 0xFFFFu) == (uint32_t)(uint16_t)" + vi(viS) + ") ? 1 : 0;\n" : "";
        case 0x1A: // FMAND
            return viT ? commitCode() + "        " + vi(viT) + " = (int32_t)(st.mac & (uint32_t)(uint16_t)" + vi(viS) + ");\n" : "";
        case 0x1B: // FMOR
            return viT ? commitCode() + "        " + vi(viT) + " = (int32_t)(st.mac | (uint32_t)(uint16_t)" + vi(viS) + ");\n" : "";
        case 0x1C: // FCGET
            return viT ? commitCode() + "        " + vi(viT) + " = (int32_t)(st.clip & 0x0FFFu);\n" : "";
        case 0x20: // B
            return takenTo("true");
        case 0x21: // BAL
            return (viT ? "        " + vi(viT) + " = " + std::to_string((pc + 16u) / 8u) + ";\n" : std::string()) + takenTo("true");
        case 0x24: // JR
            return "        taken = true; tgt = ((uint32_t)(uint16_t)" + rb(viS) + " * 8u) & 0x" + hex(m_pcMask) + "u;\n";
        case 0x25: // JALR
            return "        taken = true; tgt = ((uint32_t)(uint16_t)" + rb(viS) + " * 8u) & 0x" + hex(m_pcMask) + "u;\n" +
                   (viT ? "        " + vi(viT) + " = " + std::to_string((pc + 16u) / 8u) + ";\n" : std::string());
        case 0x28:
            return takenTo("(int16_t)" + rb(viS) + " == (int16_t)" + rb(viT));
        case 0x29:
            return takenTo("(int16_t)" + rb(viS) + " != (int16_t)" + rb(viT));
        case 0x2C:
            return takenTo("(int16_t)" + rb(viS) + " < 0");
        case 0x2D:
            return takenTo("(int16_t)" + rb(viS) + " > 0");
        case 0x2E:
            return takenTo("(int16_t)" + rb(viS) + " <= 0");
        case 0x2F:
            return takenTo("(int16_t)" + rb(viS) + " >= 0");
        case 0x40:
            break;
        default:
            return "#error unsupported lower op\n";
        }

        const uint8_t funct = in & 0x3Fu;
        switch (funct)
        {
        case 0x30:
            return setVi(viD, "(int16_t)(" + vi(viS) + " + " + vi(viT) + ")");
        case 0x31:
            return setVi(viD, "(int16_t)(" + vi(viS) + " - " + vi(viT) + ")");
        case 0x32:
        {
            const int imm5 = static_cast<int16_t>(static_cast<int32_t>((in >> 6) & 0x1Fu) << 27 >> 27);
            return setVi(viT, "(int16_t)(" + vi(viS) + " + (" + std::to_string(imm5) + "))");
        }
        case 0x34:
            return setVi(viD, vi(viS) + " & " + vi(viT));
        case 0x35:
            return setVi(viD, vi(viS) + " | " + vi(viT));
        default:
            break;
        }

        const uint8_t sp = specialOp(in);
        const int fsf = (in >> 21) & 3, ftf = (in >> 23) & 3;
        const auto lanesOf = [&](const std::string &value)
        {
            if (vfT == 0)
                return std::string();
            return "        { const float v = " + value + "; const float l[4] = {v, v, v, v}; ps2vu::writeLanes<" + D + ">(" + vf(vfT) + ", l); }\n";
        };
        switch (sp)
        {
        case 0x30: // MOVE
            if (vfT != 0)
                o << "        { float l[4]; std::memcpy(l, " << vf(vfS) << ", 16); ps2vu::writeLanes<" << D << ">(" << vf(vfT) << ", l); }\n";
            return o.str();
        case 0x31: // MR32
            if (vfT != 0)
                o << "        { const float l[4] = {" << vf(vfS) << "[1], " << vf(vfS) << "[2], " << vf(vfS) << "[3], " << vf(vfS) << "[0]}; ps2vu::writeLanes<" << D << ">(" << vf(vfT) << ", l); }\n";
            return o.str();
        case 0x34: // LQI
            if (vfT != 0)
                o << "        ps2vu::loadQ<" << D << ">(env, " << vf(vfT) << ", (uint32_t)(uint16_t)" << vi(viS) << " * 16u);\n";
            o << setVi(viS, "(int16_t)(" + vi(viS) + " + 1)");
            return o.str();
        case 0x35: // SQI
            o << sync << "        { uint32_t w[4]; std::memcpy(w, " << vf(vfS) << ", 16); ps2vu::storeWords<" << D << ">(env, (uint32_t)(uint16_t)" << vi(viT) << " * 16u, w); }\n";
            o << setVi(viT, "(int16_t)(" + vi(viT) + " + 1)");
            return o.str();
        case 0x36: // LQD
            o << setVi(viS, "(int16_t)(" + vi(viS) + " - 1)");
            if (vfT != 0)
                o << "        ps2vu::loadQ<" << D << ">(env, " << vf(vfT) << ", (uint32_t)(uint16_t)" << vi(viS) << " * 16u);\n";
            return o.str();
        case 0x37: // SQD
            o << setVi(viT, "(int16_t)(" + vi(viT) + " - 1)");
            o << sync << "        { uint32_t w[4]; std::memcpy(w, " << vf(vfS) << ", 16); ps2vu::storeWords<" << D << ">(env, (uint32_t)(uint16_t)" << vi(viT) << " * 16u, w); }\n";
            return o.str();
        case 0x38: // DIV
            m_pairQLatency = 7u;
            o << commitCode() << "        { float r; uint32_t di; ps2vu::divide(ps2vu::norm(" << vf(vfS) << "[" << fsf << "]), ps2vu::norm(" << vf(vfT) << "[" << ftf
              << "]), r, di); pp.pushQ(cyc, r, 7u, di); }\n";
            return o.str();
        case 0x39: // SQRT
            m_pairQLatency = 7u;
            o << commitCode() << "        { const float v = ps2vu::norm(" << vf(vfT) << "[" << ftf << "]); pp.pushQ(cyc, std::sqrt(std::fabs(v)), 7u, v < 0.0f ? 0x10u : 0u); }\n";
            return o.str();
        case 0x3A: // RSQRT
            m_pairQLatency = 13u;
            o << commitCode() << "        { float r; uint32_t di; ps2vu::rsqrt(ps2vu::norm(" << vf(vfS) << "[" << fsf << "]), ps2vu::norm(" << vf(vfT) << "[" << ftf
              << "]), r, di); pp.pushQ(cyc, r, 13u, di); }\n";
            return o.str();
        case 0x3B: // WAITQ
            return "";
        case 0x3C: // MTIR
            return setVi(viT, "(int32_t)(int16_t)(ps2vu::fbits(" + vf(vfS) + "[" + std::to_string(fsf) + "]) & 0xFFFFu)");
        case 0x3D: // MFIR
            if (vfT != 0)
                o << "        { const int32_t v = (int32_t)(int16_t)(" << vi(viS) << " & 0xFFFF); float l[4]; std::memcpy(&l[0], &v, 4); l[1] = l[0]; l[2] = l[0]; l[3] = l[0]; ps2vu::writeLanes<"
                  << D << ">(" << vf(vfT) << ", l); }\n";
            return o.str();
        case 0x3E: // ILWR
            return setVi(viT, "ps2vu::loadWord<" + D + ">(env, (uint32_t)(uint16_t)" + vi(viS) + " * 16u)");
        case 0x3F: // ISWR
            o << sync << "        { const uint32_t v = (uint32_t)(uint16_t)(" << vi(viT) << " & 0xFFFF); const uint32_t w[4] = {v, v, v, v}; ps2vu::storeWords<"
              << D << ">(env, (uint32_t)(uint16_t)" << vi(viS) << " * 16u, w); }\n";
            return o.str();
        case 0x40: // RNEXT
            o << "        st.r = (((st.r << 1) ^ ((st.r >> 4) & 1u) ^ ((st.r >> 22) & 1u)) & 0x007FFFFFu) | 0x3F800000u;\n";
            o << lanesOf("ps2vu::bitsf(st.r)");
            return o.str();
        case 0x41: // RGET
            return lanesOf("ps2vu::bitsf(st.r)");
        case 0x42: // RINIT
            return "        st.r = 0x3F800000u | (ps2vu::fbits(" + vf(vfS) + "[" + std::to_string(fsf) + "]) & 0x007FFFFFu);\n";
        case 0x43: // RXOR
            return "        st.r = 0x3F800000u | ((st.r ^ ps2vu::fbits(" + vf(vfS) + "[" + std::to_string(fsf) + "])) & 0x007FFFFFu);\n";
        case 0x64: // MFP
            return commitCode() + lanesOf("st.p");
        case 0x68: // XTOP
            return setVi(viT, "(int32_t)(st.top & 0x3FFu)");
        case 0x69: // XITOP
            return setVi(viT, "(int32_t)(st.itop & 0x3FFu)");
        case 0x6C: // XGKICK
            return "        xg.start(env, (uint32_t)(uint16_t)" + vi(viS) + ", cyc);\n";
        default:
            break;
        }
        if (sp >= 0x70 && sp <= 0x7D && sp != 0x7B)
        {
            const int lat = d.lowerUsage.latency;
            const std::string x = "ps2vu::norm(" + vf(vfS) + "[0])", y = "ps2vu::norm(" + vf(vfS) + "[1])", z = "ps2vu::norm(" + vf(vfS) + "[2])";
            const std::string c = "ps2vu::norm(" + vf(vfS) + "[" + std::to_string(fsf) + "])";
            std::string value;
            switch (sp)
            {
            case 0x70: value = "[&]{ const float x = " + x + ", y = " + y + ", z = " + z + "; return x * x + y * y + z * z; }()"; break;
            case 0x71: value = "[&]{ const float x = " + x + ", y = " + y + ", z = " + z + "; const float s = x * x + y * y + z * z; return s != 0.0f ? 1.0f / s : s; }()"; break;
            case 0x72: value = "[&]{ const float x = " + x + ", y = " + y + ", z = " + z + "; return std::sqrt(x * x + y * y + z * z); }()"; break;
            case 0x73: value = "[&]{ const float x = " + x + ", y = " + y + ", z = " + z + "; const float l = std::sqrt(x * x + y * y + z * z); return l != 0.0f ? 1.0f / l : l; }()"; break;
            case 0x74: value = "[&]{ const float x = " + x + ", y = " + y + "; return x != 0.0f ? ps2vu::efuEatan(y / x) : 0.0f; }()"; break;
            case 0x75: value = "[&]{ const float x = " + x + ", z = " + z + "; return x != 0.0f ? ps2vu::efuEatan(z / x) : 0.0f; }()"; break;
            case 0x76: value = "[&]{ float s = 0.0f; for (int c = 0; c < 4; ++c) s += ps2vu::norm(" + vf(vfS) + "[c]); return s; }()"; break;
            case 0x77: value = "[&]{ float r = " + c + "; if (r >= 0.0f) { r = std::sqrt(r); if (r != 0.0f) r = 1.0f / r; } return r; }()"; break;
            case 0x78: value = "[&]{ const float v = " + c + "; return v >= 0.0f ? std::sqrt(v) : v; }()"; break;
            case 0x79: value = "ps2vu::efuEsin(" + c + ")"; break;
            case 0x7A: value = "[&]{ const float v = " + c + "; return v != 0.0f ? 1.0f / v : v; }()"; break;
            case 0x7C: value = "ps2vu::efuEatan(" + c + ")"; break;
            case 0x7D: value = "ps2vu::efuEexp(" + c + ")"; break;
            default: break;
            }
            m_pairPLatency = static_cast<uint32_t>(lat);
            return commitCode() + "        pp.pushP(cyc, " + value + ", " + std::to_string(lat) + "u);\n";
        }
        if (sp == 0x7B) // WAITP
            return "";
        return "#error unsupported lower special\n";
    }

    // The pair's results: ready cycles relative to its issue cycle (cyc before the increment).
    std::string Generator::readyUpdates(const DecodedPair &d)
    {
        const VfAccess lw = d.lowerUsage.vfWrite;
        if (lw.reg != 0 && d.suppressedLowerVf != lw.reg)
            for (uint32_t c = 0; c < 4; ++c)
                if (lw.lanes & laneForComponent(c))
                    writeRes(kResVf + lw.reg * 4 + static_cast<int>(c), writeLatency(d.lowerUsage));
        const VfAccess uw = d.upperUsage.vfWrite;
        if (uw.reg != 0)
            for (uint32_t c = 0; c < 4; ++c)
                if (uw.lanes & laneForComponent(c))
                    writeRes(kResVf + uw.reg * 4 + static_cast<int>(c), writeLatency(d.upperUsage));
        for (int r = 1; r < 16; ++r)
            if (d.lowerUsage.viWrite & (1u << r))
                writeRes(kResVi + r, viWriteLatency(d.lowerUsage));
        for (uint32_t c = 0; c < 4; ++c)
            if (d.upperUsage.accWrite & laneForComponent(c))
                writeRes(kResAcc + static_cast<int>(c), kAccForwardLatency);
        return "";
    }

    // What the pair leaves normalised: FMAC, ITOF and ABS results are; anything a lower op writes
    // (loads, moves, MFIR, ...) and FTOI results are not known to be.
    void Generator::noteNormalised(const DecodedPair &d)
    {
        const VfAccess lw = d.lowerUsage.vfWrite;
        if (lw.reg != 0 && d.suppressedLowerVf != lw.reg)
        {
            // MOVE / MR32 copy bits, so they carry what is known about the source (as it was
            // before this pair: the upper result is written afterwards).
            uint8_t known = 0;
            if (!d.iBit && lowerOp(d.lower) == 0x40 && (d.lower & 0x3Fu) >= 0x3Cu)
            {
                const uint8_t sp = specialOp(d.lower);
                const uint8_t src = m_ts.vfNorm[fieldFs(d.lower)];
                if (sp == 0x30) // MOVE
                    known = src;
                else if (sp == 0x31) // MR32: x <- y, y <- z, z <- w, w <- x
                    known = static_cast<uint8_t>(((src << 1) & 0xEu) | ((src >> 3) & 1u));
            }
            m_ts.vfNorm[lw.reg] = static_cast<uint8_t>((m_ts.vfNorm[lw.reg] & ~lw.lanes) | (known & lw.lanes));
        }
        const VfAccess uw = d.upperUsage.vfWrite;
        if (uw.reg != 0)
        {
            FmacInfo f;
            const uint8_t sp = specialOp(d.upper);
            const bool special = (d.upper & 0x3Fu) >= 0x3Cu;
            const bool normalised = fmacInfo(d.upper, f) || (special && ((sp >= 0x10 && sp <= 0x13) || sp == 0x1D));
            if (normalised)
                m_ts.vfNorm[uw.reg] |= uw.lanes;
            else
                m_ts.vfNorm[uw.reg] &= static_cast<uint8_t>(~uw.lanes);
        }
        m_ts.accNorm |= d.upperUsage.accWrite;
    }

    std::string disasmComment(const DecodedPair &d)
    {
        std::ostringstream o;
        o << "upper " << hex(d.upper, 8) << (d.iBit ? " I" : "") << (d.eBit ? " E" : "") << (d.dBit ? " D" : "") << (d.tBit ? " T" : "")
          << " | lower " << hex(d.lower, 8);
        return o.str();
    }

    // One pair: stall, operation, ready times, one cycle. Branch pairs leave taken/tgt set.
    std::string Generator::body(uint32_t pc, int backupReg, bool saveBk)
    {
        const DecodedPair &d = pair(pc);
        std::ostringstream o;
        o << "    // 0x" << hex(pc) << ": " << disasmComment(d) << "\n";
        o << stall(d, pc);
        o << "    {\n";
        m_pairQLatency = 0;
        m_pairPLatency = 0;
        if (upperReadsQ(d.upper))
            o << commitCode();
        std::string upperWrite, upperPush, lowerPush;
        bool writesVf0 = false;
        o << upperCompute(pc, d, upperWrite, upperPush, writesVf0);
        const bool lowerReadsVf0 = vfReadLanes(d.lowerUsage, 0) != 0;
        if (writesVf0 && lowerReadsVf0)
            o << upperWrite; // the lower op sees it; vf0 is restored after the pair
        if (saveBk)
            o << "        bk = st.vi[" << __builtin_ctz(d.lowerUsage.viWrite & 0xFFFEu) << "];\n";
        const uint8_t suppressed = d.suppressedLowerVf;
        if (suppressed != 0)
            o << "        float keep[4]; std::memcpy(keep, st.vf[" << int(suppressed) << "], 16);\n";
        o << lowerCode(pc, d, backupReg, lowerPush);
        if (suppressed != 0)
            o << "        std::memcpy(st.vf[" << int(suppressed) << "], keep, 16); // the upper write wins\n";
        if (d.iBit)
        {
            o << "        st.i = ps2vu::norm(ps2vu::bitsf(0x" << hex(d.lower, 8) << "u));\n";
        }
        if (!writesVf0)
            o << upperWrite;
        else if (lowerReadsVf0)
            o << "        st.vf[0][0] = 0.0f; st.vf[0][1] = 0.0f; st.vf[0][2] = 0.0f; st.vf[0][3] = 1.0f;\n";
        o << upperPush << lowerPush;
        o << readyUpdates(d);
        noteNormalised(d);
        if ((upperPush + lowerPush).find("pp.pushFlags(") != std::string::npos)
        {
            writeRes(kResFlags, kFmacLatency);
            m_ts.flagsMay = true;
        }
        if (m_pairQLatency != 0u)
        {
            writeRes(kResQ, m_pairQLatency);
            m_ts.qMay = true;
        }
        if (m_pairPLatency != 0u)
        {
            writeRes(kResP, m_pairPLatency);
            if (m_pairPLatency > 1u)
                writeRes(kResEfu, m_pairPLatency - 1u);
            ResState &pm = m_ts.r[kResPMax];
            pm.v = std::max<int16_t>(pm.v, static_cast<int16_t>(m_pairPLatency));
            pm.exact = false;
            m_ts.pMay = true;
        }
        o << "        cyc += 1;\n";
        o << "    }\n";
        m_ts.advance(1);
        return o.str();
    }

    // Writer at writerPc backs up VI r for the branch at succPc: returns r or -1.
    int Generator::backupFor(uint32_t writerPc, uint32_t succPc) const
    {
        const DecodedPair &w = pair(writerPc);
        if (w.iBit || !w.lowerUsage.delaysNextBranchRead)
            return -1;
        const uint16_t written = w.lowerUsage.viWrite & 0xFFFEu;
        if (!written || !m_normal.count(succPc))
            return -1;
        const DecodedPair &s = pair(succPc);
        if (!(branchViReads(s) & written))
            return -1;
        return __builtin_ctz(written);
    }

    std::string Generator::endAt(const std::string &pcExpr, bool pending, const std::string &pendingTarget)
    {
        std::ostringstream o;
        o << materialize();
        o << "        T.cyc = cyc; T.endPc = " << pcExpr << "; T.endPending = " << (pending ? "true" : "false") << ";";
        if (pending)
            o << " st.branchTarget = " << pendingTarget << ";";
        o << " return ps2vu::kRegionEnd;\n";
        return o.str();
    }

    // The last pair of the program (the one after an E-bit pair).
    std::string Generator::terminal(uint32_t pc, int backupReg)
    {
        const DecodedPair &d = pair(pc);
        std::ostringstream o;
        o << body(pc, backupReg, false);
        if (isBranch(d))
        {
            // Its branch is still pending when the program stops.
            o << "    if (taken) {\n" << endAt("0x" + hex(next(pc)) + "u", true, "tgt") << "    }\n";
        }
        o << endAt("0x" + hex(next(pc)) + "u", false, "");
        return o.str();
    }

    // Register jumps leave the region; the runtime continues in the region at the target.
    std::string Generator::dispatch(uint32_t fromPc, const std::string &targetExpr)
    {
        (void)fromPc;
        return materialize() + "        T.cyc = cyc; return " + targetExpr + ";\n";
    }

    // Transfer from the pair at `from` (already executed) to `to`.
    std::string Generator::successor(uint32_t from, uint32_t to)
    {
        const int bk = backupFor(from, to);
        std::string label = "L_" + hex(to);
        if (bk > 0)
        {
            m_variantsWanted.insert({to, bk});
            label += "_bk" + std::to_string(bk);
        }
        return edgeTo(label) + "    goto " + label + ";\n";
    }

    std::string haltCheck(const DecodedPair &d, std::string &cond)
    {
        cond.clear();
        if (d.dBit && d.tBit)
            cond = "(st.dBitEnabled || st.tBitEnabled)";
        else if (d.dBit)
            cond = "st.dBitEnabled";
        else if (d.tBit)
            cond = "st.tBitEnabled";
        if (cond.empty())
            return "";
        return std::string("T.endD = ") + (d.dBit ? "st.dBitEnabled" : "false") + "; T.endT = " + (d.tBit ? "st.tBitEnabled" : "false") + ";";
    }

    std::string Generator::emitBranchPair(uint32_t pc, int backupReg)
    {
        const DecodedPair &d = pair(pc);
        const uint32_t slot = next(pc);
        const DecodedPair &ds = pair(slot);
        const uint32_t after = next(slot);
        std::ostringstream o;
        o << body(pc, backupReg, false);
        // The delay slot saves the VI value it overwrites when a branch that follows must see the old one.
        const bool slotSaves = !isRegisterJump(d.lower) && !ds.eBit && !d.eBit &&
                               (backupFor(slot, branchTarget(pc)) > 0 || (isConditional(d.lower) && backupFor(slot, after) > 0));
        o << body(slot, -1, slotSaves);
        o << "    if (taken) st.branchTarget = tgt;\n";
        std::string haltCond;
        const std::string haltSet = haltCheck(d, haltCond);
        if (d.eBit)
        {
            // The delay slot was the last pair.
            o << "    if (taken) {\n" << endAt("tgt", false, "") << "    }\n" << endAt("0x" + hex(after) + "u", false, "");
            return o.str();
        }
        if (!haltCond.empty())
        {
            o << "    if (" << haltCond << ") { " << haltSet << "\n";
            o << "    if (taken) {\n" << endAt("tgt", false, "") << "    }\n" << endAt("0x" + hex(after) + "u", false, "") << "    }\n";
        }
        if (ds.eBit)
        {
            const uint32_t target = branchTarget(pc);
            if (isConditional(d.lower))
            {
                const TimingState before = m_ts;
                o << "    if (taken) {\n" << terminal(target, -1) << "    }\n";
                m_ts = before;
                o << terminal(after, -1);
            }
            else
                o << terminal(target, -1);
            return o.str();
        }
        if (isRegisterJump(d.lower))
        {
            o << "    {\n" << dispatch(pc, "tgt") << "    }\n";
            return o.str();
        }
        const uint32_t target = branchTarget(pc);
        if (isConditional(d.lower))
        {
            o << "    if (taken) {\n" << successor(slot, target) << "    }\n";
            o << successor(slot, after);
        }
        else
            o << successor(slot, target);
        return o.str();
    }

    std::string Generator::emitPlainPair(uint32_t pc)
    {
        const DecodedPair &d = pair(pc);
        std::ostringstream o;
        o << body(pc, -1, !d.eBit && backupFor(pc, next(pc)) > 0);
        std::string haltCond;
        const std::string haltSet = haltCheck(d, haltCond);
        if (!haltCond.empty())
            o << "    if (" << haltCond << ") { " << haltSet << "\n" << endAt("0x" + hex(next(pc)) + "u", false, "") << "    }\n";
        if (d.eBit)
        {
            o << terminal(next(pc), -1);
            return o.str();
        }
        o << successor(pc, next(pc));
        return o.str();
    }

    void Generator::enterLabel(const std::string &label)
    {
        m_unreached = false;
        if (m_counting)
        {
            m_ts = TimingState::top();
            return;
        }
        const auto it = m_labelIn.find(label);
        if (it == m_labelIn.end())
        {
            m_unreached = true; // not reached yet in the fixpoint iteration; code is discarded

            m_ts = TimingState::top();
        }
        else
            m_ts = it->second;
    }

    // A goto to label: a label with one predecessor continues with what is known here; at a join
    // the ready cycles go to T and the label's entry state is the join of its predecessors'.
    std::string Generator::edgeTo(const std::string &label)
    {
        if (m_counting)
        {
            ++m_predCount[label];
            return "";
        }
        const bool join = label == entryLabel() || m_predCount[label] != 1;
        if (m_unreached)
            return join ? materialize() : "";
        if (!join)
        {
            m_labelNext[label] = m_ts;
            return "";
        }
        const TimingState stored = m_ts.stored();
        const auto it = m_labelNext.find(label);
        if (it == m_labelNext.end())
            m_labelNext.emplace(label, stored);
        else
            it->second.joinWith(stored);
        return materialize();
    }

    std::string Generator::emitPass()
    {
        m_variantsWanted.clear();
        m_variantsEmitted.clear();
        std::ostringstream o;
        o << "static uint32_t " << m_name << "(ps2vu::MicroEnv &env, ps2vu::Timing &T)\n{\n";
        o << "    VU1State &st = *env.st;\n";
        o << "    ps2vu::Pipes &pp = T.pp;\n";
        o << "    ps2vu::Xgkick &xg = ps2vu::xgkickScratch();\n";
        o << "    uint32_t &wc = T.wc;\n";
        o << "    int32_t &bk = T.bk;\n";
        o << "    int64_t cyc = T.cyc;\n";
        o << "    bool taken = false;\n";
        o << "    uint32_t tgt = 0;\n";
        o << "    (void)pp; (void)xg; (void)wc; (void)bk; (void)taken; (void)tgt;\n";
        o << "    goto L_" << hex(m_entry) << ";\n\n";

        for (uint32_t pc : m_normal)
        {
            const DecodedPair &d = pair(pc);
            const std::string label = "L_" + hex(pc);
            enterLabel(label);
            o << label << ":\n";
            if (m_loopHeads.count(pc))
                o << "    if (cyc >= env.cycleLimit) {\n" << materialize() << "        T.cyc = cyc; return ps2vu::kRegionHandBack | 0x" << hex(pc) << "u;\n    }\n";
            if (isBranch(d))
                o << emitBranchPair(pc, -1);
            else
                o << emitPlainPair(pc);
            o << "\n";
        }
        // Branch variants entered right after an instruction whose VI write the branch must not see.
        while (true)
        {
            std::vector<std::pair<uint32_t, int>> todo;
            for (const auto &v : m_variantsWanted)
                if (!m_variantsEmitted.count(v))
                    todo.push_back(v);
            if (todo.empty())
                break;
            for (const auto &[pc, reg] : todo)
            {
                m_variantsEmitted.insert({pc, reg});
                const std::string label = "L_" + hex(pc) + "_bk" + std::to_string(reg);
                enterLabel(label);
                o << label << ":\n";
                o << emitBranchPair(pc, reg) << "\n";
            }
        }
        o << "}\n";
        return o.str();
    }

    // Emits the region: one pass counting the predecessors of each label, then passes until
    // the entry state assumed for every label is what its predecessors deliver.
    std::string Generator::emit()
    {
        m_counting = true;
        m_predCount.clear();
        emitPass();
        m_counting = false;

        m_labelIn.clear();
        m_labelIn[entryLabel()] = TimingState::top();
        for (int pass = 0; pass < 1000; ++pass)
        {
            m_labelNext.clear();
            m_labelNext[entryLabel()] = TimingState::top();
            const std::string text = emitPass();
            // Labels still unreached now are dead code (e.g. a pair only ever entered as a _bk
            // variant); they keep the conservative entry state.
            if (m_labelNext == m_labelIn)
                return text;
            m_labelIn = m_labelNext;
        }
        throw std::logic_error(m_name + ": timing analysis did not converge");
    }
}

namespace
{
    std::vector<uint8_t> readFile(const std::string &path)
    {
        std::ifstream in(path, std::ios::binary);
        if (!in)
            throw std::runtime_error("cannot read " + path);
        return std::vector<uint8_t>((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    }

    std::string sanitize(const std::string &name)
    {
        std::string out;
        for (char c : name)
            out += (std::isalnum(static_cast<unsigned char>(c)) ? c : '_');
        return out;
    }

    uint64_t fnv(const uint8_t *data, size_t size, uint64_t h = 1469598103934665603ull)
    {
        for (size_t i = 0; i < size; ++i)
            h = (h ^ data[i]) * 1099511628211ull;
        return h;
    }
}

int main(int argc, char **argv)
{
    if (argc < 3)
    {
        std::cerr << "usage: ps2_vu_recomp <manifest.toml> <output.cpp> [--elf <game elf>]\n";
        return 2;
    }
    const std::string manifestPath = argv[1];
    const std::string outputPath = argv[2];
    std::string baseDir = manifestPath;
    {
        const size_t slash = baseDir.find_last_of('/');
        baseDir = slash == std::string::npos ? std::string(".") : baseDir.substr(0, slash);
    }

    std::vector<Image> images;
    std::string flagsMode = "auto";
    // VU0's MAC/status flags are EE-visible (CFC2 vi16/vi17) after a program ends, so by default
    // VU0 maintains them after every FMAC op. A game whose EE code never reads them sets
    // [options] vu0_ee_reads_flags = false: VU0 then computes them only where VU0 code reads them.
    bool vu0EeReadsFlags = true;
    std::map<std::string, std::vector<uint8_t>> fileCache;
    // --elf <path>: the file "elf" segments are read from (overrides the manifest's paths).
    std::string elfOverride;
    for (int i = 3; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--elf")
            elfOverride = argv[i + 1];
    try
    {
        const auto data = toml::parse(manifestPath);
        if (data.contains("options"))
        {
            flagsMode = toml::find_or<std::string>(data.at("options"), "flags", "auto");
            vu0EeReadsFlags = toml::find_or<bool>(data.at("options"), "vu0_ee_reads_flags", true);
        }
        for (const auto &entry : toml::find<toml::array>(data, "image"))
        {
            Image img;
            img.name = sanitize(toml::find<std::string>(entry, "name"));
            img.unit = toml::find_or<int>(entry, "unit", 1);
            const uint32_t codeSize = img.unit == 0 ? 0x1000u : 0x4000u;
            const auto resolve = [&](std::string path)
            {
                if (!path.empty() && path[0] != '/')
                    path = baseDir + "/" + path;
                return path;
            };
            if (entry.contains("code"))
            {
                // A micro-memory snapshot.
                img.code = readFile(resolve(toml::find<std::string>(entry, "code")));
            }
            else
            {
                // Pieces of a file (the game's ELF): segments = [[vu_address, file_offset, size], ...].
                const std::string elfPath = elfOverride.empty() ? resolve(toml::find<std::string>(entry, "elf")) : elfOverride;
                if (!fileCache.count(elfPath))
                    fileCache[elfPath] = readFile(elfPath);
                const std::vector<uint8_t> &file = fileCache[elfPath];
                img.code.assign(codeSize, 0);
                for (const auto &seg : toml::find<std::vector<std::vector<int64_t>>>(entry, "segments"))
                {
                    if (seg.size() != 3 || seg[0] < 0 || seg[1] < 0 || seg[2] < 0 ||
                        static_cast<uint64_t>(seg[0] + seg[2]) > codeSize || static_cast<uint64_t>(seg[1] + seg[2]) > file.size())
                        throw std::runtime_error(img.name + ": bad segment");
                    std::memcpy(img.code.data() + seg[0], file.data() + seg[1], static_cast<size_t>(seg[2]));
                }
            }
            if (img.code.size() < codeSize)
                img.code.resize(codeSize, 0);
            img.code.resize(codeSize);
            for (const auto v : toml::find<std::vector<int64_t>>(entry, "entries"))
                img.entries.push_back(static_cast<uint32_t>(v));
            if (entry.contains("jr_targets"))
                for (const auto v : toml::find<std::vector<int64_t>>(entry, "jr_targets"))
                    img.jrTargets.push_back(static_cast<uint32_t>(v));
            images.push_back(std::move(img));
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "ps2_vu_recomp: " << e.what() << "\n";
        return 1;
    }

    // Regions: one per (image, entry), entries growing with the BAL/JALR return points found.
    // Identical regions (same unit, entry and bytes) from different images are emitted once.
    struct Region
    {
        const Image *image;
        uint32_t entry;
        std::vector<std::pair<uint32_t, uint32_t>> ranges;
        std::string key;
        std::string name;
    };
    std::string errors;
    std::vector<Region> regions;
    std::set<std::string> keys;
    bool statusLive[2] = {false, false};
    bool macAll[2] = {false, false};
    size_t skipped = 0;
    for (const Image &img : images)
    {
        std::vector<uint32_t> work(img.entries.begin(), img.entries.end());
        work.insert(work.end(), img.jrTargets.begin(), img.jrTargets.end());
        std::set<uint32_t> done;
        while (!work.empty())
        {
            const uint32_t entry = work.back() & (img.unit == 0 ? 0x0FFFu : 0x3FFFu);
            work.pop_back();
            if (!done.insert(entry).second)
                continue;
            Generator gen(img, entry, true, true, errors);
            if (!gen.analyze())
            {
                ++skipped;
                continue;
            }
            for (uint32_t r : gen.returnPoints())
                work.push_back(r);
            gen.computeMacLiveness();
            macAll[img.unit & 1] |= gen.macLiveIn();
            Region region{&img, entry, {}, {}, {}};
            for (uint32_t pc : gen.touched())
            {
                if (!region.ranges.empty() && region.ranges.back().second == pc)
                    region.ranges.back().second = pc + 8u;
                else
                    region.ranges.push_back({pc, pc + 8u});
                statusLive[img.unit & 1] |= readsStatus(gen.pairs()[pc / 8u]);
            }
            std::string key = std::to_string(img.unit) + ":" + std::to_string(entry);
            for (const auto &[b, e] : region.ranges)
            {
                key += ":" + std::to_string(b) + "-" + std::to_string(e) + "=";
                key.append(reinterpret_cast<const char *>(img.code.data() + b), e - b);
            }
            if (!keys.insert(key).second)
                continue;
            char name[64];
            std::snprintf(name, sizeof(name), "vu%d_%04x_%012llx", img.unit, entry,
                          static_cast<unsigned long long>(fnv(reinterpret_cast<const uint8_t *>(key.data()), key.size()) & 0xFFFFFFFFFFFFull));
            region.name = name;
            region.key = std::move(key);
            regions.push_back(std::move(region));
        }
    }
    if (!errors.empty())
        std::cerr << errors;

    std::ostringstream out;
    out << "// Generated by ps2_vu_recomp from " << manifestPath << ". Do not edit.\n";
    out << "#include \"runtime/vu/ps2_vu_micro.h\"\n\n#include <cmath>\n#include <cstring>\n\n";
    out << "#if defined(__clang__)\n#pragma clang diagnostic ignored \"-Wunused-label\"\n#pragma clang diagnostic ignored \"-Wunused-variable\"\n#endif\n\n";
    out << "namespace\n{\n";
    size_t pairCount = 0;
    for (const Region &region : regions)
    {
        const Image &img = *region.image;
        const bool exactAll = flagsMode == "exact";
        // VU0's MAC/status/clip are visible to the EE afterwards (CFC2), so VU0 keeps them exact
        // unless the manifest says the EE never reads them.
        const bool status = exactAll || statusLive[img.unit & 1] || (img.unit == 0 && vu0EeReadsFlags);
        const bool mac = status || macAll[img.unit & 1];
        std::string ignored;
        Generator gen(img, region.entry, status, mac, ignored);
        gen.analyze();
        gen.computeMacLiveness();
        gen.setName(region.name);
        pairCount += gen.touched().size();

        out << "// ---- " << region.name << ": VU" << img.unit << " entry 0x" << hex(region.entry) << ", " << gen.touched().size()
            << " pairs, from " << img.name << ", MAC " << (mac ? "always" : "where read") << ", status "
            << (status ? "maintained" : "not read") << "\n";
        out << gen.emit() << "\n";
        out << "const ps2vu::CodeRange kRanges_" << region.name << "[] = {";
        for (const auto &[b, e] : region.ranges)
            out << "{0x" << hex(b) << ", 0x" << hex(e) << "}, ";
        out << "};\n";
        out << "const uint8_t kBytes_" << region.name << "[] = {";
        size_t n = 0;
        for (const auto &[b, e] : region.ranges)
            for (uint32_t i = b; i < e; ++i, ++n)
                out << (n % 24 == 0 ? "\n    " : "") << "0x" << hex(img.code[i], 2) << ",";
        out << "\n};\n";
        out << "const ps2vu::MicroRegion kRegion_" << region.name << " = {\"" << region.name << "\", " << img.unit << ", 0x"
            << hex(region.entry) << ", kRanges_" << region.name << ", " << region.ranges.size() << "u, kBytes_" << region.name
            << ", " << region.name << ", " << (mac ? "true" : "false") << ", " << (status ? "true" : "false") << "};\n\n";
    }
    out << "struct VuRegionRegistration\n{\n    VuRegionRegistration()\n    {\n";
    for (const Region &region : regions)
        out << "        ps2vu::registerMicroRegion(&kRegion_" << region.name << ");\n";
    out << "    }\n} s_vuRegionRegistration;\n}\n";
    std::cerr << "ps2_vu_recomp: " << regions.size() << " region(s), " << pairCount << " pairs";
    if (skipped)
        std::cerr << ", " << skipped << " entr" << (skipped == 1 ? "y" : "ies") << " skipped";
    std::cerr << "\n";

    std::ofstream file(outputPath);
    file << out.str();
    if (!file)
    {
        std::cerr << "ps2_vu_recomp: cannot write " << outputPath << "\n";
        return 1;
    }
    return 0;
}
