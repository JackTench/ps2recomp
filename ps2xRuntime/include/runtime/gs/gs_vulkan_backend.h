#pragma once

// GS rasterizer on the GPU (Vulkan compute). GS local memory lives in a device buffer in its native
// swizzled layout and a compute shader (src/lib/gs/shaders/gs_raster.comp) draws batches of
// primitives into it with the same arithmetic as GSCpuBackend, so the two agree pixel for pixel.
//
// CLUT loads also run on the GPU (a CLUT pass before each segment's primitives). Everything else
// (transfers, presentation, primitives the shader does not handle) runs in an embedded GSCpuBackend
// on a host shadow of local memory. The two copies are kept coherent per 8 KiB page: pages the GPU
// wrote are downloaded before CPU work reads them, pages the CPU wrote are uploaded before the next
// GPU batch, and uploads into pages the GPU owns are merged into them on the GPU under a mask.
//
// PS2X_GS=vulkan selects it. PS2X_GS_VERIFY=1 also runs a reference GSCpuBackend and compares the
// memory each GPU batch wrote with it, reporting the first differences.
//
// Upscaling (SetScale, PS2X_GS_SCALE=<1-4>): the GPU keeps scale x scale copies ("layers") of local
// memory and draws every primitive into each, layer (i, j) sampling pixels at a sub-pixel offset of
// (i, j) / scale. Layer 0 samples pixel centres, so it is exactly the 1x picture: the shadow,
// coherence, CPU work, readbacks and verification all deal with layer 0 only. Uploads and merges
// go to every layer; textures drawn upscaled (m_hiresPages) are sampled on the upscaled grid in the
// other layers. Presentation interleaves the layers into a picture scale times larger.

#include "runtime/gs/gs_backend.h"
#include "runtime/gs/gs_cpu_backend.h"
#include "runtime/vk/vk_context.h"

#include <array>
#include <atomic>
#include <bitset>
#include <map>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

class GSVulkanBackend final : public GSRasterBackend
{
public:
    GSVulkanBackend();
    ~GSVulkanBackend() override;

    // Internal resolution scale, 1 (native) to 4; call before Create. PS2X_GS_SCALE overrides it.
    void SetScale(uint32_t scale);
    uint32_t Scale() const { return m_scale; }

    // Creates the Vulkan device and resources. False (with a reason) if the GPU cannot run it.
    bool Create(std::string &error);

    void Initialize(uint8_t *vram, uint32_t vramSize) override;
    void Reset() override;

    void Submit(const GSPrimitiveBatch &batch) override;
    void LoadClut(const GSTex0Reg &tex0, const GSTexClutReg &texclut) override;
    void BeginTransfer(const GSTransferCommand &command) override;
    void UploadImage(const uint8_t *data, uint32_t sizeBytes) override;

    void Flush() override;
    void TextureFlush() override;
    void Sync(GSSyncReason reason) override;
    PresentationFrame Present(const GSPresentationRequest &request) override;
    // Present without the display conversion: brings every page to the CPU (as Present) and copies
    // local memory into `out`, for GSCpuBackend::PresentFromLocalMemory on another thread. With a
    // scale above 1, `out` holds Scale()^2 copies of local memory, one per layer (layer 0 first; the
    // others only where `request` can be displayed from): converting each and interleaving them
    // (InterleaveLayers) gives the upscaled picture.
    void SnapshotForPresent(std::vector<uint8_t> &out, const GSPresentationRequest &request);
    // Pixel (x, y) of layer (i, j) becomes pixel (x * scale + i, y * scale + j). False when the
    // layers' frames differ in size (then `frames[0]` is left as it is).
    static bool InterleaveLayers(std::vector<PresentationFrame> &frames, uint32_t scale, PresentationFrame &out);
    // Prints the statistics line (and PS2X_GS_GPUTIME's GPU time) now and starts counting afresh.
    void ReportStats();

    bool ClearFramebuffer(const GSContext &context, uint32_t rgba) override;
    uint32_t ConsumeLocalToHostBytes(uint8_t *dst, uint32_t maxBytes) override;

    uint32_t ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const override;
    void WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value) override;
    void SnapshotVram(std::vector<uint8_t> &out) const override;
    GSTransferSnapshot GetTransferSnapshot() const override;
    void BeginStream() override
    {
        m_mutex.lock();
        if (m_streamDepth++ == 0u)
            m_streamThread.store(streamThreadToken(), std::memory_order_relaxed);
    }
    void EndStream() override
    {
        if (--m_streamDepth == 0u)
            m_streamThread.store(0u, std::memory_order_relaxed);
        m_mutex.unlock();
    }

    static constexpr uint32_t kPageSize = 8192u;
    static constexpr uint32_t kPageCount = 512u;
    using PageSet = std::bitset<kPageCount>;
    // 256-byte GS blocks, for the exact overlap tests behind the page tests.
    static constexpr uint32_t kBlockCount = 16384u;
    using BlockSet = std::bitset<kBlockCount>;

private:
    struct Buffer
    {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        void *mapped = nullptr;
        VkDeviceSize size = 0;
    };

    // Shader-side records (std430, see gs_raster.comp).
    struct alignas(8) GpuPrim
    {
        double z0, z1, z2;
        uint32_t kind, state;
        int32_t minX, minY, maxX, maxY;
        float fx0, fy0, fx1, fy1, fx2, fy2;
        float winding, invAbsDenom;
        int32_t ux0, uy0;
        float spriteW, spriteH;
        float su0, sv0, su1, sv1;
        uint32_t spriteZ;
        uint32_t rgba0, rgba1, rgba2;
        uint32_t fog;
        float s0, s1, s2, t0, t1, t2, q0, q1, q2;
        uint32_t uv0, uv1, uv2;
        // Texture version epoch (see m_versions) while queued. At flush, bit 31: the primitive reads
        // versions, low bits: where its version list starts in the slot's versions buffer.
        uint32_t epoch;
    };
    static_assert(sizeof(GpuPrim) == 184u, "GpuPrim must match gs_raster.comp's Prim (std430)");

    struct GpuState
    {
        uint32_t fbp, fbw, fpsm, zbp, zpsm;
        uint32_t flags;
        uint32_t test, alpha, fix, fbmsk;
        uint32_t scissorX0, scissorX1, scissorY0, scissorY1;
        uint32_t tbp0, tbw, tpsm, texW, texH, tcc, tfx;
        uint32_t wrapU, wrapV, minU, maxU, minV, maxV;
        uint32_t ta0, ta1, aem;
        uint32_t fogColor;
        uint32_t clut;
        uint32_t clutSnap, clutMode; // GPU CLUT (see m_gpuClut)
    };

    // Pages a primitive touches, and how; and the pixel/texel rectangles they came from, for the
    // block-exact overlap test when pages are shared.
    struct Rect
    {
        int x0, y0, x1, y1;
    };
    struct PrimitivePages
    {
        PageSet frame, depth, texture;
        bool depthUsed = false;
        Rect target{};
        Rect drawn{}; // target without the bounds' slack: the pixels that can be drawn (upscaling)
        Rect texels[4]{};
        int texelRects = 0;
    };

    enum class Fallback : uint8_t
    {
        None,
        Type,
        FrameFormat,
        DepthFormat,
        TextureFormat,
        TargetOverlap,
        Feedback,
        Count
    };

    // What buildPrimitive derives from the draw state alone, kept while the state stays the same.
    struct StateInfo
    {
        bool valid = false;
        GSDrawState key{};
        uint32_t ztest = 0;
        int ofx = 0, ofy = 0;
        bool depthUsed = false;
        GpuState st{};
        Fallback formatFallback = Fallback::None;
        bool texCached = false; // small texture: texPages stands in for per-primitive bounds
        PageSet texPages;
        uint64_t serial = 0; // new for every recomputed st
        // Page shifts of the frame and depth formats; and the pages of the last primitive's page
        // rectangle (page column/row ranges as keys) with what buildPrimitive derives from them.
        uint32_t fpw = 0, fph = 0, zpw = 0, zph = 0;
        bool pagesValid = false;
        uint64_t frameKey = 0, depthKey = 0;
        PageSet frame, depth;
        bool texFast = false;   // the state's texPages stand in for the primitive's texels
        bool depthShare = false; // frame and depth share a page
    };
    const StateInfo &stateInfo(const GSDrawState &state);
    StateInfo m_stateInfo;
    uint64_t m_stateSerial = 0;
    // What m_batchStates.back() was made from: the StateInfo serial and the fields queuing changes.
    struct QueuedStateKey
    {
        uint64_t serial;
        uint32_t flags, clut, clutSnap, clutMode;
        bool operator==(const QueuedStateKey &) const = default;
    };
    QueuedStateKey m_lastQueuedState{};
    uint32_t m_texFastPages = 4;

    uint64_t m_texFastPrims = 0;

    // A batch on its way to the GPU: its records, the pages it uploads, and the fence that says when
    // all of them may be reused. Submissions are not waited for; a slot is only waited on when the
    // ring comes round to it again, or when the CPU needs memory the GPU writes (a download).
    //
    // A slot's command buffer records a stream of segments (page uploads, barrier, dispatch), one per
    // batch cut, and is submitted only when the CPU must wait (a download), at an explicit flush, or
    // when its buffers fill. Records are allocated linearly within the slot.
    struct Slot
    {
        Buffer prims, states, tiles, tilePrims, cluts, staging, versions, clutLoads, clutSnapshots, clutLoadData, merges;
        VkDescriptorSet set = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
        bool pending = false;
        uint32_t primsUsed = 0, statesUsed = 0, tilesUsed = 0, tilePrimsUsed = 0, clutsUsed = 0, stagingPagesUsed = 0, versionsUsed = 0;
        uint32_t clutLoadsUsed = 0, clutSnapshotsUsed = 0, mergesUsed = 0;
        uint32_t segments = 0;
        uint32_t queries = 0; // PS2X_GS_GPUTIME: timestamps written in this slot's query range
        std::vector<std::array<uint32_t, 3>> segmentSizes; // per timed segment: tiles, tile-primitive pairs, most in one tile
    };
    static constexpr uint32_t kSlots = 4;

    enum class FlushReason : uint8_t
    {
        Target,     // the next primitive draws to other frame/depth buffers
        Texture,    // it samples what the batch draws
        Capacity,
        CpuAccess,  // CPU-side work touches pages the batch draws or samples
        Explicit,   // Flush/Sync/Reset/Present/verification
        Hazard,     // it draws over pages an earlier primitive of the batch samples
        Clut,       // a CLUT load reads pages the batch draws
        Count
    };

    Slot &acquireSlot();
    // The slot being recorded (opened on demand), and submitting it.
    Slot &openSlot();
    void submitOpen();
    void submitSlot(Slot &slot);
    void waitSlot(Slot &slot);
    // Nothing submitted is still running on the GPU.
    bool gpuIdle();
    void waitAll();

    bool createBuffer(Buffer &buffer, VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, std::string &error,
                      bool preferDeviceLocal = true);
    void destroyBuffer(Buffer &buffer);
    bool createPipeline(std::string &error);
    void uploadTables();
    // PS2X_GS_SELFTEST=1: checks that the GPU's float arithmetic matches the CPU's bit for bit.
    void runSelfTest();

    // Builds the GPU record of `batch`, or says why the CPU has to draw it. Returns false when the
    // primitive draws nothing at all.
    bool buildPrimitive(const GSPrimitiveBatch &batch, GpuPrim &prim, GpuState &state, PrimitivePages &pages, Fallback &fallback);
    void queuePrimitive(const GpuPrim &prim, const GpuState &state, const GSPrimitiveBatch &batch);
    // Points and lines, as single-pixel primitives (kind 2) the shader writes like any other pixel:
    // the pixels, z, colour and fog come from GSCpuBackend's point/Bresenham code, run here with the
    // same arithmetic. False when the CPU has to draw it (target format or overlap).
    bool submitPixels(const GSPrimitiveBatch &batch);

    // Runs the queued batch on the GPU and waits for it.
    void flushGpu(FlushReason reason = FlushReason::Explicit);
    // Before CPU-side work that reads `read` and writes `write`: runs the GPU batch if its order
    // matters and makes the shadow current for those pages. markCpuWrite after the work.
    // Who asked (for the cut statistics).
    enum class Access : uint8_t
    {
        Clut,
        TransferSetup,
        Upload,
        Clear,
        CpuPrimitive,
        Present,
        Other,
        Count
    };
    // `merged`: written pages that are merged on the GPU instead (see m_mergePages), so not downloaded.
    void cpuAccess(const PageSet &read, const PageSet &write, Access who = Access::Other, const PageSet &merged = PageSet{});
    void markCpuWrite(const PageSet &write);
    void download(const PageSet &pages);
    // Copies of `pages` (same offsets), repeated for `layers` layers `sourceStride`/`destinationStride` apart.
    void recordPageCopies(VkCommandBuffer cmd, VkBuffer source, VkBuffer destination, const PageSet &pages, uint32_t layers = 1u,
                          VkDeviceSize sourceStride = 0, VkDeviceSize destinationStride = 0);
    // Repeats copies into m_vram (and from it, when `source`) for layers 1 and up.
    void replicateToLayers(std::vector<VkBufferCopy> &regions, bool source) const;
    bool createHostCachedBuffer(Buffer &buffer, VkDeviceSize size, std::string &error);
    void submitAndWait(VkCommandBuffer cmd);

    void verifyBatch(const PageSet &written);
    void reportStats();
    // Present up to the display conversion: every page CPU-side, statistics, PS2X_GS_VRAMHASH.
    void preparePresent();

    static PageSet pagesForRect(uint32_t psm, uint32_t block, uint32_t bw, int x0, int y0, int x1, int y1);
    // Adds the blocks of a rectangle; false when the layout is not modelled (callers then assume overlap).
    static bool addBlocksForRect(BlockSet &blocks, uint32_t psm, uint32_t block, uint32_t bw, const Rect &rect);
    template <typename Fn>
    // gsMemLayout: the blocks GSMem's writers touch for any buffer width (rows of floor(bw * 64 /
    // page width) pages) and any position (wrapping at the end of memory), instead of failing where
    // the layout is not whole pages or leaves the 2048x2048 space.
    static bool forEachBlockInRect(uint32_t psm, uint32_t block, uint32_t bw, const Rect &rect, Fn &&fn, bool gsMemLayout = false);
    // Whether two rectangles of local memory share a block, given that they share a page.
    bool blocksOverlap(uint32_t psmA, uint32_t blockA, uint32_t bwA, const Rect *a, int na, uint32_t psmB, uint32_t blockB,
                       uint32_t bwB, const Rect &b);
    // PS2X_GS_SELFTEST: addBlocksForRect against the CPU's pixel addressing.
    void checkBlockLayout();
    static PageSet allPages();
    PageSet transferWritePages() const;
    PageSet transferReadPages() const;

    // The GS frontend calls in from the game thread and the presenter's thread.
    mutable std::recursive_mutex m_mutex;
    // The thread inside BeginStream/EndStream (it holds m_mutex), as streamThreadToken() gives it.
    std::atomic<uintptr_t> m_streamThread{0u};
    uint32_t m_streamDepth = 0u;
    static uintptr_t streamThreadToken()
    {
        static thread_local char token;
        return reinterpret_cast<uintptr_t>(&token);
    }
    ps2vk::Context m_vk;
    bool m_created = false;
    // Upscaling: m_layers = m_scale^2 copies of local memory and its version area in m_vram,
    // m_layerBytes apart (see the class comment).
    uint32_t m_scale = 1, m_layers = 1;
    bool m_scaleFromEnv = false;
    VkDeviceSize m_layerBytes = 0;
    // Where the layers differ: blocks the GPU drew since they were last written by a transfer or
    // the CPU (a mask of 32 blocks per page), and the pages holding any. A texture read from such
    // blocks is upscaled (F_HIRES), and uploads into such pages are merged (keeping the other
    // layers' pixels around what they write).
    std::array<uint32_t, kPageCount> m_hiresBlocks{};
    PageSet m_hiresPages;
    bool m_transferUnscaled = false; // the current transfer's blocks were taken out of m_hiresBlocks
    uint64_t m_hiresCleared = 0, m_hiresPrims = 0; // pages a transfer made 1x again; primitives sampling hi-res
    void markHires(uint32_t psm, uint32_t block, uint32_t bw, const Rect &rect, const PageSet &pages);
    void clearHires(const PageSet &pages);
    Rect m_batchDrawn{4096, 4096, -1, -1}; // union of the batch's PrimitivePages::drawn
    void addDrawn(const Rect &r)
    {
        m_batchDrawn = Rect{std::min(m_batchDrawn.x0, r.x0), std::min(m_batchDrawn.y0, r.y0), std::max(m_batchDrawn.x1, r.x1),
                            std::max(m_batchDrawn.y1, r.y1)};
    }
    bool samplesHires(const GpuState &st, const PrimitivePages &pages);
    // Presentation: layers 1 and up of the hi-res pages, downloaded (layer - 1) * 4 MiB apart.
    Buffer m_layerShadow;
    uint64_t m_hiresLost = 0; // hi-res pages written whole by the CPU (their other layers' detail is gone)
    // Layers 1 and up of `hires` into m_layerShadow.
    void downloadLayers(const PageSet &hires);
    static PageSet displayPages(const GSPresentationRequest &request);
    Buffer m_vram, m_shadow, m_tables, m_debug;
    // Copies of the pages the batch's feedback primitives sample, taken before it draws.
    Buffer m_snapshot;
    bool m_gpuFeedback = true; // PS2X_GS_FEEDBACK_CPU=1 draws feedback primitives on the CPU instead
    Slot m_slots[kSlots];
    uint32_t m_nextSlot = 0;
    Slot *m_open = nullptr;
    uint64_t m_submits = 0;
    int m_debugX = -1, m_debugY = -1;
    VkDescriptorSetLayout m_setLayout = VK_NULL_HANDLE;
    VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;
    VkPipeline m_clutPipeline = VK_NULL_HANDLE;
    VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;
    VkCommandPool m_commandPool = VK_NULL_HANDLE;
    VkCommandBuffer m_cmd = VK_NULL_HANDLE;
    VkFence m_fence = VK_NULL_HANDLE;

    // Draws everything the GPU does not, on the shadow.
    mutable GSCpuBackend m_cpu;
    uint8_t *m_shadowBytes = nullptr;

    // Page coherence: newer on the GPU / newer in the shadow (never both).
    mutable PageSet m_gpuDirty, m_cpuDirty;

    // The batch being built.
    std::vector<GpuPrim> m_batchPrims;
    std::vector<GpuState> m_batchStates;
    std::vector<uint32_t> m_batchCluts;
    PageSet m_batchWritten, m_batchRead;
    PageSet m_batchSnapshot; // pages copied to m_snapshot before the batch draws

    // Texture page versions. A texture upload into pages the open batch has sampled used to cut the
    // batch (94% of all cuts in LCS, which streams textures through a few recycled slots). Instead the
    // pages as the batch's earlier primitives see them are kept: each version is a page of the shadow
    // taken just before the upload, valid for primitives of epochs <= epochEnd (the epoch advances at
    // each such upload). At flush the versions are copied into an area after the 4 MiB of local
    // memory and the shader redirects a flagged primitive's texel reads of a versioned page to the
    // first version whose epochEnd >= its epoch. The host resolves that per primitive at flush: a
    // short list of (page, version) the shader scans (or, rarely, a request to search the table by
    // epoch). PS2X_GS_VERSIONS=0 cuts instead.
    static constexpr uint32_t kVersionSlots = 512u;
    struct VersionEntry
    {
        uint32_t page, epochEnd;
        uint32_t data; // kCpuVersion: staged from the shadow, or kGpuVersion: copied from the GPU's page
    };
    static constexpr uint32_t kGpuVersion = 0xFFFFFFFFu, kCpuVersion = 0u;
    // Versions of pages the GPU owns are copied on the GPU (local memory to the version area), in
    // stream order: recorded before the next command that changes local memory.
    std::vector<VkBufferCopy> m_gpuVersionCopies;
    void recordGpuVersionCopies(VkCommandBuffer cmd);
    // Applies pending upload merges now, in the open slot (with barriers around).
    void flushMerges();
    bool m_gpuVersioning = true;
    uint32_t m_epoch = 0;
    std::vector<VersionEntry> m_versions; // in creation order
    // Versions taken from the shadow go straight into the open slot's staging; their copies into the
    // version area are recorded with the segment's uploads, or before the slot is submitted earlier.
    std::vector<VkBufferCopy> m_stagedVersionCopies;
    void recordStagedVersions(Slot &slot);
    PageSet m_versionedPages;
    std::vector<PageSet> m_primTexture;    // per queued primitive: the texture pages it samples
    // The just-queued primitive's m_primTexture entry.
    void setPrimTexture(const PageSet &pages)
    {
        if (m_primTexture.size() + 1u == m_batchPrims.size())
            m_primTexture.push_back(pages);
        else
        {
            m_primTexture.resize(m_batchPrims.size());
            m_primTexture.back() = pages;
        }
    }
    std::vector<uint32_t> m_versionScratch; // flushGpu's version table before it is copied out
    std::vector<uint32_t> m_versionLists;   // flushGpu's per-primitive version lists (resolveVersionLists)
    std::vector<uint32_t> m_primVersionList; // per queued primitive: its list in m_versionLists, or ~0u
    bool resolveVersionLists(bool search);
    uint64_t m_versionedUploads = 0, m_versionPages = 0;
    // Keeps the batch going through an upload into sampled pages, when it can (see m_versions).
    void versionSampledPages(const PageSet &write);
    bool m_batchHasTarget = false;
    uint32_t m_batchFbp = 0, m_batchFbw = 0, m_batchFpsm = 0, m_batchZbp = 0, m_batchZpsm = 0;
    // CLUT loads on the GPU (PS2X_GS_CLUT_CPU=1: on the shadow, expanded per primitive on the CPU).
    // The GS CLUT buffer lives in m_clutCurrent; a segment's loads are replayed in stream order by
    // the CLUT pass before its primitives draw, each leaving a snapshot that later primitives sample
    // (GpuState::clutSnap). Loads read pages as they were when queued: pages the batch drew cut it
    // first, and pages uploaded afterwards are versioned like sampled texture pages (m_batchClutRead).
    // m_cpu's CLUT is refreshed from the GPU only when a CPU-drawn primitive needs it.
    bool m_gpuClut = true;
    Buffer m_clutCurrent;
    std::vector<uint32_t> m_batchClutLoads; // 8 words per load (gs_raster.comp ClutLoads)
    PageSet m_batchClutRead;
    uint32_t m_clutCbp[2] = {};
    bool m_cpuClutStale = false;
    uint64_t m_gpuClutLoads = 0, m_cpuClutSyncs = 0;
    void syncCpuClut();

    // Uploads into pages the GPU owns (drawn there, newer than the shadow) without downloading them:
    // the upload writes the shadow as usual, m_mask runs the same transfer over m_maskMemory with
    // all-ones data so the bits it wrote are known exactly (nibbles for 4-bit formats, 24 of 32 bits
    // for CT24), and the GPU merges data under that mask into the page before anything reads it
    // (applyMerges: at the next segment, or before a download). The pages stay GPU-owned.
    // Only upscaled by default (the layers keep the pixels drawn there upscaled): at 1x, downloading
    // the page once costs less than merging every later upload into it while it stays GPU-owned
    // (LCS draws into its texture pages every frame, then uploads there for the rest of it). Riot
    // replay 2026-12-02: 20.4 -> 18.0 ms/vblank without merges. PS2X_GS_MERGE=0/1 forces it.
    bool m_gpuMerge = false;
    int m_gpuMergeForced = -1;
    bool m_transferMerges = false; // the current host-to-local transfer runs through m_mask
    std::unique_ptr<GSCpuBackend> m_mask;
    std::vector<uint8_t> m_maskMemory, m_ones;
    PageSet m_mergePages;
    uint64_t m_mergeUploads = 0, m_mergedPages = 0;
    // Records the merge of m_mergePages into `slot`'s command buffer (barriers are the caller's).
    void applyMerges(Slot &slot);
    uint32_t m_lastClut[256] = {};
    bool m_haveLastClut = false; // m_lastClut is the batch's newest CLUT entry
    // What m_lastClut was expanded from: the CLUT generation and the state fields it depends on.
    uint64_t m_lastClutKey[2] = {~0ull, ~0ull};
    std::vector<uint32_t> m_binCounts;
    std::vector<uint32_t> m_binTiles; // tiles with primitives in the batch
    std::vector<std::pair<uint32_t, uint32_t>> m_binPairs;
    std::vector<uint32_t> m_tileScratch, m_tilePrimScratch; // flushGpu's records before they are copied out

    GSTransferCommand m_transfer{};

    // Redundant uploads (PS2X_GS_UPLOAD_SKIP=0: off). LCS sends the same textures to the same place
    // over and over (its texture cache cycles through local memory). Each host-to-local transfer
    // stamps a fresh token on every block it writes; any other write to a page (draws, clears,
    // local-to-local transfers, CPU writes) clears the stamps of the page. A transfer with the same
    // format, position and size as an earlier one whose blocks all still carry its stamp finds
    // memory holding what that one wrote: while its chunks match the earlier transfer's chunks
    // (size and hash, in order) they only advance the transfer, with no swizzle, versioning, merge
    // or dirty marking. The first chunk that differs is written as usual, and so is the rest.
    struct UploadKey
    {
        uint64_t a = 0, b = 0;
        bool operator==(const UploadKey &o) const { return a == o.a && b == o.b; }
    };
    struct UploadKeyHash
    {
        size_t operator()(const UploadKey &k) const noexcept { return static_cast<size_t>((k.a * 0x9E3779B97F4A7C15ull) ^ (k.b * 0xC2B2AE3D27D4EB4Full)); }
    };
    struct UploadRecord
    {
        uint64_t token = 0;
        std::vector<uint64_t> chunks; // hash of each UploadImage chunk, size folded in
    };
    bool m_uploadSkip = true;
    std::vector<uint64_t> m_blockToken; // per block: the transfer that last wrote it, 0 = anything else
    PageSet m_tokenPages;               // pages with a stamped block
    uint64_t m_nextToken = 0;
    std::unordered_map<UploadKey, UploadRecord, UploadKeyHash> m_uploadRecords;
    UploadRecord *m_uploadRecord = nullptr; // the current transfer's record, rebuilt as chunks arrive
    std::vector<uint64_t> m_uploadPrev;     // chunks of the earlier transfer memory still holds
    std::vector<uint32_t> m_uploadBlocks;
    size_t m_uploadNext = 0;     // chunks matched so far; ~0 after a mismatch
    uint64_t m_uploadChunks = 0, m_skippedChunks = 0, m_skippedBytes = 0;
    void beginUploadRecord(const GSTransferCommand &command);
    bool skipUploadChunk(const uint8_t *data, uint32_t sizeBytes); // true: memory already holds it
    // A write other than a tracked upload reaches these pages.
    void unstamp(const PageSet &pages)
    {
        if ((pages & m_tokenPages).any())
            unstampPages(pages);
    }
    void unstampPages(const PageSet &pages);

    // PS2X_GS_VERIFY reference.
    bool m_verify = false;
    std::unique_ptr<GSCpuBackend> m_ref;
    std::vector<uint8_t> m_refMemory;
    std::vector<GpuPrim> m_verifyPrims;   // the batch being verified
    std::vector<GpuState> m_verifyStates;
    void explainMismatch(uint32_t byteAddress);
    uint64_t m_verifyBatches = 0, m_verifyMismatches = 0;
    std::map<uint32_t, uint64_t> m_mismatchSites; // (frame psm << 24) | first differing page -> batches

    // Coverage and cost counters (PS2X_GS_STATS-style report every 600 presents).
    uint64_t m_snapshotPrims = 0, m_snapshotPages = 0;
    uint64_t m_pixelPrimitives = 0, m_pixelsQueued = 0;
    uint64_t m_gpuPrims = 0, m_cpuPrims = 0, m_gpuBatches = 0, m_downloads = 0, m_presents = 0;
    uint64_t m_fallbacks[static_cast<size_t>(Fallback::Count)] = {};
    uint64_t m_flushes[static_cast<size_t>(FlushReason::Count)] = {};
    uint64_t m_slotWaits = 0;
    // Batch cuts by CPU-side access: [who][reads what the batch draws, writes what it draws, writes what it samples].
    uint64_t m_cuts[static_cast<size_t>(Access::Count)][3] = {};

    // PS2X_GS_GPUTIME=1: GPU time per segment from timestamps (3 per segment: start, after the
    // barrier/uploads/snapshot copies, after the dispatch), read back when a slot's fence is waited.
    static constexpr uint32_t kSlotQueries = 3u * 96u;
    bool m_gpuTiming = false;
    VkQueryPool m_queryPool = VK_NULL_HANDLE;
    double m_timestampNs = 1.0;
    uint64_t m_timestampMask = ~0ull;
    uint64_t m_lastSlotEnd = 0;
    uint64_t m_lastSlotFinish = 0;
    struct GpuTime
    {
        double prepNs = 0, dispatchNs = 0, busyNs = 0, idleNs = 0;
        double slotBusyNs = 0, slotIdleNs = 0; // whole slots, first command to last
        uint64_t segments = 0, submits = 0, untimed = 0;
        // by tiles in the segment: 1, 2-4, 5-16, 17-64, 65-256, 257+
        double bucketNs[6] = {};
        uint64_t bucketSegments[6] = {}, bucketPairs[6] = {}, bucketMaxTile[6] = {};
    } m_gpuTime;
    std::chrono::steady_clock::time_point m_gpuTimeSince{};
    void writeTimestamp(Slot &slot);
    void collectTimestamps(Slot &slot);
    uint64_t m_rescued[2] = {}; // page overlap that the block test cleared: target, feedback
    BlockSet m_scratchBlocks;
};
