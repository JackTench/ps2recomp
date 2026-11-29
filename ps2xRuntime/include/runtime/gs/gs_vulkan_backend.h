#pragma once

// GS rasterizer on the GPU (Vulkan compute). GS local memory lives in a device buffer in its native
// swizzled layout and a compute shader (src/lib/gs/shaders/gs_raster.comp) draws batches of
// primitives into it with the same arithmetic as GSCpuBackend, so the two agree pixel for pixel.
//
// Everything else (transfers, CLUT loads, presentation, primitives the shader does not handle yet)
// runs in an embedded GSCpuBackend on a host shadow of local memory. The two copies are kept
// coherent per 8 KiB page: pages the GPU wrote are downloaded before CPU work reads or writes them,
// and pages the CPU wrote are uploaded before the next GPU batch.
//
// PS2X_GS=vulkan selects it. PS2X_GS_VERIFY=1 also runs a reference GSCpuBackend and compares the
// memory each GPU batch wrote with it, reporting the first differences.

#include "runtime/gs/gs_backend.h"
#include "runtime/gs/gs_cpu_backend.h"
#include "runtime/vk/vk_context.h"

#include <bitset>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class GSVulkanBackend final : public GSRasterBackend
{
public:
    GSVulkanBackend();
    ~GSVulkanBackend() override;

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

    bool ClearFramebuffer(const GSContext &context, uint32_t rgba) override;
    uint32_t ConsumeLocalToHostBytes(uint8_t *dst, uint32_t maxBytes) override;

    uint32_t ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const override;
    void WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value) override;
    void SnapshotVram(std::vector<uint8_t> &out) const override;
    GSTransferSnapshot GetTransferSnapshot() const override;

    static constexpr uint32_t kPageSize = 8192u;
    static constexpr uint32_t kPageCount = 512u;
    using PageSet = std::bitset<kPageCount>;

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
    };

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
        uint32_t pad0, pad1;
    };

    // Pages a primitive touches, and how.
    struct PrimitivePages
    {
        PageSet frame, depth, texture;
        bool depthUsed = false;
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

    bool createBuffer(Buffer &buffer, VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, std::string &error);
    void destroyBuffer(Buffer &buffer);
    bool createPipeline(std::string &error);
    void uploadTables();
    // PS2X_GS_SELFTEST=1: checks that the GPU's float arithmetic matches the CPU's bit for bit.
    void runSelfTest();

    // Builds the GPU record of `batch`, or says why the CPU has to draw it. Returns false when the
    // primitive draws nothing at all.
    bool buildPrimitive(const GSPrimitiveBatch &batch, GpuPrim &prim, GpuState &state, PrimitivePages &pages, Fallback &fallback);
    void queuePrimitive(const GpuPrim &prim, const GpuState &state, const GSPrimitiveBatch &batch);

    // Runs the queued batch on the GPU and waits for it.
    void flushGpu();
    // Before CPU-side work that reads `read` and writes `write`: runs the GPU batch if its order
    // matters and makes the shadow current for those pages. markCpuWrite after the work.
    void cpuAccess(const PageSet &read, const PageSet &write);
    void markCpuWrite(const PageSet &write);
    void download(const PageSet &pages);
    void recordPageCopies(VkCommandBuffer cmd, const PageSet &pages, bool upload);
    void submitAndWait(VkCommandBuffer cmd);

    void verifyBatch(const PageSet &written);
    void reportStats();

    static PageSet pagesForRect(uint32_t psm, uint32_t block, uint32_t bw, int x0, int y0, int x1, int y1);
    static PageSet allPages();
    PageSet transferWritePages() const;
    PageSet transferReadPages() const;

    // The GS frontend calls in from the game thread and the presenter's thread.
    mutable std::recursive_mutex m_mutex;
    ps2vk::Context m_vk;
    bool m_created = false;
    Buffer m_vram, m_shadow, m_tables, m_prims, m_states, m_tiles, m_tilePrims, m_cluts, m_debug;
    int m_debugX = -1, m_debugY = -1;
    VkDescriptorSetLayout m_setLayout = VK_NULL_HANDLE;
    VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;
    VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet m_set = VK_NULL_HANDLE;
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
    bool m_batchHasTarget = false;
    uint32_t m_batchFbp = 0, m_batchFbw = 0, m_batchFpsm = 0, m_batchZbp = 0, m_batchZpsm = 0;
    uint32_t m_lastClut[256] = {};
    bool m_haveLastClut = false;
    std::vector<uint32_t> m_binCounts;
    std::vector<std::pair<uint32_t, uint32_t>> m_binPairs;

    GSTransferCommand m_transfer{};

    // PS2X_GS_VERIFY reference.
    bool m_verify = false;
    std::unique_ptr<GSCpuBackend> m_ref;
    std::vector<uint8_t> m_refMemory;
    std::vector<GpuPrim> m_verifyPrims;   // the batch being verified
    std::vector<GpuState> m_verifyStates;
    void explainMismatch(uint32_t byteAddress);
    uint64_t m_verifyBatches = 0, m_verifyMismatches = 0;

    // Coverage and cost counters (PS2X_GS_STATS-style report every 600 presents).
    uint64_t m_gpuPrims = 0, m_cpuPrims = 0, m_gpuBatches = 0, m_downloads = 0, m_presents = 0;
    uint64_t m_fallbacks[static_cast<size_t>(Fallback::Count)] = {};
};
