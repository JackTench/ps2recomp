// Built with -ffp-contract=off (see CMakeLists.txt): primitive setup below must round exactly as
// GSCpuBackend's does, and as the shader's `precise` arithmetic.

#include "runtime/gs/gs_vulkan_backend.h"

#include "runtime/gs/ps2_gs_common.h"
#include "runtime/gs/ps2_gs_memory.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <random>

namespace GSMem
{
    // Defined in ps2_gs_memory.cpp.
    extern PixelStorageTraits<P8>::PageLookupTableT PageTableP8;
    extern PixelStorageTraits<P4>::PageLookupTableT PageTableP4;
}

namespace
{
    const uint32_t kRasterSpirv[] =
#include "gs_raster.comp.inc"
        ;
    const uint32_t kClutSpirv[] =
#include "gs_clut.comp.inc"
        ;
    const uint32_t kSelfTestSpirv[] =
#include "gs_selftest.comp.inc"
        ;

    constexpr uint32_t kMemorySize = 4u * 1024u * 1024u;
    constexpr uint32_t kTileSize = 16u;
    constexpr uint32_t kTileGrid = 2048u / kTileSize; // tiles per row/column of the 2048x2048 GS space
    // Per batch (one segment)...
    constexpr uint32_t kMaxPrims = 16384u;
    constexpr uint32_t kMaxStates = 4096u;
    constexpr uint32_t kMaxCluts = 1024u;
    constexpr uint32_t kMaxTilePrims = 1u << 20;
    constexpr uint32_t kMaxTiles = kTileGrid * kTileGrid;
    // ...and per slot (a stream of segments).
    constexpr uint32_t kSlotPrims = 2u * kMaxPrims;
    constexpr uint32_t kSlotStates = 2u * kMaxStates;
    constexpr uint32_t kSlotCluts = 2u * kMaxCluts;
    constexpr uint32_t kSlotTilePrims = 2u * kMaxTilePrims;
    constexpr uint32_t kSlotTiles = 2u * kMaxTiles;
    constexpr uint32_t kSlotStagingPages = 1024u;
    // Per segment with versions: (first, count) per page, then (epochEnd, slot) per version.
    constexpr uint32_t kVersionTableWords = 2u * 512u + 2u * 512u;
    // Per versioned primitive, after the table (GSVulkanBackend::resolveVersionLists): the entry
    // count, then page | version << 16 per page it reads from a version; or kVersionSearch then its
    // epoch (the shader searches the table). Consecutive primitives share equal lists.
    constexpr uint32_t kVersionSearch = 0x80000000u;
    constexpr uint32_t kMaxVersionListEntries = 15u;
    constexpr uint32_t kMaxSegmentListWords = 2u * kMaxPrims; // search lists need at most 2 words per primitive
    constexpr uint32_t kSlotVersionWords = 16u * kVersionTableWords + 2u * kMaxSegmentListWords;
    constexpr uint32_t kTableEntries = 45056u;
    // GPU CLUT loads: per segment, and per slot (loads; snapshots = loads + one per segment).
    constexpr uint32_t kMaxClutLoads = 512u;
    constexpr uint32_t kSlotClutLoads = 4u * kMaxClutLoads;
    constexpr uint32_t kSlotClutSnapshots = 2u * kSlotClutLoads;
    constexpr uint32_t kClutCurrent = 0xFFFFFFFEu; // GpuState::clutSnap: the current CLUT buffer
    constexpr uint32_t kBindings = 15u;
    // Upload merges per slot (gs_raster.comp Merges).
    constexpr uint32_t kMergeWords = 4u + 2u * 2048u;
    constexpr uint32_t kSlotMerges = 512u;

    // State.flags (gs_raster.comp)
    constexpr uint32_t F_TME = 1u, F_FST = 2u, F_IIP = 4u, F_FGE = 8u, F_ABE = 16u, F_PABE = 32u, F_LINEAR = 64u,
                       F_ZMASK = 128u, F_FBA = 256u, F_SNAPSHOT = 512u, F_HIRES = 1024u;

    bool isTargetFormat(uint32_t psm)
    {
        switch (psm)
        {
        case GS_PSM_CT32: case GS_PSM_CT24: case GS_PSM_CT16: case GS_PSM_CT16S:
        case GS_PSM_Z32: case GS_PSM_Z24: case GS_PSM_Z16: case GS_PSM_Z16S:
            return true;
        }
        return false;
    }

    bool isTextureFormat(uint32_t psm)
    {
        switch (psm)
        {
        case GS_PSM_CT32: case GS_PSM_CT24: case GS_PSM_CT16: case GS_PSM_CT16S:
        case GS_PSM_T8: case GS_PSM_T4: case GS_PSM_T8H: case GS_PSM_T4HL: case GS_PSM_T4HH:
        case GS_PSM_Z32: case GS_PSM_Z24: case GS_PSM_Z16: case GS_PSM_Z16S:
            return true;
        }
        return false;
    }

    bool isIndexed(uint32_t psm)
    {
        return psm == GS_PSM_T8 || psm == GS_PSM_T4 || psm == GS_PSM_T8H || psm == GS_PSM_T4HL || psm == GS_PSM_T4HH;
    }

    // Page extent (pixels) of a format's layout.
    void pageExtent(uint32_t psm, uint32_t &w, uint32_t &h)
    {
        switch (psm)
        {
        case GS_PSM_CT16: case GS_PSM_CT16S: case GS_PSM_Z16: case GS_PSM_Z16S:
            w = 64u; h = 64u; return;
        case GS_PSM_T8:
            w = 128u; h = 64u; return;
        case GS_PSM_T4:
            w = 128u; h = 128u; return;
        default:
            w = 64u; h = 32u; return;
        }
    }

    // pageExtent as shifts: page width and height are powers of two.
    void pageShift(uint32_t psm, uint32_t &w, uint32_t &h)
    {
        switch (psm)
        {
        case GS_PSM_CT16: case GS_PSM_CT16S: case GS_PSM_Z16: case GS_PSM_Z16S:
            w = 6u; h = 6u; return;
        case GS_PSM_T8:
            w = 7u; h = 6u; return;
        case GS_PSM_T4:
            w = 7u; h = 7u; return;
        default:
            w = 6u; h = 5u; return;
        }
    }

    float fabsQ(float q)
    {
        return (std::fabs(q) > 1.0e-8f) ? q : 1.0f;
    }

    uint32_t packRgba(const GSVertex &v)
    {
        return static_cast<uint32_t>(v.r) | (static_cast<uint32_t>(v.g) << 8u) | (static_cast<uint32_t>(v.b) << 16u) |
               (static_cast<uint32_t>(v.a) << 24u);
    }

    const char *fallbackName(size_t i)
    {
        static const char *names[] = {"none", "type", "frame-format", "depth-format", "texture-format", "target-overlap", "feedback"};
        return i < sizeof(names) / sizeof(names[0]) ? names[i] : "?";
    }
}

GSVulkanBackend::Slot &GSVulkanBackend::acquireSlot()
{
    Slot &slot = m_slots[m_nextSlot];
    m_nextSlot = (m_nextSlot + 1u) % kSlots;
    if (slot.pending)
    {
        ++m_slotWaits;
        waitSlot(slot);
    }
    return slot;
}

GSVulkanBackend::Slot &GSVulkanBackend::openSlot()
{
    if (m_open)
        return *m_open;
    Slot &slot = acquireSlot();
    slot.primsUsed = slot.statesUsed = slot.tilesUsed = slot.tilePrimsUsed = slot.clutsUsed = slot.stagingPagesUsed = slot.versionsUsed = 0;
    slot.clutLoadsUsed = slot.clutSnapshotsUsed = slot.mergesUsed = 0;
    slot.segments = 0;
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(slot.cmd, &begin);
    vkCmdBindPipeline(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_pipeline);
    vkCmdBindDescriptorSets(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_pipelineLayout, 0, 1, &slot.set, 0, nullptr);
    if (m_gpuTiming)
    {
        vkCmdResetQueryPool(slot.cmd, m_queryPool, static_cast<uint32_t>(&slot - m_slots) * kSlotQueries, kSlotQueries);
        // The last two queries of the range: when the slot started and finished on the GPU.
        vkCmdWriteTimestamp(slot.cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, m_queryPool,
                            static_cast<uint32_t>(&slot - m_slots) * kSlotQueries + kSlotQueries - 2u);
        slot.queries = 0;
        slot.segmentSizes.clear();
    }
    m_open = &slot;
    return slot;
}

void GSVulkanBackend::submitOpen()
{
    if (!m_open)
        return;
    recordStagedVersions(*m_open);
    if (m_gpuTiming)
        vkCmdWriteTimestamp(m_open->cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, m_queryPool,
                            static_cast<uint32_t>(m_open - m_slots) * kSlotQueries + kSlotQueries - 1u);
    vkEndCommandBuffer(m_open->cmd);
    submitSlot(*m_open);
    m_open = nullptr;
    ++m_submits;
}

void GSVulkanBackend::submitSlot(Slot &slot)
{
    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &slot.cmd;
    if (VkResult r = vkQueueSubmit(m_vk.queue, 1, &submit, slot.fence); r != VK_SUCCESS)
    {
        std::cerr << "[gs-vk] vkQueueSubmit: " << ps2vk::resultName(r) << std::endl;
        return;
    }
    slot.pending = true;
}

void GSVulkanBackend::waitSlot(Slot &slot)
{
    if (!slot.pending)
        return;
    vkWaitForFences(m_vk.device, 1, &slot.fence, VK_TRUE, UINT64_MAX);
    vkResetFences(m_vk.device, 1, &slot.fence);
    slot.pending = false;
    if (m_gpuTiming)
        collectTimestamps(slot);
}

bool GSVulkanBackend::gpuIdle()
{
    // Everything submitted has finished: the open slot's segments would otherwise wait for more.
    // PS2X_GS_EAGER=0: submit every 16 segments only.
    static const bool eager = [] { const char *e = std::getenv("PS2X_GS_EAGER"); return !e || *e != '0'; }();
    if (!eager)
        return false;
    for (const Slot &slot : m_slots)
        if (slot.pending && &slot != m_open && vkGetFenceStatus(m_vk.device, slot.fence) != VK_SUCCESS)
            return false;
    return true;
}

void GSVulkanBackend::writeTimestamp(Slot &slot)
{
    if (!m_gpuTiming)
        return;
    if (slot.queries + 1u > kSlotQueries - 2u)
    {
        slot.queries = kSlotQueries + 1u; // overflowed: this slot's segments go untimed
        return;
    }
    vkCmdWriteTimestamp(slot.cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, m_queryPool,
                        static_cast<uint32_t>(&slot - m_slots) * kSlotQueries + slot.queries);
    ++slot.queries;
}

void GSVulkanBackend::collectTimestamps(Slot &slot)
{
    {
        uint64_t se[2];
        if (vkGetQueryPoolResults(m_vk.device, m_queryPool, static_cast<uint32_t>(&slot - m_slots) * kSlotQueries + kSlotQueries - 2u, 2u,
                                  sizeof(se), se, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS)
        {
            auto ns = [&](uint64_t a, uint64_t b) { return static_cast<double>((b - a) & m_timestampMask) * m_timestampNs; };
            m_gpuTime.slotBusyNs += ns(se[0], se[1]);
            if (m_lastSlotFinish != 0u && ((se[0] - m_lastSlotFinish) & m_timestampMask) < (m_timestampMask >> 1))
                m_gpuTime.slotIdleNs += ns(m_lastSlotFinish, se[0]);
            m_lastSlotFinish = se[1];
        }
    }
    if (slot.queries == 0u)
        return;
    if (slot.queries > kSlotQueries)
    {
        ++m_gpuTime.untimed;
        slot.queries = 0;
        return;
    }
    uint64_t t[kSlotQueries];
    const uint32_t n = slot.queries - slot.queries % 3u;
    slot.queries = 0;
    if (n == 0u ||
        vkGetQueryPoolResults(m_vk.device, m_queryPool, static_cast<uint32_t>(&slot - m_slots) * kSlotQueries, n, sizeof(uint64_t) * n, t,
                              sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) != VK_SUCCESS)
        return;
    auto ns = [&](uint64_t a, uint64_t b) { return static_cast<double>((b - a) & m_timestampMask) * m_timestampNs; };
    for (uint32_t i = 0; i < n; i += 3u)
    {
        m_gpuTime.prepNs += ns(t[i], t[i + 1]);
        const double dispatch = ns(t[i + 1], t[i + 2]);
        m_gpuTime.dispatchNs += dispatch;
        ++m_gpuTime.segments;
        if (i / 3u < slot.segmentSizes.size())
        {
            const auto [tiles, pairs, maxTile] = slot.segmentSizes[i / 3u];
            const int b = tiles <= 1u ? 0 : tiles <= 4u ? 1 : tiles <= 16u ? 2 : tiles <= 64u ? 3 : tiles <= 256u ? 4 : 5;
            m_gpuTime.bucketNs[b] += dispatch;
            ++m_gpuTime.bucketSegments[b];
            m_gpuTime.bucketPairs[b] += pairs;
            m_gpuTime.bucketMaxTile[b] += maxTile;
        }
    }
    m_gpuTime.busyNs += ns(t[0], t[n - 1]);
    if (m_lastSlotEnd != 0u && ((t[0] - m_lastSlotEnd) & m_timestampMask) < (m_timestampMask >> 1))
        m_gpuTime.idleNs += ns(m_lastSlotEnd, t[0]);
    m_lastSlotEnd = t[n - 1];
    ++m_gpuTime.submits;
}

void GSVulkanBackend::waitAll()
{
    // Every submission begins with a full barrier, so the newest one finishing means all have.
    for (uint32_t i = 0; i < kSlots; ++i)
        waitSlot(m_slots[(m_nextSlot + i) % kSlots]);
}

namespace
{
    void fullBarrier(VkCommandBuffer cmd)
    {
        VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        barrier.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &barrier, 0,
                             nullptr, 0, nullptr);
    }

    void hostBarrier(VkCommandBuffer cmd)
    {
        VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        barrier.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &barrier, 0, nullptr, 0,
                             nullptr);
    }
}

GSVulkanBackend::GSVulkanBackend()
{
    const char *v = std::getenv("PS2X_GS_VERIFY");
    m_verify = v && *v && *v != '0';
    const char *f = std::getenv("PS2X_GS_FEEDBACK_CPU");
    m_gpuFeedback = !(f && *f && *f != '0');
    const char *versions = std::getenv("PS2X_GS_VERSIONS");
    m_gpuVersioning = !(versions && versions[0] == '0');
    const char *clut = std::getenv("PS2X_GS_CLUT_CPU");
    m_gpuClut = !(clut && *clut && *clut != '0');
    if (const char *merge = std::getenv("PS2X_GS_MERGE"); merge && *merge)
        m_gpuMergeForced = merge[0] == '0' ? 0 : 1;
    const char *skip = std::getenv("PS2X_GS_UPLOAD_SKIP");
    m_uploadSkip = !(skip && skip[0] == '0');
    m_blockToken.assign(kMemorySize / 256u, 0u);
    m_binCounts.resize(kMaxTiles);
    // PS2X_GS_TEXFAST=<pages>: textures spanning at most this many pages take every page any
    // primitive can reach instead of per-primitive texel bounds (0 = always per primitive).
    if (const char *t = std::getenv("PS2X_GS_TEXFAST"))
        m_texFastPages = static_cast<uint32_t>(std::atoi(t));
    if (const char *scale = std::getenv("PS2X_GS_SCALE"); scale && *scale)
    {
        SetScale(static_cast<uint32_t>(std::atoi(scale)));
        m_scaleFromEnv = true;
    }
}

void GSVulkanBackend::SetScale(uint32_t scale)
{
    if (m_created || m_scaleFromEnv)
        return;
    m_scale = std::clamp<uint32_t>(scale, 1u, 4u);
    m_layers = m_scale * m_scale;
}

GSVulkanBackend::~GSVulkanBackend()
{
    if (m_vk.device)
    {
        vkDeviceWaitIdle(m_vk.device);
        if (m_fence) vkDestroyFence(m_vk.device, m_fence, nullptr);
        if (m_queryPool) vkDestroyQueryPool(m_vk.device, m_queryPool, nullptr);
        if (m_commandPool) vkDestroyCommandPool(m_vk.device, m_commandPool, nullptr);
        if (m_descriptorPool) vkDestroyDescriptorPool(m_vk.device, m_descriptorPool, nullptr);
        if (m_pipeline) vkDestroyPipeline(m_vk.device, m_pipeline, nullptr);
        if (m_clutPipeline) vkDestroyPipeline(m_vk.device, m_clutPipeline, nullptr);
        if (m_pipelineLayout) vkDestroyPipelineLayout(m_vk.device, m_pipelineLayout, nullptr);
        if (m_setLayout) vkDestroyDescriptorSetLayout(m_vk.device, m_setLayout, nullptr);
        for (Buffer *b : {&m_vram, &m_snapshot, &m_shadow, &m_layerShadow, &m_tables, &m_debug, &m_clutCurrent})
            destroyBuffer(*b);
        for (Slot &slot : m_slots)
        {
            for (Buffer *b : {&slot.prims, &slot.states, &slot.tiles, &slot.tilePrims, &slot.cluts, &slot.staging, &slot.versions,
                              &slot.clutLoads, &slot.clutSnapshots, &slot.clutLoadData, &slot.merges})
                destroyBuffer(*b);
            if (slot.fence)
                vkDestroyFence(m_vk.device, slot.fence, nullptr);
        }
    }
    m_vk.destroy();
}

// --- Vulkan setup -------------------------------------------------------------------------------

bool GSVulkanBackend::createBuffer(Buffer &buffer, VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, std::string &error,
                                   bool preferDeviceLocal)
{
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = size;
    info.usage = usage;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (VkResult r = vkCreateBuffer(m_vk.device, &info, nullptr, &buffer.buffer); r != VK_SUCCESS)
    {
        error = std::string("vkCreateBuffer: ") + ps2vk::resultName(r);
        return false;
    }
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(m_vk.device, buffer.buffer, &req);
    uint32_t type = UINT32_MAX;
    if (hostVisible)
    {
        // CPU-written records: device-local and mappable (resizable BAR / UMA) first.
        if (preferDeviceLocal)
            type = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT | VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                                               VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (type == UINT32_MAX)
            type = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    }
    else
        type = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (type == UINT32_MAX)
    {
        error = "no suitable Vulkan memory type";
        return false;
    }
    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = type;
    VkResult allocated = vkAllocateMemory(m_vk.device, &alloc, nullptr, &buffer.memory);
    if (allocated != VK_SUCCESS && hostVisible && preferDeviceLocal)
    {
        // The mappable device-local heap (BAR) can be small: fall back to host memory.
        const uint32_t host = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (host != UINT32_MAX && host != type)
        {
            alloc.memoryTypeIndex = host;
            allocated = vkAllocateMemory(m_vk.device, &alloc, nullptr, &buffer.memory);
        }
    }
    if (allocated != VK_SUCCESS)
    {
        error = std::string("vkAllocateMemory: ") + ps2vk::resultName(allocated);
        return false;
    }
    vkBindBufferMemory(m_vk.device, buffer.buffer, buffer.memory, 0);
    if (hostVisible)
        vkMapMemory(m_vk.device, buffer.memory, 0, VK_WHOLE_SIZE, 0, &buffer.mapped);
    buffer.size = size;
    return true;
}

void GSVulkanBackend::destroyBuffer(Buffer &buffer)
{
    if (buffer.mapped)
        vkUnmapMemory(m_vk.device, buffer.memory);
    if (buffer.buffer)
        vkDestroyBuffer(m_vk.device, buffer.buffer, nullptr);
    if (buffer.memory)
        vkFreeMemory(m_vk.device, buffer.memory, nullptr);
    buffer = {};
}

bool GSVulkanBackend::createPipeline(std::string &error)
{
    VkDescriptorSetLayoutBinding bindings[kBindings]{};
    for (uint32_t i = 0; i < kBindings; ++i)
    {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo setInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    setInfo.bindingCount = kBindings;
    setInfo.pBindings = bindings;
    vkCreateDescriptorSetLayout(m_vk.device, &setInfo, nullptr, &m_setLayout);

    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 24};
    VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &m_setLayout;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &push;
    vkCreatePipelineLayout(m_vk.device, &layoutInfo, nullptr, &m_pipelineLayout);

    auto makePipeline = [&](const uint32_t *code, size_t size, VkPipeline &pipeline)
    {
        VkShaderModuleCreateInfo moduleInfo{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        moduleInfo.codeSize = size;
        moduleInfo.pCode = code;
        VkShaderModule module = VK_NULL_HANDLE;
        if (VkResult r = vkCreateShaderModule(m_vk.device, &moduleInfo, nullptr, &module); r != VK_SUCCESS)
        {
            error = std::string("vkCreateShaderModule: ") + ps2vk::resultName(r);
            return false;
        }
        // gs_raster.comp's kScaled: the layer (upscaling) code is compiled in only when it is used.
        const uint32_t scaled = m_scale > 1u ? 1u : 0u;
        const VkSpecializationMapEntry entry{0, 0, sizeof(uint32_t)};
        const VkSpecializationInfo specialization{1, &entry, sizeof(scaled), &scaled};
        VkComputePipelineCreateInfo pipeInfo{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        pipeInfo.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        pipeInfo.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        pipeInfo.stage.module = module;
        pipeInfo.stage.pName = "main";
        pipeInfo.stage.pSpecializationInfo = &specialization;
        pipeInfo.layout = m_pipelineLayout;
        const VkResult r = vkCreateComputePipelines(m_vk.device, VK_NULL_HANDLE, 1, &pipeInfo, nullptr, &pipeline);
        vkDestroyShaderModule(m_vk.device, module, nullptr);
        if (r != VK_SUCCESS)
        {
            error = std::string("vkCreateComputePipelines: ") + ps2vk::resultName(r);
            return false;
        }
        return true;
    };
    if (!makePipeline(kRasterSpirv, sizeof(kRasterSpirv), m_pipeline) || !makePipeline(kClutSpirv, sizeof(kClutSpirv), m_clutPipeline))
        return false;

    VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kBindings * kSlots};
    VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = kSlots;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    vkCreateDescriptorPool(m_vk.device, &poolInfo, nullptr, &m_descriptorPool);
    for (Slot &slot : m_slots)
    {
        VkDescriptorSetAllocateInfo setAlloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        setAlloc.descriptorPool = m_descriptorPool;
        setAlloc.descriptorSetCount = 1;
        setAlloc.pSetLayouts = &m_setLayout;
        vkAllocateDescriptorSets(m_vk.device, &setAlloc, &slot.set);

        const Buffer *buffers[kBindings] = {&m_vram, &m_tables, &slot.prims, &slot.states, &slot.tiles, &slot.tilePrims, &slot.cluts,
                                            &m_debug, &m_snapshot, &slot.versions, &slot.clutSnapshots, &m_clutCurrent, &slot.clutLoads,
                                            &slot.clutLoadData, &slot.merges};
        VkDescriptorBufferInfo infos[kBindings];
        VkWriteDescriptorSet writes[kBindings];
        for (uint32_t i = 0; i < kBindings; ++i)
        {
            infos[i] = {buffers[i]->buffer, 0, VK_WHOLE_SIZE};
            writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
            writes[i].dstSet = slot.set;
            writes[i].dstBinding = i;
            writes[i].descriptorCount = 1;
            writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            writes[i].pBufferInfo = &infos[i];
        }
        vkUpdateDescriptorSets(m_vk.device, kBindings, writes, 0, nullptr);
    }
    return true;
}

void GSVulkanBackend::uploadTables()
{
    // PageTable[0] of each layout, in the order and at the offsets gs_raster.comp expects.
    std::vector<uint16_t> entries;
    entries.reserve(kTableEntries);
    auto append = [&](const auto &table)
    {
        for (const auto &row : table[0])
            for (uint16_t v : row)
                entries.push_back(v);
    };
    append(GSMem::PageTableC32);
    append(GSMem::PageTableZ32);
    append(GSMem::PageTableC16);
    append(GSMem::PageTableC16S);
    append(GSMem::PageTableZ16);
    append(GSMem::PageTableZ16S);
    append(GSMem::PageTableP8);
    append(GSMem::PageTableP4);
    entries.resize(kTableEntries, 0u);
    std::memcpy(m_tables.mapped, entries.data(), entries.size() * sizeof(uint16_t));
}

bool GSVulkanBackend::createHostCachedBuffer(Buffer &buffer, VkDeviceSize size, std::string &error)
{
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = size;
    info.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    vkCreateBuffer(m_vk.device, &info, nullptr, &buffer.buffer);
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(m_vk.device, buffer.buffer, &req);
    uint32_t type = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                                                                VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    if (type == UINT32_MAX)
        type = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (type == UINT32_MAX)
    {
        error = "no host-visible memory for the GS shadow";
        return false;
    }
    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = type;
    if (vkAllocateMemory(m_vk.device, &alloc, nullptr, &buffer.memory) != VK_SUCCESS)
    {
        error = "vkAllocateMemory (GS shadow) failed";
        return false;
    }
    vkBindBufferMemory(m_vk.device, buffer.buffer, buffer.memory, 0);
    vkMapMemory(m_vk.device, buffer.memory, 0, VK_WHOLE_SIZE, 0, &buffer.mapped);
    buffer.size = size;
    return true;
}

bool GSVulkanBackend::Create(std::string &error)
{
    if (!m_vk.createInstance("ps2x-gs", {}, error) || !m_vk.createComputeDevice(error))
        return false;
    if (!m_vk.shaderFloat64)
    {
        // Depth is interpolated in double, as GSCpuBackend does. TODO: an exact fixed-point path.
        error = "the GPU has no shaderFloat64";
        return false;
    }
    const VkBufferUsageFlags storage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    const VkBufferUsageFlags copy = VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    // Local memory, then the version area (kVersionSlots pages), once per layer.
    m_layerBytes = kMemorySize + static_cast<VkDeviceSize>(kVersionSlots) * kPageSize;
    {
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(m_vk.physicalDevice, &props);
        while (m_scale > 1u && m_layerBytes * m_scale * m_scale > props.limits.maxStorageBufferRange)
            --m_scale;
        m_layers = m_scale * m_scale;
    }
    if (!createBuffer(m_vram, m_layerBytes * m_layers, storage | copy, false, error) ||
        !createBuffer(m_snapshot, static_cast<VkDeviceSize>(kMemorySize) * m_layers, storage | copy, false, error) ||
        !createBuffer(m_tables, kTableEntries * 2u, storage, true, error) ||
        !createBuffer(m_debug, 16u + 4096u * 16u, storage, true, error) ||
        // Written by the GPU; mapped so a CPU-drawn primitive can fetch it (syncCpuClut).
        !createBuffer(m_clutCurrent, 256u * 4u, storage, true, error, false))
        return false;
    std::memset(m_clutCurrent.mapped, 0, 256u * 4u);
    for (Slot &slot : m_slots)
        if (!createBuffer(slot.prims, kSlotPrims * sizeof(GpuPrim), storage, true, error) ||
            !createBuffer(slot.states, kSlotStates * sizeof(GpuState), storage, true, error) ||
            !createBuffer(slot.tiles, kSlotTiles * 16u, storage, true, error) ||
            !createBuffer(slot.tilePrims, kSlotTilePrims * 4u, storage, true, error) ||
            !createBuffer(slot.cluts, kSlotCluts * 256u * 4u, storage, true, error) ||
            !createBuffer(slot.versions, kSlotVersionWords * 4u, storage, true, error) ||
            !createBuffer(slot.clutLoads, kSlotClutLoads * 32u, storage, true, error) ||
            !createBuffer(slot.clutSnapshots, kSlotClutSnapshots * 256u * 4u, storage, false, error) ||
            !createBuffer(slot.clutLoadData, kSlotClutLoads * 256u * 4u, storage, false, error) ||
            !createBuffer(slot.merges, kSlotMerges * kMergeWords * 4u, storage, true, error) ||
            // Uploads: each segment's dirty pages as they were when it was recorded.
            !createBuffer(slot.staging, kSlotStagingPages * kPageSize, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, error, false))
            return false;

    // The shadow is read by the CPU a lot (presentation, CLUTs, readbacks): host-cached memory.
    if (!createHostCachedBuffer(m_shadow, kMemorySize, error) ||
        (m_layers > 1u && !createHostCachedBuffer(m_layerShadow, static_cast<VkDeviceSize>(kMemorySize) * (m_layers - 1u), error)))
        return false;
    m_shadowBytes = static_cast<uint8_t *>(m_shadow.mapped);
    std::memset(m_shadowBytes, 0, kMemorySize);

    if (!createPipeline(error))
        return false;
    uploadTables();

    VkCommandPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = m_vk.queueFamily;
    vkCreateCommandPool(m_vk.device, &poolInfo, nullptr, &m_commandPool);
    VkCommandBufferAllocateInfo cmdAlloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cmdAlloc.commandPool = m_commandPool;
    cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cmdAlloc.commandBufferCount = 1;
    vkAllocateCommandBuffers(m_vk.device, &cmdAlloc, &m_cmd);
    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    vkCreateFence(m_vk.device, &fenceInfo, nullptr, &m_fence);
    for (Slot &slot : m_slots)
    {
        vkAllocateCommandBuffers(m_vk.device, &cmdAlloc, &slot.cmd);
        vkCreateFence(m_vk.device, &fenceInfo, nullptr, &slot.fence);
    }

    if (const char *d = std::getenv("PS2X_GS_DEBUG_PIXEL"); d && std::strchr(d, ','))
    {
        m_debugX = std::atoi(d);
        m_debugY = std::atoi(std::strchr(d, ',') + 1);
    }
    std::memset(m_debug.mapped, 0, 16);
    m_cpu.SetAsync(false);
    m_cpu.Initialize(m_shadowBytes, kMemorySize);
    m_gpuMerge = m_gpuMergeForced >= 0 ? m_gpuMergeForced != 0 : m_layers > 1u;
    if (m_gpuMerge)
    {
        m_mask = std::make_unique<GSCpuBackend>();
        m_mask->SetAsync(false);
        m_maskMemory.assign(kMemorySize, 0u);
        m_mask->Initialize(m_maskMemory.data(), kMemorySize);
    }
    m_cpuDirty = allPages();
    if (m_verify)
    {
        m_ref = std::make_unique<GSCpuBackend>();
        m_ref->SetAsync(false);
        m_refMemory.assign(kMemorySize, 0u);
        m_ref->Initialize(m_refMemory.data(), kMemorySize);
        std::cerr << "[gs-vk] PS2X_GS_VERIFY: comparing every GPU batch with the CPU renderer" << std::endl;
    }
    if (const char *t = std::getenv("PS2X_GS_GPUTIME"); t && *t && *t != '0')
    {
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(m_vk.physicalDevice, &props);
        uint32_t families = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(m_vk.physicalDevice, &families, nullptr);
        std::vector<VkQueueFamilyProperties> familyProps(families);
        vkGetPhysicalDeviceQueueFamilyProperties(m_vk.physicalDevice, &families, familyProps.data());
        const uint32_t validBits = m_vk.queueFamily < families ? familyProps[m_vk.queueFamily].timestampValidBits : 0u;
        VkQueryPoolCreateInfo queryInfo{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        queryInfo.queryType = VK_QUERY_TYPE_TIMESTAMP;
        queryInfo.queryCount = kSlots * kSlotQueries;
        if (validBits != 0u && vkCreateQueryPool(m_vk.device, &queryInfo, nullptr, &m_queryPool) == VK_SUCCESS)
        {
            m_gpuTiming = true;
            m_timestampNs = props.limits.timestampPeriod;
            m_timestampMask = validBits >= 64u ? ~0ull : ((1ull << validBits) - 1ull);
            m_gpuTimeSince = std::chrono::steady_clock::now();
            std::cerr << "[gs-vk] PS2X_GS_GPUTIME: timestamps every segment (period " << m_timestampNs << " ns)" << std::endl;
        }
        else
            std::cerr << "[gs-vk] PS2X_GS_GPUTIME: this queue has no timestamps" << std::endl;
    }
    if (const char *t = std::getenv("PS2X_GS_SELFTEST"); t && *t && *t != '0')
    {
        runSelfTest();
        checkBlockLayout();
    }
    m_created = true;
    std::cerr << "[gs-vk] GPU rasterizer ready";
    if (m_scale > 1u)
        std::cerr << " (internal resolution x" << m_scale << ")";
    std::cerr << std::endl;
    return true;
}

void GSVulkanBackend::runSelfTest()
{
    constexpr uint32_t n = 1u << 20;
    std::string error;
    Buffer in, out;
    if (!createBuffer(in, n * 16u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, error) ||
        !createBuffer(out, n * 16u, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, error))
    {
        std::cerr << "[gs-vk selftest] " << error << std::endl;
        return;
    }
    std::mt19937 rng(1234);
    std::uniform_real_distribution<float> coord(-64.0f, 1100.0f), denom(1.0e-3f, 2000.0f), frac(0.0f, 1.0f), channel(0.0f, 255.0f);
    auto *v = static_cast<float *>(in.mapped);
    for (uint32_t i = 0; i < n; ++i)
    {
        v[i * 4 + 0] = (i & 1u) ? coord(rng) : frac(rng);
        v[i * 4 + 1] = (i & 2u) ? denom(rng) : frac(rng) + 0.25f;
        v[i * 4 + 2] = channel(rng);
        v[i * 4 + 3] = channel(rng) + ((i & 4u) ? 0.5f : 0.0f);
    }

    VkDescriptorSetLayoutBinding bindings[2]{};
    for (uint32_t i = 0; i < 2u; ++i)
        bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo setInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    setInfo.bindingCount = 2;
    setInfo.pBindings = bindings;
    VkDescriptorSetLayout setLayout;
    vkCreateDescriptorSetLayout(m_vk.device, &setInfo, nullptr, &setLayout);
    VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &setLayout;
    VkPipelineLayout layout;
    vkCreatePipelineLayout(m_vk.device, &layoutInfo, nullptr, &layout);
    VkShaderModuleCreateInfo moduleInfo{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    moduleInfo.codeSize = sizeof(kSelfTestSpirv);
    moduleInfo.pCode = kSelfTestSpirv;
    VkShaderModule module;
    vkCreateShaderModule(m_vk.device, &moduleInfo, nullptr, &module);
    VkComputePipelineCreateInfo pipeInfo{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeInfo.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_COMPUTE_BIT, module, "main", nullptr};
    pipeInfo.layout = layout;
    VkPipeline pipeline;
    vkCreateComputePipelines(m_vk.device, VK_NULL_HANDLE, 1, &pipeInfo, nullptr, &pipeline);
    VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2};
    VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = 1;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    VkDescriptorPool pool;
    vkCreateDescriptorPool(m_vk.device, &poolInfo, nullptr, &pool);
    VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    alloc.descriptorPool = pool;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &setLayout;
    VkDescriptorSet set;
    vkAllocateDescriptorSets(m_vk.device, &alloc, &set);
    VkDescriptorBufferInfo infos[2] = {{in.buffer, 0, VK_WHOLE_SIZE}, {out.buffer, 0, VK_WHOLE_SIZE}};
    VkWriteDescriptorSet writes[2]{};
    for (uint32_t i = 0; i < 2u; ++i)
    {
        writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        writes[i].dstSet = set;
        writes[i].dstBinding = i;
        writes[i].descriptorCount = 1;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &infos[i];
    }
    vkUpdateDescriptorSets(m_vk.device, 2, writes, 0, nullptr);

    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    vkBeginCommandBuffer(m_cmd, &begin);
    vkCmdBindPipeline(m_cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
    vkCmdBindDescriptorSets(m_cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 1, &set, 0, nullptr);
    vkCmdDispatch(m_cmd, n / 256u, 1, 1);
    hostBarrier(m_cmd);
    vkEndCommandBuffer(m_cmd);
    submitAndWait(m_cmd);

    const auto *o = static_cast<const uint32_t *>(out.mapped);
    uint32_t bad[4] = {};
    for (uint32_t i = 0; i < n; ++i)
    {
        const float a = v[i * 4], b = v[i * 4 + 1], c = v[i * 4 + 2], w = v[i * 4 + 3];
        const float div = a / b;
        const float madd = a * b + c;
        const float lerp = c + (w - c) * a;
        const int rounded = static_cast<int>(std::lround(w * 3.0f));
        uint32_t bits[3];
        std::memcpy(&bits[0], &div, 4);
        std::memcpy(&bits[1], &madd, 4);
        std::memcpy(&bits[2], &lerp, 4);
        for (int k = 0; k < 3; ++k)
            if (o[i * 4 + k] != bits[k])
            {
                if (bad[k]++ < 3)
                    std::cerr << "[gs-vk selftest] op" << k << " a=" << a << " b=" << b << " c=" << c << std::hex << " gpu=0x"
                              << o[i * 4 + k] << " cpu=0x" << bits[k] << std::dec << std::endl;
            }
        if (static_cast<int>(o[i * 4 + 3]) != rounded)
            ++bad[3];
    }
    std::cerr << "[gs-vk selftest] " << n << " cases: divide " << bad[0] << " wrong, multiply-add " << bad[1] << ", lerp " << bad[2]
              << ", lround " << bad[3] << std::endl;

    vkDestroyPipeline(m_vk.device, pipeline, nullptr);
    vkDestroyShaderModule(m_vk.device, module, nullptr);
    vkDestroyDescriptorPool(m_vk.device, pool, nullptr);
    vkDestroyPipelineLayout(m_vk.device, layout, nullptr);
    vkDestroyDescriptorSetLayout(m_vk.device, setLayout, nullptr);
    destroyBuffer(in);
    destroyBuffer(out);
}

// --- page sets ----------------------------------------------------------------------------------

GSVulkanBackend::PageSet GSVulkanBackend::allPages()
{
    PageSet s;
    s.set();
    return s;
}

GSVulkanBackend::PageSet GSVulkanBackend::pagesForRect(uint32_t psm, uint32_t block, uint32_t bw, int x0, int y0, int x1, int y1)
{
    PageSet s;
    if (x1 < x0 || y1 < y0)
        return s;
    if (x0 < 0 || y0 < 0 || x1 > 2047 || y1 > 2047)
        return allPages();
    uint32_t pw, ph;
    pageShift(psm, pw, ph);
    static_assert((kPageCount & (kPageCount - 1u)) == 0u, "page numbers wrap by mask");
    const uint32_t basePage = block >> 5u;
    const uint32_t stride = (bw * 64u) >> pw;
    const uint32_t spill = (block & 31u) != 0u ? 1u : 0u;
    const uint32_t col0 = static_cast<uint32_t>(x0) >> pw, col1 = static_cast<uint32_t>(x1) >> pw;
    for (uint32_t row = static_cast<uint32_t>(y0) >> ph; row <= static_cast<uint32_t>(y1) >> ph; ++row)
    {
        // A row's pages are consecutive; a base off a page boundary spills into the next one.
        const uint32_t first = basePage + row * stride + col0;
        const uint32_t last = basePage + row * stride + col1 + spill;
        for (uint32_t page = first; page <= last; ++page)
            s[page & (kPageCount - 1u)] = true;
    }
    return s;
}

namespace
{
    // Block numbers within a page (GS manual): the 8x4-block layout of the 32-bit and 8-bit formats
    // and the 4x8-block layout of the 16-bit and 4-bit ones. Depth formats are these XOR 24.
    constexpr uint8_t kBlocks32[32] = {0, 1, 4, 5, 16, 17, 20, 21, 2, 3, 6, 7, 18, 19, 22, 23,
                                       8, 9, 12, 13, 24, 25, 28, 29, 10, 11, 14, 15, 26, 27, 30, 31};
    constexpr uint8_t kBlocks16[32] = {0, 2, 8, 10, 1, 3, 9, 11, 4, 6, 12, 14, 5, 7, 13, 15,
                                       16, 18, 24, 26, 17, 19, 25, 27, 20, 22, 28, 30, 21, 23, 29, 31};
    constexpr uint8_t kBlocks16S[32] = {0, 2, 16, 18, 1, 3, 17, 19, 8, 10, 24, 26, 9, 11, 25, 27,
                                        4, 6, 20, 22, 5, 7, 21, 23, 12, 14, 28, 30, 13, 15, 29, 31};
}

bool GSVulkanBackend::addBlocksForRect(BlockSet &blocks, uint32_t psm, uint32_t block, uint32_t bw, const Rect &r)
{
    return forEachBlockInRect(psm, block, bw, r, [&](uint32_t b) { blocks.set(b); });
}

template <typename Fn>
bool GSVulkanBackend::forEachBlockInRect(uint32_t psm, uint32_t block, uint32_t bw, const Rect &r, Fn &&fn, bool gsMemLayout)
{
    if (r.x1 < r.x0 || r.y1 < r.y0)
        return true;
    if (r.x0 < 0 || r.y0 < 0 || (!gsMemLayout && (r.x1 > 2047 || r.y1 > 2047)))
        return false;
    const uint8_t *table;
    uint32_t cols, xorBlock = 0u;
    switch (psm)
    {
    case GS_PSM_CT32: case GS_PSM_CT24: case GS_PSM_T8: case GS_PSM_T8H: case GS_PSM_T4HL: case GS_PSM_T4HH:
        table = kBlocks32; cols = 8u; break;
    case GS_PSM_Z32: case GS_PSM_Z24:
        table = kBlocks32; cols = 8u; xorBlock = 24u; break;
    case GS_PSM_CT16: case GS_PSM_T4:
        table = kBlocks16; cols = 4u; break;
    case GS_PSM_Z16:
        table = kBlocks16; cols = 4u; xorBlock = 24u; break;
    case GS_PSM_CT16S:
        table = kBlocks16S; cols = 4u; break;
    case GS_PSM_Z16S:
        table = kBlocks16S; cols = 4u; xorBlock = 24u; break;
    default:
        return false;
    }
    const uint32_t rows = 32u / cols;
    uint32_t pw, ph;
    pageExtent(psm, pw, ph);
    if (!gsMemLayout && (bw * 64u) % pw != 0u)
        return false; // a buffer width that is not whole pages: not modelled
    const uint32_t stride = (bw * 64u) / pw;
    const uint32_t blockW = pw / cols, blockH = ph / rows;
    for (uint32_t by = static_cast<uint32_t>(r.y0) / blockH; by <= static_cast<uint32_t>(r.y1) / blockH; ++by)
        for (uint32_t bx = static_cast<uint32_t>(r.x0) / blockW; bx <= static_cast<uint32_t>(r.x1) / blockW; ++bx)
        {
            const uint32_t page = (by / rows) * stride + bx / cols;
            const uint32_t inPage = table[(by % rows) * cols + bx % cols] ^ xorBlock;
            fn((block + page * 32u + inPage) % kBlockCount);
        }
    return true;
}

bool GSVulkanBackend::blocksOverlap(uint32_t psmA, uint32_t blockA, uint32_t bwA, const Rect *a, int na, uint32_t psmB,
                                    uint32_t blockB, uint32_t bwB, const Rect &b)
{
    BlockSet &blocks = m_scratchBlocks;
    blocks.reset();
    for (int i = 0; i < na; ++i)
        if (!addBlocksForRect(blocks, psmA, blockA, bwA, a[i]))
            return true;
    if (b.x1 < b.x0 || b.y1 < b.y0)
        return false;
    if (b.x0 < 0 || b.y0 < 0 || b.x1 > 2047 || b.y1 > 2047)
        return true;
    BlockSet other;
    if (!addBlocksForRect(other, psmB, blockB, bwB, b))
        return true;
    return (blocks & other).any();
}

void GSVulkanBackend::checkBlockLayout()
{
    // Every pixel of a few buffers must land in the block addBlocksForRect gives its position.
    uint32_t bad = 0, checked = 0;
    for (uint32_t psm : {GS_PSM_CT32, GS_PSM_CT24, GS_PSM_CT16, GS_PSM_CT16S, GS_PSM_Z32, GS_PSM_Z24, GS_PSM_Z16, GS_PSM_Z16S})
    {
        const auto offset = GSMem::TargetPixelOffset(psm);
        for (uint32_t bw : {1u, 2u, 10u})
            for (uint32_t base : {0u, 5u, 32u * 70u + 17u})
                for (int y = 0; y < 160; y += 3)
                    for (int x = 0; x < static_cast<int>(bw * 64u); x += 3)
                    {
                        BlockSet b;
                        if (!addBlocksForRect(b, psm, base, bw, Rect{x, y, x, y}))
                            continue;
                        ++checked;
                        const uint32_t expect = offset(base, bw, static_cast<uint32_t>(x), static_cast<uint32_t>(y)) / 256u;
                        if (b.count() != 1u || !b.test(expect))
                        {
                            if (bad++ < 4u)
                                std::cerr << "[gs-vk selftest] block layout psm=0x" << std::hex << psm << std::dec << " bw=" << bw
                                          << " base=" << base << " (" << x << "," << y << ") expected block " << expect << std::endl;
                        }
                    }
    }
    std::cerr << "[gs-vk selftest] block layout: " << checked << " pixels, " << bad << " wrong" << std::endl;
}

GSVulkanBackend::PageSet GSVulkanBackend::transferWritePages() const
{
    const auto &t = m_transfer;
    if (t.trxreg.rrw == 0u || t.trxreg.rrh == 0u)
        return {};
    return pagesForRect(t.bitbltbuf.dpsm, t.bitbltbuf.dbp, std::max<uint32_t>(t.bitbltbuf.dbw, 1u), t.trxpos.dsax, t.trxpos.dsay,
                        t.trxpos.dsax + t.trxreg.rrw - 1, t.trxpos.dsay + t.trxreg.rrh - 1);
}

GSVulkanBackend::PageSet GSVulkanBackend::transferReadPages() const
{
    const auto &t = m_transfer;
    if (t.trxreg.rrw == 0u || t.trxreg.rrh == 0u)
        return {};
    return pagesForRect(t.bitbltbuf.spsm, t.bitbltbuf.sbp, std::max<uint32_t>(t.bitbltbuf.sbw, 1u), t.trxpos.ssax, t.trxpos.ssay,
                        t.trxpos.ssax + t.trxreg.rrw - 1, t.trxpos.ssay + t.trxreg.rrh - 1);
}

// --- primitive setup (mirrors GSCpuBackend::DrawTriangle / DrawSprite) -------------------------

const GSVulkanBackend::StateInfo &GSVulkanBackend::stateInfo(const GSDrawState &state)
{
    StateInfo &si = m_stateInfo;
    if (si.valid && state.generation != 0u && state.generation == si.key.generation)
        return si;
    // Registers rewritten with the same values: everything but the generation compares equal.
    constexpr size_t kCompared = offsetof(GSDrawState, generation);
    if (si.valid && std::memcmp(&si.key, &state, kCompared) == 0)
    {
        si.key.generation = state.generation;
        return si;
    }
    si.valid = true;
    si.serial = ++m_stateSerial;
    si.pagesValid = false;
    std::memcpy(&si.key, &state, sizeof(state));
    const auto &ctx = state.context;
    si.ztest = static_cast<uint32_t>((ctx.test >> 17) & 3u);
    si.ofx = ctx.xyoffset.ofx >> 4;
    si.ofy = ctx.xyoffset.ofy >> 4;
    si.depthUsed = si.ztest >= 2u || !ctx.zbuf.zmask;

    GpuState &st = si.st;
    std::memset(&st, 0, sizeof(st));
    st.fbp = GSInternal::framePageBaseToBlock(ctx.frame.fbp);
    st.fbw = std::max<uint32_t>(ctx.frame.fbw, 1u);
    st.fpsm = ctx.frame.psm;
    st.zbp = GSInternal::framePageBaseToBlock(ctx.zbuf.zbp);
    st.zpsm = ctx.zbuf.psm;
    st.flags = (state.prim.tme ? F_TME : 0u) | (state.prim.fst ? F_FST : 0u) | (state.prim.iip ? F_IIP : 0u) |
               (state.prim.fge ? F_FGE : 0u) | (state.prim.abe ? F_ABE : 0u) | (state.pabe ? F_PABE : 0u) |
               (state.linearFilter ? F_LINEAR : 0u) | (ctx.zbuf.zmask ? F_ZMASK : 0u) |
               (((ctx.fba & 1ull) != 0ull && ctx.frame.psm != GS_PSM_CT24) ? F_FBA : 0u);
    st.test = static_cast<uint32_t>(ctx.test);
    st.alpha = static_cast<uint32_t>(ctx.alpha & 0xFFu);
    st.fix = static_cast<uint32_t>((ctx.alpha >> 32) & 0xFFu);
    st.fbmsk = ctx.frame.fbmsk;
    st.scissorX0 = ctx.scissor.x0;
    st.scissorX1 = ctx.scissor.x1;
    st.scissorY0 = ctx.scissor.y0;
    st.scissorY1 = ctx.scissor.y1;
    st.tbp0 = ctx.tex0.tbp0;
    st.tbw = ctx.tex0.tbw;
    st.tpsm = ctx.tex0.psm;
    st.texW = state.textureWidth;
    st.texH = state.textureHeight;
    st.tcc = ctx.tex0.tcc;
    st.tfx = ctx.tex0.tfx;
    st.wrapU = static_cast<uint32_t>(ctx.clamp & 0x3u);
    st.wrapV = static_cast<uint32_t>((ctx.clamp >> 2) & 0x3u);
    st.minU = static_cast<uint32_t>((ctx.clamp >> 4) & 0x3FFu);
    st.maxU = static_cast<uint32_t>((ctx.clamp >> 14) & 0x3FFu);
    st.minV = static_cast<uint32_t>((ctx.clamp >> 24) & 0x3FFu);
    st.maxV = static_cast<uint32_t>((ctx.clamp >> 34) & 0x3FFu);
    st.ta0 = state.texa.ta0;
    st.ta1 = state.texa.ta1;
    st.aem = state.texa.aem ? 1u : 0u;
    st.fogColor = static_cast<uint32_t>(state.fogR) | (static_cast<uint32_t>(state.fogG) << 8u) | (static_cast<uint32_t>(state.fogB) << 16u);
    st.clut = 0xFFFFFFFFu;
    st.clutSnap = 0xFFFFFFFFu;
    st.clutMode = 0u;
    pageShift(st.fpsm, si.fpw, si.fph);
    pageShift(st.zpsm, si.zpw, si.zph);

    si.formatFallback = Fallback::None;
    if (!isTargetFormat(st.fpsm))
        si.formatFallback = Fallback::FrameFormat;
    else if (si.depthUsed && !isTargetFormat(st.zpsm))
        si.formatFallback = Fallback::DepthFormat;
    else if (state.prim.tme && !isTextureFormat(st.tpsm))
        si.formatFallback = Fallback::TextureFormat;

    // The texels any primitive can reach under the wrap modes (what buildPrimitive's per-primitive
    // ranges come to with unbounded coordinates, so a superset of each of them).
    si.texCached = false;
    si.texPages.reset();
    if (state.prim.tme && m_texFastPages > 0u)
    {
        auto range = [](uint32_t size, uint32_t mode, uint32_t rmin, uint32_t rmax, int &first, int &last)
        {
            const int full = std::max(static_cast<int>(size) - 1, 0);
            first = 0;
            last = full;
            if (mode == 2u)
            {
                first = static_cast<int>(rmin);
                last = static_cast<int>(std::max(rmin, rmax));
            }
            else if (mode == 3u)
                last = static_cast<int>(rmin | rmax);
        };
        int u0, u1, v0, v1;
        range(st.texW, st.wrapU, st.minU, st.maxU, u0, u1);
        range(st.texH, st.wrapV, st.minV, st.maxV, v0, v1);
        si.texPages = pagesForRect(st.tpsm, st.tbp0, st.tbw, std::min(u0, 2047), std::min(v0, 2047), std::min(u1, 2047), std::min(v1, 2047));
        si.texCached = si.texPages.count() <= m_texFastPages;
    }
    return si;
}

bool GSVulkanBackend::buildPrimitive(const GSPrimitiveBatch &batch, GpuPrim &p, GpuState &st, PrimitivePages &pages, Fallback &fallback)
{
    const GSDrawState &state = batch.state;
    const auto &ctx = state.context;
    fallback = Fallback::None;
    const StateInfo &si = stateInfo(state);
    if (si.ztest == 0u)
        return false; // ZTST NEVER: nothing is written
    std::memset(&p, 0, sizeof(p));

    const int ofx = si.ofx;
    const int ofy = si.ofy;
    const GSVertex &v0 = batch.vertices[0];
    const GSVertex &v1 = batch.vertices[1];
    const GSVertex &v2 = batch.vertices[2];

    if (state.prim.type == GS_PRIM_SPRITE)
    {
        int x0 = static_cast<int>(v0.x) - ofx;
        int y0 = static_cast<int>(v0.y) - ofy;
        int x1 = static_cast<int>(v1.x) - ofx;
        int y1 = static_cast<int>(v1.y) - ofy;
        if (x0 > x1)
            std::swap(x0, x1);
        if (y0 > y1)
            std::swap(y0, y1);
        const int spanX = std::max(1, x1 - x0);
        const int spanY = std::max(1, y1 - y0);
        const int ux1 = x0 + spanX - 1;
        const int uy1 = y0 + spanY - 1;
        if (ux1 < ctx.scissor.x0 || x0 > ctx.scissor.x1 || uy1 < ctx.scissor.y0 || y0 > ctx.scissor.y1)
            return false;
        p.kind = 1u;
        p.minX = GSInternal::clampInt(x0, ctx.scissor.x0, ctx.scissor.x1);
        p.minY = GSInternal::clampInt(y0, ctx.scissor.y0, ctx.scissor.y1);
        p.maxX = GSInternal::clampInt(ux1, ctx.scissor.x0, ctx.scissor.x1);
        p.maxY = GSInternal::clampInt(uy1, ctx.scissor.y0, ctx.scissor.y1);
        p.ux0 = x0;
        p.uy0 = y0;
        p.spriteZ = static_cast<uint32_t>(v1.z);
        p.spriteW = std::max(static_cast<float>(spanX), 1.0f);
        p.spriteH = std::max(static_cast<float>(spanY), 1.0f);
        if (state.prim.tme)
        {
            if (state.prim.fst)
            {
                p.su0 = static_cast<float>(v0.u >> 4);
                p.sv0 = static_cast<float>(v0.v >> 4);
                p.su1 = static_cast<float>(v1.u >> 4);
                p.sv1 = static_cast<float>(v1.v >> 4);
            }
            else
            {
                const float q0 = fabsQ(v0.q);
                const float q1 = fabsQ(v1.q);
                p.su0 = (v0.s / q0) * static_cast<float>(state.textureWidth);
                p.sv0 = (v0.t / q0) * static_cast<float>(state.textureHeight);
                p.su1 = (v1.s / q1) * static_cast<float>(state.textureWidth);
                p.sv1 = (v1.t / q1) * static_cast<float>(state.textureHeight);
            }
        }
    }
    else if (state.prim.type == GS_PRIM_TRIANGLE || state.prim.type == GS_PRIM_TRISTRIP || state.prim.type == GS_PRIM_TRIFAN)
    {
        const float fx0 = v0.x - static_cast<float>(ofx);
        const float fy0 = v0.y - static_cast<float>(ofy);
        const float fx1 = v1.x - static_cast<float>(ofx);
        const float fy1 = v1.y - static_cast<float>(ofy);
        const float fx2 = v2.x - static_cast<float>(ofx);
        const float fy2 = v2.y - static_cast<float>(ofy);
        // Upscaled, a pixel's samples lie up to a pixel right of / below its centre.
        const int lead = m_layers > 1u ? 1 : 0;
        int minX = static_cast<int>(std::floor(std::min({fx0, fx1, fx2}))) - lead;
        int maxX = static_cast<int>(std::ceil(std::max({fx0, fx1, fx2})));
        int minY = static_cast<int>(std::floor(std::min({fy0, fy1, fy2}))) - lead;
        int maxY = static_cast<int>(std::ceil(std::max({fy0, fy1, fy2})));
        // Wholly outside the scissor: no pixel to draw (clamped, it would become an edge pixel's
        // bounds and cost a pass over that tile).
        if (maxX < ctx.scissor.x0 || minX > ctx.scissor.x1 || maxY < ctx.scissor.y0 || minY > ctx.scissor.y1)
            return false;
        minX = GSInternal::clampInt(minX, ctx.scissor.x0, ctx.scissor.x1);
        maxX = GSInternal::clampInt(maxX, ctx.scissor.x0, ctx.scissor.x1);
        minY = GSInternal::clampInt(minY, ctx.scissor.y0, ctx.scissor.y1);
        maxY = GSInternal::clampInt(maxY, ctx.scissor.y0, ctx.scissor.y1);
        if (minY > maxY || minX > maxX)
            return false;
        const float denom = (fy1 - fy2) * (fx0 - fx2) + (fx2 - fx1) * (fy0 - fy2);
        if (std::fabs(denom) < 0.001f)
            return false;
        p.kind = 0u;
        p.minX = minX;
        p.minY = minY;
        p.maxX = maxX;
        p.maxY = maxY;
        p.fx0 = fx0; p.fy0 = fy0; p.fx1 = fx1; p.fy1 = fy1; p.fx2 = fx2; p.fy2 = fy2;
        p.winding = (denom < 0.0f) ? -1.0f : 1.0f;
        p.invAbsDenom = 1.0f / std::fabs(denom);
        p.z0 = v0.z; p.z1 = v1.z; p.z2 = v2.z;
        p.s0 = v0.s; p.s1 = v1.s; p.s2 = v2.s;
        p.t0 = v0.t; p.t1 = v1.t; p.t2 = v2.t;
        p.q0 = v0.q; p.q1 = v1.q; p.q2 = v2.q;
        p.uv0 = v0.u | (static_cast<uint32_t>(v0.v) << 16u);
        p.uv1 = v1.u | (static_cast<uint32_t>(v1.v) << 16u);
        p.uv2 = v2.u | (static_cast<uint32_t>(v2.v) << 16u);
    }
    else
    {
        // Points and lines: the CPU draws them. Pages from the vertex bounds.
        fallback = Fallback::Type;
        const int n = state.prim.type == GS_PRIM_POINT ? 1 : 2;
        int minX = 4096, minY = 4096, maxX = -4096, maxY = -4096;
        for (int i = 0; i < n; ++i)
        {
            const int x = static_cast<int>(std::floor(batch.vertices[i].x)) - ofx;
            const int y = static_cast<int>(std::floor(batch.vertices[i].y)) - ofy;
            minX = std::min(minX, x - 1); maxX = std::max(maxX, x + 1);
            minY = std::min(minY, y - 1); maxY = std::max(maxY, y + 1);
        }
        p.minX = GSInternal::clampInt(minX, ctx.scissor.x0, ctx.scissor.x1);
        p.maxX = GSInternal::clampInt(maxX, ctx.scissor.x0, ctx.scissor.x1);
        p.minY = GSInternal::clampInt(minY, ctx.scissor.y0, ctx.scissor.y1);
        p.maxY = GSInternal::clampInt(maxY, ctx.scissor.y0, ctx.scissor.y1);
    }
    p.rgba0 = packRgba(v0);
    p.rgba1 = packRgba(v1);
    p.rgba2 = packRgba(v2);
    p.fog = static_cast<uint32_t>(v0.fog) | (static_cast<uint32_t>(v1.fog) << 8u) | (static_cast<uint32_t>(v2.fog) << 16u);

    st = si.st;

    // Pages
    pages.depthUsed = si.depthUsed;
    pages.target = Rect{p.minX, p.minY, p.maxX, p.maxY};
    pages.drawn = pages.target;
    if (p.kind == 0u && m_layers > 1u) // drawn only matters upscaled
    {
        // The bounds reach a pixel past the last one whose samples (x + 0.5 .. x + 1) can be inside.
        pages.drawn.x1 = std::max(p.minX, std::min(p.maxX, static_cast<int>(std::floor(std::max({p.fx0, p.fx1, p.fx2}) - 0.5f + 1.0f / 32.0f))));
        pages.drawn.y1 = std::max(p.minY, std::min(p.maxY, static_cast<int>(std::floor(std::max({p.fy0, p.fy1, p.fy2}) - 0.5f + 1.0f / 32.0f))));
    }
    {
        // Consecutive primitives mostly cover the same pages: keep the last page rectangle's sets.
        StateInfo &cache = m_stateInfo;
        auto key = [&](uint32_t pw, uint32_t ph)
        {
            return static_cast<uint64_t>(static_cast<uint32_t>(p.minX) >> pw) | (static_cast<uint64_t>(static_cast<uint32_t>(p.maxX) >> pw) << 16u) |
                   (static_cast<uint64_t>(static_cast<uint32_t>(p.minY) >> ph) << 32u) | (static_cast<uint64_t>(static_cast<uint32_t>(p.maxY) >> ph) << 48u);
        };
        const bool keyed = p.minX >= 0 && p.minY >= 0 && p.minX <= p.maxX && p.minY <= p.maxY && p.maxX <= 2047 && p.maxY <= 2047;
        const uint64_t frameKey = keyed ? key(si.fpw, si.fph) : 0u;
        const uint64_t depthKey = keyed && pages.depthUsed ? key(si.zpw, si.zph) : 0u;
        if (!keyed || !cache.pagesValid || cache.frameKey != frameKey || cache.depthKey != depthKey)
        {
            cache.frame = pagesForRect(st.fpsm, st.fbp, st.fbw, p.minX, p.minY, p.maxX, p.maxY);
            cache.depth.reset();
            if (pages.depthUsed)
                cache.depth = pagesForRect(st.zpsm, st.zbp, st.fbw, p.minX, p.minY, p.maxX, p.maxY);
            cache.texFast = state.prim.tme && si.texCached && (si.texPages & (cache.frame | cache.depth)).none();
            cache.depthShare = pages.depthUsed && (cache.frame & cache.depth).any();
            cache.frameKey = frameKey;
            cache.depthKey = depthKey;
            cache.pagesValid = keyed;
        }
        pages.frame = cache.frame;
        pages.depth = cache.depth;
    }
    const bool texFast = si.texFast;
    if (texFast)
    {
        // A small texture apart from the target: every page any primitive of this state can reach
        // (a superset of this primitive's, so only versioning is more conservative). The texel
        // rectangles are only needed when texture and target share pages.
        pages.texture = si.texPages;
        ++m_texFastPrims;
    }
    else if (state.prim.tme)
    {
        // The texels this primitive can reach: the vertices' texel coordinates (texel-space values
        // interpolate within their range; with perspective that holds while every q has one sign),
        // one texel more for filtering, then the wrap mode.
        float lo[2] = {0.0f, 0.0f}, hi[2] = {-1.0f, -1.0f};
        bool bounded = true;
        auto include = [&](float u, float v)
        {
            if (hi[0] < lo[0])
            {
                lo[0] = hi[0] = u;
                lo[1] = hi[1] = v;
                return;
            }
            lo[0] = std::min(lo[0], u); hi[0] = std::max(hi[0], u);
            lo[1] = std::min(lo[1], v); hi[1] = std::max(hi[1], v);
        };
        bool exact = false;
        if (state.prim.type == GS_PRIM_SPRITE)
        {
            // Sample coordinates are linear in x and y: the clipped rect's first and last pixel
            // centres give the extremes, computed as the shader computes them.
            auto coordinate = [&](float texF, uint32_t size) -> float
            {
                if (state.prim.fst)
                {
                    const int fixedPoint = static_cast<int>((texF * 16.0f) + 0.5f);
                    return static_cast<float>(static_cast<uint16_t>(GSInternal::clampInt(fixedPoint, 0, 0xFFFF))) / 16.0f;
                }
                const float normalized = texF / static_cast<float>(size);
                const float invQ = 1.0f / fabsQ(1.0f);
                return normalized * invQ * static_cast<float>(size);
            };
            auto at = [&](float a0, float a1, int pixel, int origin, float span, uint32_t size, float sample)
            {
                const float t = (static_cast<float>(pixel - origin) + sample) / span;
                return coordinate(a0 + (a1 - a0) * t, size);
            };
            // The last layer's samples are the furthest from the first pixel's centre.
            const float last = 0.5f + static_cast<float>(m_scale - 1u) / static_cast<float>(m_scale);
            include(at(p.su0, p.su1, p.minX, p.ux0, p.spriteW, st.texW, 0.5f), at(p.sv0, p.sv1, p.minY, p.uy0, p.spriteH, st.texH, 0.5f));
            include(at(p.su0, p.su1, p.maxX, p.ux0, p.spriteW, st.texW, last), at(p.sv0, p.sv1, p.maxY, p.uy0, p.spriteH, st.texH, last));
            exact = true;
        }
        else if (state.prim.fst)
        {
            for (const GSVertex *v : {&v0, &v1, &v2})
                include(static_cast<float>(v->u) / 16.0f, static_cast<float>(v->v) / 16.0f);
        }
        else
        {
            const bool positive = v0.q > 1.0e-8f && v1.q > 1.0e-8f && v2.q > 1.0e-8f;
            const bool negative = v0.q < -1.0e-8f && v1.q < -1.0e-8f && v2.q < -1.0e-8f;
            bounded = positive || negative;
            if (bounded)
                for (const GSVertex *v : {&v0, &v1, &v2})
                    include(v->s / v->q * static_cast<float>(st.texW), v->t / v->q * static_cast<float>(st.texH));
        }
        // Per axis, up to two texel ranges: the reachable range, and under REPEAT the far edge a
        // bilinear sample at texel 0 wraps to.
        struct Range { int first, last; };
        auto axis = [&](int index, uint32_t size, uint32_t mode, uint32_t rmin, uint32_t rmax, Range out[2]) -> int
        {
            const int full = std::max(static_cast<int>(size) - 1, 0);
            const bool finite = bounded && std::isfinite(lo[index]) && std::isfinite(hi[index]) &&
                                std::fabs(lo[index]) < 1.0e6f && std::fabs(hi[index]) < 1.0e6f;
            int a = -1000000, b = 1000000;
            if (finite && exact)
            {
                // lo/hi are the exact extreme sample coordinates: the texels PrepareTextureAxis picks.
                if (state.linearFilter)
                {
                    a = static_cast<int>(std::floor(lo[index] - 0.5f));
                    b = static_cast<int>(std::floor(hi[index] - 0.5f)) + 1;
                }
                else
                {
                    a = static_cast<int>(lo[index]);
                    b = static_cast<int>(hi[index]);
                }
            }
            else if (finite)
            {
                const int margin = state.linearFilter ? 1 : 0;
                a = static_cast<int>(std::floor(lo[index])) - margin;
                b = static_cast<int>(std::ceil(hi[index])) + margin;
            }
            if (finite && m_layers > 1u)
            {
                // Upscaled reads (prepareAxisHires) can pick the texel before the 1x one.
                a -= 1;
                b += 1;
            }
            switch (mode)
            {
            case 0: // REPEAT
                if (a >= 0 && b <= full)
                    return out[0] = {a, b}, 1;
                if (a >= -1 && b <= full + 1)
                {
                    out[0] = {0, std::min(b, full)};
                    out[1] = {a < 0 ? full : 0, a < 0 ? full : 0};
                    if (b > full)
                        out[1] = {0, 0}; // texel `size` wraps to 0, already covered
                    return 2;
                }
                return out[0] = {0, full}, 1;
            case 1: // CLAMP
                return out[0] = {std::clamp(a, 0, full), std::clamp(b, 0, full)}, 1;
            case 2: // REGION_CLAMP
            {
                const int hiR = static_cast<int>(std::max(rmin, rmax));
                return out[0] = {std::clamp(a, static_cast<int>(rmin), hiR), std::clamp(b, static_cast<int>(rmin), hiR)}, 1;
            }
            default: // REGION_REPEAT: (c & min) | max
                return out[0] = {0, static_cast<int>(rmin | rmax)}, 1;
            }
        };
        Range ur[2], vr[2];
        const int nu = axis(0, st.texW, st.wrapU, st.minU, st.maxU, ur);
        const int nv = axis(1, st.texH, st.wrapV, st.minV, st.maxV, vr);
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j)
            {
                const Rect r{std::min(ur[i].first, 2047), std::min(vr[j].first, 2047), std::min(ur[i].last, 2047), std::min(vr[j].last, 2047)};
                pages.texture |= pagesForRect(st.tpsm, st.tbp0, st.tbw, r.x0, r.y0, r.x1, r.y1);
                pages.texels[pages.texelRects++] = r;
            }
    }

    if (fallback != Fallback::None)
        return true;
    if (si.formatFallback != Fallback::None)
        fallback = si.formatFallback;
    else if (si.depthShare)
    {
        if (blocksOverlap(st.fpsm, st.fbp, st.fbw, &pages.target, 1, st.zpsm, st.zbp, st.fbw, pages.target))
            fallback = Fallback::TargetOverlap;
        else
            ++m_rescued[0];
    }
    if (fallback == Fallback::None && state.prim.tme && !texFast && (pages.texture & (pages.frame | pages.depth)).any())
    {
        // Sharing pages is common (an effect samples one part of a buffer and draws another); only
        // texels in the blocks the primitive draws make its result depend on drawing order.
        const bool frame = (pages.texture & pages.frame).any() &&
                           blocksOverlap(st.tpsm, st.tbp0, st.tbw, pages.texels, pages.texelRects, st.fpsm, st.fbp, st.fbw, pages.target);
        const bool depth = !frame && pages.depthUsed && (pages.texture & pages.depth).any() &&
                           blocksOverlap(st.tpsm, st.tbp0, st.tbw, pages.texels, pages.texelRects, st.zpsm, st.zbp, st.fbw, pages.target);
        if (frame || depth)
            fallback = Fallback::Feedback;
        else
            ++m_rescued[1];
    }
    return true;
}

void GSVulkanBackend::queuePrimitive(const GpuPrim &primIn, const GpuState &stateIn, const GSPrimitiveBatch &batch)
{
    GpuPrim prim = primIn;
    GpuState state = stateIn;
    if (!m_batchPrims.empty() &&
        (m_batchFbp != state.fbp || m_batchFbw != state.fbw || m_batchFpsm != state.fpsm || m_batchZbp != state.zbp ||
         m_batchZpsm != state.zpsm))
        flushGpu(FlushReason::Target);
    else if (!m_batchPrims.empty() && (m_batchPrims.size() >= kMaxPrims || m_batchStates.size() >= kMaxStates ||
                                       m_binPairs.size() >= kMaxTilePrims - kMaxTiles))
        flushGpu(FlushReason::Capacity);
    if (m_batchPrims.empty())
    {
        m_batchFbp = state.fbp;
        m_batchFbw = state.fbw;
        m_batchFpsm = state.fpsm;
        m_batchZbp = state.zbp;
        m_batchZpsm = state.zpsm;
        m_haveLastClut = false;
    }

    if ((state.flags & F_TME) != 0u && isIndexed(state.tpsm) && m_gpuClut)
    {
        // The snapshot after the batch's loads so far (resolved at flush).
        const auto &tex = batch.state.context.tex0;
        state.clutSnap = static_cast<uint32_t>(m_batchClutLoads.size() / 8u);
        state.clutMode = static_cast<uint32_t>(tex.cpsm) | (static_cast<uint32_t>(tex.csm) << 8u) | (static_cast<uint32_t>(tex.csa) << 16u);
    }
    else if ((state.flags & F_TME) != 0u && isIndexed(state.tpsm))
    {
        const auto &tex = batch.state.context.tex0;
        const auto &texa = batch.state.texa;
        const uint64_t key[2] = {m_cpu.ClutGeneration(),
                                 static_cast<uint64_t>(tex.cpsm) | (static_cast<uint64_t>(tex.csm) << 8) | (static_cast<uint64_t>(tex.csa) << 16) |
                                     (static_cast<uint64_t>(tex.psm) << 24) | (static_cast<uint64_t>(texa.ta0) << 32) |
                                     (static_cast<uint64_t>(texa.ta1) << 40) | (static_cast<uint64_t>(texa.aem) << 48)};
        uint32_t clut[256];
        const bool sameSource = key[0] == m_lastClutKey[0] && key[1] == m_lastClutKey[1];
        if (sameSource)
            std::memcpy(clut, m_lastClut, sizeof(clut));
        else
            m_cpu.ExpandClutTo(batch.state, clut);
        if (!m_haveLastClut || (!sameSource && std::memcmp(clut, m_lastClut, sizeof(clut)) != 0))
        {
            if (m_batchCluts.size() / 256u >= kMaxCluts)
            {
                flushGpu(FlushReason::Capacity);
                return queuePrimitive(primIn, stateIn, batch);
            }
            m_batchCluts.insert(m_batchCluts.end(), clut, clut + 256);
            m_haveLastClut = true;
        }
        std::memcpy(m_lastClut, clut, sizeof(clut));
        m_lastClutKey[0] = key[0];
        m_lastClutKey[1] = key[1];
        state.clut = static_cast<uint32_t>(m_batchCluts.size() / 256u - 1u);
    }

    // state is m_stateInfo's st (buildPrimitive ran just before) with the fields in the key changed.
    const QueuedStateKey key{m_stateInfo.serial, state.flags, state.clut, state.clutSnap, state.clutMode};
    if (m_batchStates.empty() || (key != m_lastQueuedState && std::memcmp(&m_batchStates.back(), &state, sizeof(state)) != 0))
        m_batchStates.push_back(state);
    m_lastQueuedState = key;
    prim.state = static_cast<uint32_t>(m_batchStates.size() - 1u);

    const uint32_t index = static_cast<uint32_t>(m_batchPrims.size());
    prim.epoch = m_epoch;
    m_batchPrims.push_back(prim);
    for (uint32_t ty = static_cast<uint32_t>(prim.minY) / kTileSize; ty <= static_cast<uint32_t>(prim.maxY) / kTileSize; ++ty)
        for (uint32_t tx = static_cast<uint32_t>(prim.minX) / kTileSize; tx <= static_cast<uint32_t>(prim.maxX) / kTileSize; ++tx)
            m_binPairs.emplace_back(ty * kTileGrid + tx, index);
}

bool GSVulkanBackend::submitPixels(const GSPrimitiveBatch &batch)
{
    GpuPrim box;
    GpuState st;
    PrimitivePages pages;
    Fallback fallback;
    if (!buildPrimitive(batch, box, st, pages, fallback))
        return true; // draws nothing
    if (!isTargetFormat(st.fpsm) || (pages.depthUsed && !isTargetFormat(st.zpsm)) ||
        (pages.depthUsed && (pages.frame & pages.depth).any() &&
         blocksOverlap(st.fpsm, st.fbp, st.fbw, &pages.target, 1, st.zpsm, st.zbp, st.fbw, pages.target)))
        return false;
    st.flags &= ~F_TME; // GSCpuBackend draws points and lines untextured

    // The pixels, exactly as GSCpuBackend::DrawPrimitiveRows (points) and DrawLine produce them.
    struct Pixel
    {
        int x, y;
        uint32_t z, rgba, fog;
    };
    static thread_local std::vector<Pixel> pixels;
    pixels.clear();
    const GSDrawState &state = batch.state;
    const auto &ctx = state.context;
    const int ofx = ctx.xyoffset.ofx >> 4;
    const int ofy = ctx.xyoffset.ofy >> 4;
    auto pack = [](uint8_t r, uint8_t g, uint8_t b, uint8_t a)
    {
        return static_cast<uint32_t>(r) | (static_cast<uint32_t>(g) << 8u) | (static_cast<uint32_t>(b) << 16u) |
               (static_cast<uint32_t>(a) << 24u);
    };
    if (state.prim.type == GS_PRIM_POINT)
    {
        const GSVertex &v = batch.vertices[0];
        pixels.push_back({static_cast<int>(v.x) - ofx, static_cast<int>(v.y) - ofy, static_cast<uint32_t>(v.z), pack(v.r, v.g, v.b, v.a),
                          v.fog});
    }
    else
    {
        const GSVertex &v0 = batch.vertices[0];
        const GSVertex &v1 = batch.vertices[1];
        int x0 = static_cast<int>(v0.x) - ofx;
        int y0 = static_cast<int>(v0.y) - ofy;
        int x1 = static_cast<int>(v1.x) - ofx;
        int y1 = static_cast<int>(v1.y) - ofy;
        const int dx = std::abs(x1 - x0);
        const int dy = -std::abs(y1 - y0);
        const int sx = (x0 < x1) ? 1 : -1;
        const int sy = (y0 < y1) ? 1 : -1;
        int err = dx + dy;
        int totalSteps = std::max(std::abs(x1 - x0), std::abs(y1 - y0));
        if (totalSteps == 0)
            totalSteps = 1;
        int step = 0;
        auto clampU8 = [](int v) { return static_cast<uint8_t>(std::clamp(v, 0, 255)); };
        for (;;)
        {
            float t = static_cast<float>(step) / static_cast<float>(totalSteps);
            uint8_t r, g, b, a;
            if (state.prim.iip)
            {
                r = clampU8(static_cast<int>(v0.r + (v1.r - v0.r) * t));
                g = clampU8(static_cast<int>(v0.g + (v1.g - v0.g) * t));
                b = clampU8(static_cast<int>(v0.b + (v1.b - v0.b) * t));
                a = clampU8(static_cast<int>(v0.a + (v1.a - v0.a) * t));
            }
            else
            {
                r = v1.r;
                g = v1.g;
                b = v1.b;
                a = v1.a;
            }
            const double z = (v0.z + (v1.z - v0.z) * t);
            const uint8_t fog = clampU8(static_cast<int>(v0.fog + (v1.fog - v0.fog) * t));
            pixels.push_back({x0, y0, static_cast<uint32_t>(z), pack(r, g, b, a), fog});
            if (x0 == x1 && y0 == y1)
                break;
            const int e2 = 2 * err;
            if (e2 >= dy)
            {
                err += dy;
                x0 += sx;
            }
            if (e2 <= dx)
            {
                err += dx;
                y0 += sy;
            }
            ++step;
        }
    }

    // The pages are those of the bounding box buildPrimitive took; nothing is sampled.
    const PageSet written = pages.frame | pages.depth;
    if ((written & m_batchRead).any())
        flushGpu(FlushReason::Hazard);
    ++m_pixelPrimitives;
    for (const Pixel &px : pixels)
    {
        // WritePixel drops pixels outside the scissor; doing it here also keeps binning in range.
        if (px.x < ctx.scissor.x0 || px.x > ctx.scissor.x1 || px.y < ctx.scissor.y0 || px.y > ctx.scissor.y1)
            continue;
        GpuPrim p{};
        p.kind = 2u;
        p.minX = p.maxX = px.x;
        p.minY = p.maxY = px.y;
        p.spriteZ = px.z;
        p.rgba0 = px.rgba;
        p.fog = px.fog;
        queuePrimitive(p, st, batch);
        setPrimTexture(PageSet{});
        ++m_pixelsQueued;
        addDrawn(Rect{px.x, px.y, px.x, px.y});
    }
    m_batchWritten |= written;
    unstamp(written);
    return true;
}

void GSVulkanBackend::Submit(const GSPrimitiveBatch &batch)
{
    std::unique_lock<std::recursive_mutex> lock(m_mutex, std::defer_lock);
    if (m_streamThread.load(std::memory_order_relaxed) != streamThreadToken())
        lock.lock(); // not inside this thread's BeginStream

    if (batch.state.prim.type == GS_PRIM_POINT || batch.state.prim.type == GS_PRIM_LINE || batch.state.prim.type == GS_PRIM_LINESTRIP)
    {
        if (submitPixels(batch))
        {
            ++m_gpuPrims;
            if (m_ref)
                m_ref->Submit(batch);
            return;
        }
    }
    GpuPrim prim;
    GpuState state;
    PrimitivePages pages;
    Fallback fallback;
    const bool draws = buildPrimitive(batch, prim, state, pages, fallback);
    if (draws)
    {
        const PageSet written = pages.frame | pages.depth;
        const bool snapshot = fallback == Fallback::Feedback && m_gpuFeedback;
        if (fallback != Fallback::None && !snapshot)
        {
            ++m_cpuPrims;
            ++m_fallbacks[static_cast<size_t>(fallback)];
            cpuAccess(pages.texture | written, written, Access::CpuPrimitive);
            if (m_cpuClutStale && (state.flags & F_TME) != 0u && isIndexed(state.tpsm))
                syncCpuClut();
            m_cpu.Submit(batch);
            markCpuWrite(written);
            unstamp(written);
        }
        else
        {
            if ((pages.texture & m_batchWritten).any())
                flushGpu(FlushReason::Texture); // it samples what the batch draws
            else if ((written & m_batchRead).any())
                flushGpu(FlushReason::Hazard); // tiles run in parallel: an earlier primitive's reads could see these writes
            if (m_layers > 1u && (state.flags & F_TME) != 0u && samplesHires(state, pages))
            {
                state.flags |= F_HIRES; // a texture drawn upscaled (the batch draws none of the pages it samples)
                ++m_hiresPrims;
            }
            ++m_gpuPrims;
            if (snapshot)
            {
                // It samples blocks it draws: reads go to a copy taken before the batch, which holds
                // what this primitive would see (no earlier primitive of the batch wrote those pages,
                // or the flush above cut the batch). Later writes cannot reach the copy, so these
                // reads are not batch reads either.
                state.flags |= F_SNAPSHOT;
                ++m_snapshotPrims;
                queuePrimitive(prim, state, batch);
                setPrimTexture(PageSet{}); // reads the snapshot, never a version
                m_batchSnapshot |= pages.texture;
                m_batchWritten |= written;
                unstamp(written);
                addDrawn(pages.drawn);
            }
            else
            {
                queuePrimitive(prim, state, batch);
                setPrimTexture(pages.texture);
                m_batchWritten |= written;
                unstamp(written);
                addDrawn(pages.drawn);
                m_batchRead |= pages.texture;
            }
        }
    }
    if (m_ref)
        m_ref->Submit(batch);
}

// --- execution ------------------------------------------------------------------------------------

void GSVulkanBackend::recordPageCopies(VkCommandBuffer cmd, VkBuffer source, VkBuffer destination, const PageSet &pages, uint32_t layers,
                                       VkDeviceSize sourceStride, VkDeviceSize destinationStride)
{
    std::vector<VkBufferCopy> regions;
    for (size_t page = pages._Find_first(); page < kPageCount; page = pages._Find_next(page))
    {
        const VkDeviceSize offset = static_cast<VkDeviceSize>(page) * kPageSize;
        if (!regions.empty() && regions.back().srcOffset + regions.back().size == offset)
            regions.back().size += kPageSize;
        else
            regions.push_back({offset, offset, kPageSize});
    }
    if (regions.empty())
        return;
    const size_t perLayer = regions.size();
    for (uint32_t layer = 1; layer < layers; ++layer)
        for (size_t i = 0; i < perLayer; ++i)
            regions.push_back({regions[i].srcOffset + layer * sourceStride, regions[i].dstOffset + layer * destinationStride, regions[i].size});
    vkCmdCopyBuffer(cmd, source, destination, static_cast<uint32_t>(regions.size()), regions.data());
}

void GSVulkanBackend::replicateToLayers(std::vector<VkBufferCopy> &regions, bool source) const
{
    const size_t perLayer = regions.size();
    for (uint32_t layer = 1; layer < m_layers; ++layer)
        for (size_t i = 0; i < perLayer; ++i)
        {
            VkBufferCopy r = regions[i];
            r.dstOffset += layer * m_layerBytes;
            if (source)
                r.srcOffset += layer * m_layerBytes;
            regions.push_back(r);
        }
}

void GSVulkanBackend::markHires(uint32_t psm, uint32_t block, uint32_t bw, const Rect &rect, const PageSet &pages)
{
    if (!forEachBlockInRect(psm, block, bw, rect, [&](uint32_t b) { m_hiresBlocks[b / 32u] |= 1u << (b % 32u); }))
        for (size_t page = pages._Find_first(); page < kPageCount; page = pages._Find_next(page))
            m_hiresBlocks[page] = ~0u; // layout not modelled: the whole pages
    for (size_t page = pages._Find_first(); page < kPageCount; page = pages._Find_next(page))
        if (m_hiresBlocks[page] != 0u)
            m_hiresPages.set(page);
}

void GSVulkanBackend::clearHires(const PageSet &pages)
{
    const PageSet lost = pages & m_hiresPages;
    if (lost.none())
        return;
    m_hiresLost += lost.count();
    for (size_t page = lost._Find_first(); page < kPageCount; page = lost._Find_next(page))
        m_hiresBlocks[page] = 0u;
    m_hiresPages &= ~lost;
}

bool GSVulkanBackend::samplesHires(const GpuState &st, const PrimitivePages &pages)
{
    if ((pages.texture & m_hiresPages).none())
        return false;
    bool hit = false;
    auto test = [&](const Rect &r)
    {
        if (!forEachBlockInRect(st.tpsm, st.tbp0, st.tbw, r, [&](uint32_t b) { hit |= ((m_hiresBlocks[b / 32u] >> (b % 32u)) & 1u) != 0u; }))
            hit = true;
    };
    if (pages.texelRects == 0)
        test(Rect{0, 0, static_cast<int>(std::min<uint32_t>(st.texW, 2048u)) - 1, static_cast<int>(std::min<uint32_t>(st.texH, 2048u)) - 1});
    for (int i = 0; i < pages.texelRects && !hit; ++i)
        test(pages.texels[i]);
    return hit;
}

void GSVulkanBackend::submitAndWait(VkCommandBuffer cmd)
{
    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cmd;
    if (VkResult r = vkQueueSubmit(m_vk.queue, 1, &submit, m_fence); r != VK_SUCCESS)
    {
        std::cerr << "[gs-vk] vkQueueSubmit: " << ps2vk::resultName(r) << std::endl;
        return;
    }
    vkWaitForFences(m_vk.device, 1, &m_fence, VK_TRUE, UINT64_MAX);
    vkResetFences(m_vk.device, 1, &m_fence);
}

void GSVulkanBackend::flushGpu(FlushReason reason)
{
    if (m_batchPrims.empty() && m_batchClutLoads.empty())
        return;
    ++m_flushes[static_cast<size_t>(reason)];
    m_cpu.Flush(); // the shadow pages uploaded below must hold every CPU write so far

    // Bin primitives into tiles, keeping submission order within each tile (counting sort over
    // the tiles the batch touches only; m_binCounts is all zero between batches).
    m_binTiles.clear();
    for (const auto &pair : m_binPairs)
        if (m_binCounts[pair.first]++ == 0u)
            m_binTiles.push_back(pair.first);
    const uint32_t activeTiles = static_cast<uint32_t>(m_binTiles.size());
    const uint32_t stagingPages = static_cast<uint32_t>(m_cpuDirty.count());

    // This segment's versions: the table, (first, count) per page then (epochEnd, slot) per version,
    // grouped by page in creation (so epoch) order; and from it each primitive's version list.
    const bool versioned = !m_versions.empty();
    bool versionTable = false;
    if (versioned)
    {
        m_versionScratch.assign(kVersionTableWords, 0u);
        uint32_t *pageInfo = m_versionScratch.data();
        uint32_t *entries = pageInfo + 2u * kPageCount;
        for (const VersionEntry &e : m_versions)
            ++pageInfo[e.page * 2u + 1u];
        uint32_t next = 0u;
        for (uint32_t page = 0; page < kPageCount; ++page)
        {
            pageInfo[page * 2u] = next;
            next += pageInfo[page * 2u + 1u];
            pageInfo[page * 2u + 1u] = 0u; // refilled below as the write cursor
        }
        for (size_t v = 0; v < m_versions.size(); ++v)
        {
            const VersionEntry &e = m_versions[v];
            const uint32_t at = pageInfo[e.page * 2u] + pageInfo[e.page * 2u + 1u]++;
            entries[at * 2u] = e.epochEnd;
            entries[at * 2u + 1u] = static_cast<uint32_t>(v);
        }
        bool searched = resolveVersionLists(false);
        if (m_versionLists.size() > kMaxSegmentListWords)
            searched = resolveVersionLists(true);
        versionTable = searched || !m_batchClutLoads.empty(); // CLUT loads search it too
    }
    else
        m_versionLists.clear();
    const uint32_t versionWords = (versionTable ? kVersionTableWords : 0u) + static_cast<uint32_t>(m_versionLists.size());

    // This segment's records go at the end of the open slot's; a full slot is submitted first.
    Slot *slot = &openSlot();
    if (slot->primsUsed + m_batchPrims.size() > kSlotPrims || slot->statesUsed + m_batchStates.size() > kSlotStates ||
        slot->clutsUsed + m_batchCluts.size() / 256u > kSlotCluts || slot->tilesUsed + activeTiles > kSlotTiles ||
        slot->tilePrimsUsed + m_binPairs.size() > kSlotTilePrims ||
        slot->stagingPagesUsed + stagingPages > kSlotStagingPages ||
        slot->versionsUsed + versionWords > kSlotVersionWords ||
        slot->clutLoadsUsed + m_batchClutLoads.size() / 8u > kSlotClutLoads ||
        slot->clutSnapshotsUsed + m_batchClutLoads.size() / 8u + 1u > kSlotClutSnapshots ||
        slot->mergesUsed + m_mergePages.count() > kSlotMerges)
    {
        submitOpen();
        slot = &openSlot();
    }
    const uint32_t primBase = slot->primsUsed, stateBase = slot->statesUsed, clutBase = slot->clutsUsed;
    const uint32_t tileBase = slot->tilesUsed, tilePrimBase = slot->tilePrimsUsed;

    // Records are assembled in host memory and copied out in one sequential pass per buffer: the
    // slot buffers are usually device-local mappable memory (resizable BAR), where any read and any
    // scattered write crosses the bus uncached.
    m_tileScratch.resize(static_cast<size_t>(activeTiles) * 4u);
    m_tilePrimScratch.resize(m_binPairs.size());
    uint32_t first = 0, maxTile = 0;
    for (uint32_t i = 0; i < activeTiles; ++i)
    {
        const uint32_t tile = m_binTiles[i];
        const uint32_t count = m_binCounts[tile];
        maxTile = std::max(maxTile, count);
        uint32_t *t = m_tileScratch.data() + i * 4u;
        t[0] = (tile % kTileGrid) * kTileSize | (((tile / kTileGrid) * kTileSize) << 16u);
        t[1] = tilePrimBase + first;
        t[2] = count;
        t[3] = 0u;
        m_binCounts[tile] = first; // becomes the write cursor
        first += count;
    }
    // Each entry: the primitive's index in the slot (high 16 bits) and its bounds clamped to the
    // tile (4 bits each: x0, x1, y0, y1), so the shader skips primitives that miss a pixel without
    // loading them (dense tiles of small primitives are mostly such skips).
    static_assert(kSlotPrims <= 65536u, "tile entries hold 16-bit primitive indices");
    for (const auto &pair : m_binPairs)
    {
        const GpuPrim &prim = m_batchPrims[pair.second];
        const int tx = static_cast<int>((pair.first % kTileGrid) * kTileSize), ty = static_cast<int>((pair.first / kTileGrid) * kTileSize);
        const auto local = [](int v) { return static_cast<uint32_t>(std::clamp(v, 0, static_cast<int>(kTileSize) - 1)); };
        const uint32_t box = local(prim.minX - tx) | (local(prim.maxX - tx) << 4u) | (local(prim.minY - ty) << 8u) | (local(prim.maxY - ty) << 12u);
        m_tilePrimScratch[m_binCounts[pair.first]++] = ((primBase + pair.second) << 16u) | box;
    }
    for (const uint32_t tile : m_binTiles)
        m_binCounts[tile] = 0u;
    std::memcpy(static_cast<uint32_t *>(slot->tiles.mapped) + tileBase * 4u, m_tileScratch.data(), m_tileScratch.size() * sizeof(uint32_t));
    std::memcpy(static_cast<uint32_t *>(slot->tilePrims.mapped) + tilePrimBase, m_tilePrimScratch.data(),
                m_tilePrimScratch.size() * sizeof(uint32_t));

    // The version table, then the primitives' lists (their offsets become absolute).
    uint32_t versionBase = 0u;
    if (versionWords != 0u)
    {
        versionBase = slot->versionsUsed;
        auto *versionWordsOut = static_cast<uint32_t *>(slot->versions.mapped) + versionBase;
        if (versionTable)
            std::memcpy(versionWordsOut, m_versionScratch.data(), kVersionTableWords * 4u);
        std::memcpy(versionWordsOut + (versionTable ? kVersionTableWords : 0u), m_versionLists.data(), m_versionLists.size() * 4u);
        slot->versionsUsed += versionWords;
    }
    const uint32_t listBase = versionBase + (versionTable ? kVersionTableWords : 0u);
    for (size_t i = 0; i < m_batchPrims.size(); ++i)
    {
        GpuPrim &prim = m_batchPrims[i];
        prim.state += stateBase;
        prim.epoch = versioned && i < m_primVersionList.size() && m_primVersionList[i] != ~0u ? 0x80000000u | (listBase + m_primVersionList[i]) : 0u;
    }
    std::memcpy(static_cast<GpuPrim *>(slot->prims.mapped) + primBase, m_batchPrims.data(), m_batchPrims.size() * sizeof(GpuPrim));
    // CLUT loads: snapshot k of the segment is the CLUT after its first k loads. Without loads the
    // primitives read the current CLUT buffer directly.
    const uint32_t clutLoads = static_cast<uint32_t>(m_batchClutLoads.size() / 8u);
    const uint32_t clutLoadBase = slot->clutLoadsUsed, clutSnapshotBase = slot->clutSnapshotsUsed;
    for (GpuState &state : m_batchStates)
    {
        if (state.clut != 0xFFFFFFFFu)
            state.clut += clutBase;
        if (state.clutSnap != 0xFFFFFFFFu)
            state.clutSnap = clutLoads == 0u ? kClutCurrent : clutSnapshotBase + state.clutSnap;
    }
    if (clutLoads != 0u)
    {
        if (!m_versions.empty())
            for (uint32_t i = 0; i < clutLoads; ++i)
                m_batchClutLoads[i * 8u + 6u] |= 0x80000000u; // read versions (the table below)
        std::memcpy(static_cast<uint32_t *>(slot->clutLoads.mapped) + clutLoadBase * 8u, m_batchClutLoads.data(),
                    m_batchClutLoads.size() * sizeof(uint32_t));
    }
    std::memcpy(static_cast<GpuState *>(slot->states.mapped) + stateBase, m_batchStates.data(), m_batchStates.size() * sizeof(GpuState));
    if (!m_batchCluts.empty())
        std::memcpy(static_cast<uint32_t *>(slot->cluts.mapped) + clutBase * 256u, m_batchCluts.data(), m_batchCluts.size() * sizeof(uint32_t));

    // Pages the CPU wrote since the last segment, as they are now.
    static thread_local std::vector<VkBufferCopy> uploads;
    uploads.clear();
    auto *staging = static_cast<uint8_t *>(slot->staging.mapped);
    for (size_t page = m_cpuDirty._Find_first(); page < kPageCount; page = m_cpuDirty._Find_next(page))
    {
        const VkDeviceSize src = static_cast<VkDeviceSize>(slot->stagingPagesUsed) * kPageSize;
        std::memcpy(staging + src, m_shadowBytes + page * kPageSize, kPageSize);
        const VkDeviceSize dst = static_cast<VkDeviceSize>(page) * kPageSize;
        if (!uploads.empty() && uploads.back().srcOffset + uploads.back().size == src && uploads.back().dstOffset + uploads.back().size == dst)
            uploads.back().size += kPageSize;
        else
            uploads.push_back({src, dst, kPageSize});
        ++slot->stagingPagesUsed;
    }

    // This segment's versions taken from the shadow, staged as they were taken (versionSampledPages).
    uploads.insert(uploads.end(), m_stagedVersionCopies.begin(), m_stagedVersionCopies.end());
    m_stagedVersionCopies.clear();
    replicateToLayers(uploads, false); // the same pages in every layer

    VkCommandBuffer cmd = slot->cmd;
    writeTimestamp(*slot);
    fullBarrier(cmd);
    const bool gpuVersions = !m_gpuVersionCopies.empty();
    recordGpuVersionCopies(cmd); // reads pages the GPU owns, which the uploads do not write
    if (!uploads.empty())
        vkCmdCopyBuffer(cmd, slot->staging.buffer, m_vram.buffer, static_cast<uint32_t>(uploads.size()), uploads.data());
    if (!uploads.empty() || gpuVersions)
        fullBarrier(cmd);
    const PageSet merged = m_mergePages; // verified with the pages the batch draws
    if (m_mergePages.any())
    {
        applyMerges(*slot);
        fullBarrier(cmd);
    }
    if (m_batchSnapshot.any())
    {
        recordPageCopies(cmd, m_vram.buffer, m_snapshot.buffer, m_batchSnapshot, m_layers, m_layerBytes, kMemorySize);
        fullBarrier(cmd);
        m_snapshotPages += m_batchSnapshot.count();
    }
    if (clutLoads != 0u)
    {
        // Phase 0 reads every load's entries, phase 1 builds the snapshots from them.
        uint32_t clutPush[6] = {clutLoadBase, clutLoads, clutSnapshotBase, versionBase, 0u, m_scale};
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_clutPipeline);
        vkCmdPushConstants(cmd, m_pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(clutPush), clutPush);
        vkCmdDispatch(cmd, clutLoads, 1, 1);
        fullBarrier(cmd);
        clutPush[4] = 1u;
        vkCmdPushConstants(cmd, m_pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(clutPush), clutPush);
        vkCmdDispatch(cmd, clutLoads, 1, 1);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_pipeline);
        fullBarrier(cmd);
        slot->clutLoadsUsed += clutLoads;
        slot->clutSnapshotsUsed += clutLoads + 1u;
    }
    writeTimestamp(*slot);
    const int32_t push[6] = {m_debugX, m_debugY, static_cast<int32_t>(tileBase), static_cast<int32_t>(versionBase), 0,
                             static_cast<int32_t>(m_scale)};
    vkCmdPushConstants(cmd, m_pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    if (activeTiles != 0u)
        vkCmdDispatch(cmd, activeTiles, m_layers, 1);
    writeTimestamp(*slot);
    if (m_gpuTiming)
        slot->segmentSizes.push_back({activeTiles, static_cast<uint32_t>(m_binPairs.size()), maxTile});

    slot->primsUsed += static_cast<uint32_t>(m_batchPrims.size());
    slot->statesUsed += static_cast<uint32_t>(m_batchStates.size());
    slot->clutsUsed += static_cast<uint32_t>(m_batchCluts.size() / 256u);
    slot->tilesUsed += activeTiles;
    slot->tilePrimsUsed += static_cast<uint32_t>(m_binPairs.size());

    if (m_debugX >= 0 || m_ref)
    {
        submitOpen(); // the probes read results back per batch
        waitAll();
    }
    else if (++slot->segments >= 16u || gpuIdle())
        submitOpen(); // keep the GPU busy while recording continues

    if (m_layers > 1u && !m_batchPrims.empty())
    {
        // Pages uploaded whole above are the same in every layer again (markCpuWrite cleared them);
        // what the segment draws differs. One target per segment: the union of its primitives.
        const Rect drawn = m_batchDrawn;
        const GpuState &target = m_batchStates.front();
        bool depth = false;
        for (const GpuState &state : m_batchStates)
            depth |= (state.flags & F_ZMASK) == 0u;
        markHires(target.fpsm, target.fbp, target.fbw, drawn, m_batchWritten);
        if (depth)
            markHires(target.zpsm, target.zbp, target.fbw, drawn, m_batchWritten);
    }
    m_cpuDirty.reset();
    m_gpuDirty |= m_batchWritten;
    ++m_gpuBatches;
    if (m_debugX >= 0)
    {
        auto *d = static_cast<uint32_t *>(m_debug.mapped);
        const uint32_t count = std::min<uint32_t>(d[0], 4096u);
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint32_t *r = d + 4 + i * 4;
            float f1, f2, f3;
            std::memcpy(&f1, &r[1], 4);
            std::memcpy(&f2, &r[2], 4);
            std::memcpy(&f3, &r[3], 4);
            switch (r[0])
            {
            case 0: std::fprintf(stderr, "[gs-dbg gpu] batch %llu prim %u kind %u state %u\n", (unsigned long long)m_gpuBatches, r[1], r[2], r[3]); break;
            case 1: std::fprintf(stderr, "[gs-dbg gpu] tri w=%a %a %a\n", f1, f2, f3); break;
            case 2: std::fprintf(stderr, "[gs-dbg gpu]   tex=%a,%a u=%d,%d", f1, f2, int(r[3] & 0xFFFF), int(r[3] >> 16)); break;
            case 3: std::fprintf(stderr, ",%a v=%d,%d,%a\n", f1, int(r[2] & 0xFFFF), int(r[2] >> 16), f3); break;
            case 4: std::fprintf(stderr, "[gs-dbg gpu]   shade=%08x texel=%08x\n", r[1], r[2]); break;
            case 5: std::fprintf(stderr, "[gs-dbg gpu]   fb=%08x -> %08x z=%08x\n", r[1], r[2], r[3]); break;
            case 6: std::fprintf(stderr, "[gs-dbg gpu] pixel src=%08x z=%08x fog=%u\n", r[1], r[2], r[3]); break;
            case 7: std::fprintf(stderr, "[gs-dbg gpu]   quad raw=%x %x %x %x rgba=%08x %08x", r[1] & 0xFF, (r[1] >> 8) & 0xFF, (r[1] >> 16) & 0xFF, r[1] >> 24, r[2], r[3]); break;
            case 8: std::fprintf(stderr, " %08x %08x\n", r[1], r[2]); break;
            }
        }
        d[0] = 0;
    }
    const PageSet written = m_batchWritten | merged;
    if (m_ref)
    {
        m_verifyPrims = m_batchPrims;
        for (GpuPrim &prim : m_verifyPrims)
            prim.state -= stateBase; // indices into m_verifyStates
        m_verifyStates = m_batchStates;
    }

    m_batchPrims.clear();
    m_batchStates.clear();
    m_batchCluts.clear();
    m_batchClutLoads.clear();
    m_batchClutRead.reset();
    m_binPairs.clear();
    m_batchWritten.reset();
    m_batchRead.reset();
    m_batchSnapshot.reset();
    m_batchDrawn = Rect{4096, 4096, -1, -1};
    m_haveLastClut = false;
    m_epoch = 0u;
    m_versions.clear();
    m_stagedVersionCopies.clear();
    m_versionedPages.reset();
    m_primTexture.clear();
    m_gpuVersionCopies.clear(); // recorded above

    if (m_ref)
        verifyBatch(written);
}

void GSVulkanBackend::download(const PageSet &pages)
{
    const PageSet need = pages & m_gpuDirty;
    if (need.none())
        return;
    if ((need & m_mergePages).any())
        flushMerges(); // the pages hold uploads still to be merged
    Slot &slot = openSlot();
    fullBarrier(slot.cmd);
    recordPageCopies(slot.cmd, m_vram.buffer, m_shadow.buffer, need);
    hostBarrier(slot.cmd);
    submitOpen();
    waitAll(); // the copy began after everything before it (full barrier), so this is all the waiting
    m_gpuDirty &= ~need;
    ++m_downloads;
}

void GSVulkanBackend::recordGpuVersionCopies(VkCommandBuffer cmd)
{
    if (m_gpuVersionCopies.empty())
        return;
    replicateToLayers(m_gpuVersionCopies, true);
    vkCmdCopyBuffer(cmd, m_vram.buffer, m_vram.buffer, static_cast<uint32_t>(m_gpuVersionCopies.size()), m_gpuVersionCopies.data());
    m_gpuVersionCopies.clear();
}

void GSVulkanBackend::recordStagedVersions(Slot &slot)
{
    if (m_stagedVersionCopies.empty())
        return;
    // Into the version area, which the slot's earlier segments may still read.
    fullBarrier(slot.cmd);
    replicateToLayers(m_stagedVersionCopies, false);
    vkCmdCopyBuffer(slot.cmd, slot.staging.buffer, m_vram.buffer, static_cast<uint32_t>(m_stagedVersionCopies.size()), m_stagedVersionCopies.data());
    fullBarrier(slot.cmd);
    m_stagedVersionCopies.clear();
}

void GSVulkanBackend::flushMerges()
{
    Slot *slot = &openSlot();
    if (slot->mergesUsed + m_mergePages.count() > kSlotMerges)
    {
        submitOpen();
        slot = &openSlot();
    }
    fullBarrier(slot->cmd);
    applyMerges(*slot);
    fullBarrier(slot->cmd);
}

void GSVulkanBackend::applyMerges(Slot &slot)
{
    const uint32_t count = static_cast<uint32_t>(m_mergePages.count());
    if (count == 0u)
        return;
    if (!m_gpuVersionCopies.empty())
    {
        // Versions taken before these uploads: copy them before the merge changes the pages.
        recordGpuVersionCopies(slot.cmd);
        fullBarrier(slot.cmd);
    }
    const uint32_t base = slot.mergesUsed;
    auto *out = static_cast<uint32_t *>(slot.merges.mapped) + static_cast<size_t>(base) * kMergeWords;
    constexpr size_t kBlockBytes = kPageSize / 32u;
    for (size_t page = m_mergePages._Find_first(); page < kPageCount; page = m_mergePages._Find_next(page))
    {
        // Only the 256-byte blocks the uploads wrote (most write a few): header word 1 lists them,
        // the others are left unwritten in the record (slot buffers are write-only BAR memory).
        const uint8_t *mask = m_maskMemory.data() + page * kPageSize;
        uint32_t blocks = 0u;
        for (uint32_t b = 0; b < 32u; ++b)
        {
            uint64_t any = 0;
            const uint8_t *m = mask + b * kBlockBytes;
            for (size_t i = 0; i < kBlockBytes; i += 8u)
            {
                uint64_t w;
                std::memcpy(&w, m + i, 8u);
                any |= w;
            }
            if (any != 0u)
                blocks |= 1u << b;
        }
        const uint32_t header[4] = {static_cast<uint32_t>(page), blocks, 0u, 0u};
        std::memcpy(out, header, sizeof(header));
        for (uint32_t todo = blocks; todo != 0u; todo &= todo - 1u)
        {
            const uint32_t b = static_cast<uint32_t>(__builtin_ctz(todo));
            std::memcpy(out + 4 + b * (kBlockBytes / 4u), m_shadowBytes + page * kPageSize + b * kBlockBytes, kBlockBytes);
            std::memcpy(out + 4 + 2048 + b * (kBlockBytes / 4u), mask + b * kBlockBytes, kBlockBytes);
        }
        out += kMergeWords;
    }
    const uint32_t push[6] = {base, count, 0u, 0u, 2u, m_scale};
    vkCmdBindPipeline(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_clutPipeline);
    vkCmdPushConstants(slot.cmd, m_pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    vkCmdDispatch(slot.cmd, count, m_layers, 1); // into every layer
    vkCmdBindPipeline(slot.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m_pipeline);
    slot.mergesUsed += count;
    m_mergedPages += count;
    m_mergePages.reset();
}

void GSVulkanBackend::cpuAccess(const PageSet &read, const PageSet &write, Access who, const PageSet &merged)
{
    const PageSet touched = read | write;
    // Snapshot pages count as sampled: a segment's uploads land before its snapshot copies.
    if ((touched & m_batchWritten).any() || (write & (m_batchRead | m_batchSnapshot | m_batchClutRead)).any())
    {
        auto &cuts = m_cuts[static_cast<size_t>(who)];
        if ((read & m_batchWritten).any())
            ++cuts[0];
        else if ((write & m_batchWritten).any())
            ++cuts[1];
        else
            ++cuts[2];
        flushGpu(FlushReason::CpuAccess);
    }
    download(touched & ~merged);
}

// Each primitive that samples versioned pages gets its list in m_versionLists (m_primVersionList[i]):
// for every such page, the first version with epochEnd >= the primitive's epoch (pages with none are
// read from local memory and left out; a primitive with none reads no versions). Consecutive
// primitives with the same epoch and versioned pages share a list. With search (or for a primitive
// with too many entries) the list asks the shader to search the table by epoch instead (2 words per
// list, so a segment's lists always fit in kMaxSegmentListWords). Returns whether any list does.
bool GSVulkanBackend::resolveVersionLists(bool search)
{
    const uint32_t *pageInfo = m_versionScratch.data();
    const uint32_t *entries = pageInfo + 2u * kPageCount;
    m_versionLists.clear();
    m_primVersionList.assign(m_batchPrims.size(), ~0u);
    bool searched = false;
    uint32_t lastEpoch = 0u, lastList = ~0u;
    PageSet lastPages;
    const size_t prims = std::min(m_batchPrims.size(), m_primTexture.size());
    for (size_t i = 0; i < prims; ++i)
    {
        const PageSet pages = m_primTexture[i] & m_versionedPages;
        if (pages.none())
            continue;
        const uint32_t epoch = m_batchPrims[i].epoch;
        if (epoch != lastEpoch || pages != lastPages)
        {
            lastEpoch = epoch;
            lastPages = pages;
            lastList = static_cast<uint32_t>(m_versionLists.size());
            m_versionLists.push_back(0u);
            if (!search)
                for (size_t page = pages._Find_first(); page < kPageCount; page = pages._Find_next(page))
                {
                    // Versions of a page are in epoch order: binary search for the first one still valid.
                    uint32_t lo = pageInfo[page * 2u], hi = lo + pageInfo[page * 2u + 1u];
                    while (lo < hi)
                    {
                        const uint32_t mid = (lo + hi) / 2u;
                        if (entries[mid * 2u] >= epoch)
                            hi = mid;
                        else
                            lo = mid + 1u;
                    }
                    if (lo < pageInfo[page * 2u] + pageInfo[page * 2u + 1u])
                        m_versionLists.push_back(static_cast<uint32_t>(page) | (entries[lo * 2u + 1u] << 16u));
                }
            const uint32_t count = static_cast<uint32_t>(m_versionLists.size()) - lastList - 1u;
            if (search || count > kMaxVersionListEntries)
            {
                m_versionLists.resize(lastList);
                m_versionLists.push_back(kVersionSearch);
                m_versionLists.push_back(epoch);
                searched = true;
            }
            else if (count == 0u)
            {
                m_versionLists.resize(lastList); // reads local memory only
                lastList = ~0u;
            }
            else
                m_versionLists[lastList] = count;
        }
        m_primVersionList[i] = lastList;
    }
    return searched;
}

void GSVulkanBackend::versionSampledPages(const PageSet &write)
{
    const PageSet sampled = write & (m_batchRead | m_batchClutRead);
    if (sampled.none())
        return;
    // Uploads into pages the batch draws, or that a feedback primitive samples, still cut it.
    if ((write & (m_batchWritten | m_batchSnapshot)).any() || m_versions.size() + sampled.count() > kVersionSlots)
        return;
    // The batch does not draw these pages, so what its primitives so far sample is the page as it is
    // now: the shadow's copy, or for pages the GPU owns, local memory once earlier uploads are merged.
    if ((sampled & m_mergePages).any())
        flushMerges();
    for (size_t page = sampled._Find_first(); page < kPageCount; page = sampled._Find_next(page))
    {
        const uint32_t v = static_cast<uint32_t>(m_versions.size());
        // Hi-res pages the CPU has not written since: the GPU's copy holds every layer's pixels.
        if (m_gpuDirty.test(page) || (m_layers > 1u && m_hiresPages.test(page) && !m_cpuDirty.test(page)))
        {
            m_versions.push_back({static_cast<uint32_t>(page), m_epoch, kGpuVersion});
            m_gpuVersionCopies.push_back({static_cast<VkDeviceSize>(page) * kPageSize, kMemorySize + static_cast<VkDeviceSize>(v) * kPageSize, kPageSize});
        }
        else
        {
            Slot *slot = &openSlot();
            if (slot->stagingPagesUsed + 1u > kSlotStagingPages)
            {
                submitOpen(); // records the versions staged so far
                slot = &openSlot();
            }
            const VkDeviceSize src = static_cast<VkDeviceSize>(slot->stagingPagesUsed) * kPageSize;
            std::memcpy(static_cast<uint8_t *>(slot->staging.mapped) + src, m_shadowBytes + page * kPageSize, kPageSize);
            ++slot->stagingPagesUsed;
            m_stagedVersionCopies.push_back({src, kMemorySize + static_cast<VkDeviceSize>(v) * kPageSize, kPageSize});
            m_versions.push_back({static_cast<uint32_t>(page), m_epoch, kCpuVersion});
        }
    }
    m_versionedPages |= sampled;
    m_batchRead &= ~sampled; // the primitives (and CLUT loads) so far read the versions; the pages are free to change
    m_batchClutRead &= ~sampled;
    ++m_epoch;
    ++m_versionedUploads;
    m_versionPages += sampled.count();
}

void GSVulkanBackend::markCpuWrite(const PageSet &write)
{
    clearHires(write); // uploaded whole to every layer at the next segment
    m_cpuDirty |= write;
    m_gpuDirty &= ~write;
}

void GSVulkanBackend::verifyBatch(const PageSet &written)
{
    m_ref->Flush();
    download(written);
    ++m_verifyBatches;
    uint32_t badPages = 0, badWords = 0;
    std::string detail;
    for (uint32_t page = 0; page < kPageCount; ++page)
    {
        if (!written.test(page))
            continue;
        const uint32_t *gpu = reinterpret_cast<const uint32_t *>(m_shadowBytes + page * kPageSize);
        const uint32_t *cpu = reinterpret_cast<const uint32_t *>(m_refMemory.data() + page * kPageSize);
        if (std::memcmp(gpu, cpu, kPageSize) == 0)
            continue;
        ++badPages;
        for (uint32_t w = 0; w < kPageSize / 4u; ++w)
            if (gpu[w] != cpu[w])
            {
                if (badWords == 0u && m_verifyMismatches < 40u)
                    explainMismatch(page * kPageSize + w * 4u);
                if (badWords < 4u)
                {
                    char buf[96];
                    std::snprintf(buf, sizeof(buf), " @0x%06x gpu=%08x cpu=%08x", page * kPageSize + w * 4u, gpu[w], cpu[w]);
                    detail += buf;
                }
                ++badWords;
            }
    }
    if (badPages == 0u)
        return;
    ++m_verifyMismatches;
    for (uint32_t page = 0; page < kPageCount; ++page)
        if (written.test(page) &&
            std::memcmp(m_shadowBytes + page * kPageSize, m_refMemory.data() + page * kPageSize, kPageSize) != 0)
        {
            ++m_mismatchSites[(m_batchFpsm << 24) | page];
            break;
        }
    if (m_verifyMismatches <= 40u)
        std::cerr << "[gs-vk verify] batch " << m_verifyBatches << ": " << badWords << " words differ in " << badPages
                  << " pages, frame psm=0x" << std::hex << m_batchFpsm << std::dec << detail << std::endl;
    // Resynchronise so one difference is not reported again by every later batch.
    std::memcpy(m_shadowBytes, m_refMemory.data(), kMemorySize);
    m_cpuDirty = allPages();
    m_gpuDirty.reset();
}

void GSVulkanBackend::explainMismatch(uint32_t byteAddress)
{
    // Which pixel of the batch's frame buffer is this word, and which primitives covered it?
    if (m_verifyStates.empty())
        return;
    const GpuState &s0 = m_verifyStates.front();
    auto offsetFn = GSMem::TargetPixelOffset(s0.fpsm);
    auto depthFn = GSMem::TargetPixelOffset(s0.zpsm);
    int px = -1, py = -1;
    bool depth = false;
    for (int y = 0; y < 1024 && px < 0; ++y)
        for (int x = 0; x < static_cast<int>(s0.fbw * 64u) && px < 0; ++x)
        {
            if (offsetFn && (offsetFn(s0.fbp, s0.fbw, x, y) & ~3u) == byteAddress)
                px = x, py = y;
            else if (depthFn && (depthFn(s0.zbp, s0.fbw, x, y) & ~3u) == byteAddress)
                px = x, py = y, depth = true;
        }
    if (px < 0)
    {
        std::cerr << "[gs-vk verify]   0x" << std::hex << byteAddress << std::dec << " is not a pixel of this batch's targets" << std::endl;
        return;
    }
    std::cerr << "[gs-vk verify]   pixel (" << px << "," << py << ")" << (depth ? " depth" : " colour") << ", covered by:";
    int shown = 0;
    for (size_t i = 0; i < m_verifyPrims.size(); ++i)
    {
        const GpuPrim &p = m_verifyPrims[i];
        if (px < p.minX || px > p.maxX || py < p.minY || py > p.maxY)
            continue;
        if (p.kind == 0u)
        {
            const float fpx = static_cast<float>(px) + 0.5f, fpy = static_cast<float>(py) + 0.5f;
            const float w0 = (((p.fy1 - p.fy2) * (fpx - p.fx2) + (p.fx2 - p.fx1) * (fpy - p.fy2)) * p.winding) * p.invAbsDenom;
            const float w1 = (((p.fy2 - p.fy0) * (fpx - p.fx2) + (p.fx0 - p.fx2) * (fpy - p.fy2)) * p.winding) * p.invAbsDenom;
            const float w2 = 1.0f - w0 - w1;
            if (w0 < -1.0e-4f || w1 < -1.0e-4f || w2 < -1.0e-4f)
                continue;
        }
        const GpuState &st = m_verifyStates[p.state];
        if (shown == 0 && p.kind == 0u)
        {
            const float denom = (p.fy1 - p.fy2) * (p.fx0 - p.fx2) + (p.fx2 - p.fx1) * (p.fy0 - p.fy2);
            std::fprintf(stderr, "\n[gs-vk verify]   tri #%zu fx=%a %a %a fy=%a %a %a winding=%a inv=%a (recomputed denom=%a inv=%a)\n", i, p.fx0,
                         p.fx1, p.fx2, p.fy0, p.fy1, p.fy2, p.winding, p.invAbsDenom, denom, 1.0f / std::fabs(denom));
        }
        if (shown++ < 6)
            std::cerr << " #" << i << "{" << (p.kind ? "sprite" : "tri") << ((st.flags & F_TME) ? " tex" : "")
                      << ((st.flags & F_LINEAR) ? " linear" : "") << ((st.flags & F_FST) ? " fst" : "")
                      << ((st.flags & F_IIP) ? " gouraud" : "") << ((st.flags & F_FGE) ? " fog" : "")
                      << ((st.flags & F_ABE) ? " blend=" : "") << ((st.flags & F_ABE) ? std::to_string(st.alpha) : std::string())
                      << " tpsm=" << st.tpsm << " tfx=" << st.tfx << " tcc=" << st.tcc << " test=0x" << std::hex << st.test << std::dec
                      << " clut=" << (st.clut != 0xFFFFFFFFu) << "}";
    }
    std::cerr << " (" << shown << " primitives)" << std::endl;
}

void GSVulkanBackend::reportStats()
{
    std::cerr << "[gs-vk] presents=" << m_presents << " gpuPrims=" << m_gpuPrims << " cpuPrims=" << m_cpuPrims
              << " batches=" << m_gpuBatches << " submits=" << m_submits << " downloads=" << m_downloads << " slotWaits=" << m_slotWaits << " flushes[target,texture,capacity,cpu,explicit,hazard,clut]="
              << m_flushes[0] << "," << m_flushes[1] << "," << m_flushes[2] << "," << m_flushes[3] << "," << m_flushes[4] << "," << m_flushes[5]
              << "," << m_flushes[6] << " gpuClutLoads=" << m_gpuClutLoads << " cpuClutSyncs=" << m_cpuClutSyncs
              << " mergeUploads=" << m_mergeUploads << " mergedPages=" << m_mergedPages
              << " uploadChunks=" << m_uploadChunks << " skippedChunks=" << m_skippedChunks << " skippedBytes=" << m_skippedBytes
              << " rescued[target,feedback]=" << m_rescued[0] << "," << m_rescued[1] << " texFastPrims=" << m_texFastPrims << " snapshotPrims=" << m_snapshotPrims
              << " snapshotPages=" << m_snapshotPages << " pixelPrimitives=" << m_pixelPrimitives << " pixels=" << m_pixelsQueued << " versionedUploads=" << m_versionedUploads << " versionPages=" << m_versionPages;
    for (size_t i = 1; i < static_cast<size_t>(Fallback::Count); ++i)
        if (m_fallbacks[i] != 0u)
            std::cerr << " " << fallbackName(i) << "=" << m_fallbacks[i];
    if (m_layers > 1u)
        std::cerr << " scale=" << m_scale << " hiresPages=" << m_hiresPages.count() << " hiresLost=" << m_hiresLost
                  << " hiresCleared=" << m_hiresCleared << " hiresPrims=" << m_hiresPrims;
    if (m_ref)
        std::cerr << " verified=" << m_verifyBatches << " mismatched=" << m_verifyMismatches;
    std::cerr << std::endl;
    if (m_ref && !m_mismatchSites.empty())
    {
        std::cerr << "[gs-vk verify] mismatch sites (psm:first page=batches):";
        for (const auto &[key, count] : m_mismatchSites)
            std::cerr << " 0x" << std::hex << (key >> 24) << ":0x" << (key & 0xFFFFFFu) << std::dec << "=" << count;
        std::cerr << std::endl;
    }
    {
        static const char *who[] = {"clut", "transfer-setup", "upload", "clear", "cpu-prim", "present", "other"};
        std::cerr << "[gs-vk] cpu cuts [reads-drawn,writes-drawn,writes-sampled]:";
        for (size_t i = 0; i < static_cast<size_t>(Access::Count); ++i)
            if (m_cuts[i][0] + m_cuts[i][1] + m_cuts[i][2] != 0u)
                std::cerr << " " << who[i] << "=" << m_cuts[i][0] << "," << m_cuts[i][1] << "," << m_cuts[i][2];
        std::cerr << std::endl;
    }
    if (m_gpuTiming)
    {
        const auto now = std::chrono::steady_clock::now();
        const double wallMs = std::chrono::duration<double, std::milli>(now - m_gpuTimeSince).count();
        const GpuTime &g = m_gpuTime;
        const double segs = static_cast<double>(std::max<uint64_t>(g.segments, 1u));
        std::fprintf(stderr,
                     "[gs-vk gputime] wall=%.0fms busy=%.0fms (%.0f%%) idle-between-submits=%.0fms | segments=%llu prep=%.0fms dispatch=%.0fms"
                     " | per segment: prep=%.1fus dispatch=%.1fus | submits=%llu untimed=%llu\n",
                     wallMs, g.busyNs / 1e6, wallMs > 0 ? 100.0 * g.busyNs / 1e6 / wallMs : 0.0, g.idleNs / 1e6,
                     static_cast<unsigned long long>(g.segments), g.prepNs / 1e6, g.dispatchNs / 1e6, g.prepNs / 1e3 / segs,
                     g.dispatchNs / 1e3 / segs, static_cast<unsigned long long>(g.submits), static_cast<unsigned long long>(g.untimed));
        std::fprintf(stderr, "[gs-vk gputime] slots: busy=%.0fms (%.0f%%) idle=%.0fms\n", g.slotBusyNs / 1e6,
                     wallMs > 0 ? 100.0 * g.slotBusyNs / 1e6 / wallMs : 0.0, g.slotIdleNs / 1e6);
        static const char *names[6] = {"1", "2-4", "5-16", "17-64", "65-256", "257+"};
        for (int b = 0; b < 6; ++b)
            if (g.bucketSegments[b] != 0u)
                std::fprintf(stderr, "[gs-vk gputime]   tiles %-6s segments=%-8llu dispatch=%6.0fms (%4.1f%%) avg=%6.1fus pairs/segment=%.0f ns/pair=%.0f"
                                     " busiest-tile=%.0f ns/busiest-pair=%.0f\n",
                             names[b], static_cast<unsigned long long>(g.bucketSegments[b]), g.bucketNs[b] / 1e6,
                             100.0 * g.bucketNs[b] / std::max(g.dispatchNs, 1.0), g.bucketNs[b] / 1e3 / g.bucketSegments[b],
                             static_cast<double>(g.bucketPairs[b]) / g.bucketSegments[b],
                             g.bucketPairs[b] ? g.bucketNs[b] / g.bucketPairs[b] : 0.0,
                             static_cast<double>(g.bucketMaxTile[b]) / g.bucketSegments[b],
                             g.bucketMaxTile[b] ? g.bucketNs[b] / g.bucketMaxTile[b] : 0.0);
        m_gpuTime = {};
        m_gpuTimeSince = now;
    }
}

// --- everything else runs on the CPU backend --------------------------------------------------------

void GSVulkanBackend::Initialize(uint8_t *vram, uint32_t vramSize)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    flushGpu();
    submitOpen();
    waitAll();
    m_batchPrims.clear();
    m_batchStates.clear();
    m_batchCluts.clear();
    m_batchClutLoads.clear();
    m_batchClutRead.reset();
    m_binPairs.clear();
    m_batchWritten.reset();
    m_batchRead.reset();
    m_batchSnapshot.reset();
    m_epoch = 0u;
    m_versions.clear();
    m_stagedVersionCopies.clear();
    m_gpuVersionCopies.clear();
    m_versionedPages.reset();
    m_primTexture.clear();
    m_cpu.Initialize(m_shadowBytes, kMemorySize);
    if (vram && vramSize >= kMemorySize)
        std::memcpy(m_shadowBytes, vram, kMemorySize);
    m_cpuDirty = allPages();
    m_gpuDirty.reset();
    m_hiresPages.reset();
    m_hiresBlocks.fill(0u);
    m_mergePages.reset();
    m_transferMerges = false;
    std::fill(m_blockToken.begin(), m_blockToken.end(), 0u);
    m_tokenPages.reset();
    m_uploadRecords.clear();
    m_uploadRecord = nullptr;
    if (m_ref)
    {
        std::memcpy(m_refMemory.data(), m_shadowBytes, kMemorySize);
        m_ref->Initialize(m_refMemory.data(), kMemorySize);
    }
}

void GSVulkanBackend::Reset()
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    flushGpu();
    m_cpu.Reset();
    if (m_ref)
        m_ref->Reset();
    // GSCpuBackend::Reset clears the CLUT and its CBP registers.
    m_clutCbp[0] = m_clutCbp[1] = 0u;
    m_cpuClutStale = false;
    Slot &slot = openSlot();
    fullBarrier(slot.cmd);
    vkCmdFillBuffer(slot.cmd, m_clutCurrent.buffer, 0, VK_WHOLE_SIZE, 0u);
}

void GSVulkanBackend::LoadClut(const GSTex0Reg &tex0, const GSTexClutReg &texclut)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (m_ref)
        m_ref->LoadClut(tex0, texclut);
    // CSM1 reads a 16x16 block of entries; CSM2 a row of up to 256 entries at (COU*16, COV).
    PageSet read;
    if (tex0.csm == 0u)
        read = pagesForRect(tex0.cpsm, tex0.cbp, 1u, 0, 0, 15, 15);
    else
        read = pagesForRect(tex0.cpsm, tex0.cbp, std::max<uint32_t>(texclut.cbw, 1u), texclut.cou * 16, texclut.cov,
                            texclut.cou * 16 + 255, texclut.cov);
    if (!m_gpuClut)
    {
        cpuAccess(read, {}, Access::Clut);
        m_cpu.LoadClut(tex0, texclut);
        return;
    }

    // Whether the load happens, as GSCpuBackend::LoadClutNow decides it (CLD and the CBP0/1 registers).
    if (!isIndexed(tex0.psm))
        return;
    switch (tex0.cld)
    {
    case 1u: break;
    case 2u: m_clutCbp[0] = tex0.cbp; break;
    case 3u: m_clutCbp[1] = tex0.cbp; break;
    case 4u:
        if (m_clutCbp[0] == tex0.cbp)
            return;
        m_clutCbp[0] = tex0.cbp;
        break;
    case 5u:
        if (m_clutCbp[1] == tex0.cbp)
            return;
        m_clutCbp[1] = tex0.cbp;
        break;
    default: return;
    }
    const bool sixteenBit = tex0.cpsm == GS_PSM_CT16 || tex0.cpsm == GS_PSM_CT16S;
    const bool thirtyTwoBit = tex0.cpsm == GS_PSM_CT32 || tex0.cpsm == GS_PSM_CT24;
    if (!sixteenBit && !thirtyTwoBit)
        return;

    // The load runs on the GPU before the segment's primitives draw: it must not read what they draw.
    if ((read & m_batchWritten).any())
        flushGpu(FlushReason::Clut);
    else if (m_batchClutLoads.size() / 8u >= kMaxClutLoads)
        flushGpu(FlushReason::Capacity);
    const bool fourBit = tex0.psm == GS_PSM_T4 || tex0.psm == GS_PSM_T4HL || tex0.psm == GS_PSM_T4HH;
    const uint32_t sourceWidth = tex0.csm == 0u ? 1u : std::max<uint32_t>(texclut.cbw, 1u);
    const uint32_t record[8] = {tex0.cpsm, tex0.cbp, sourceWidth, (static_cast<uint32_t>(texclut.cou) & 0xFFu) | (static_cast<uint32_t>(texclut.cov) << 8u),
                                static_cast<uint32_t>(tex0.csm) | (fourBit ? 0x100u : 0u), tex0.csa, m_epoch, 0u};
    m_batchClutLoads.insert(m_batchClutLoads.end(), record, record + 8);
    m_batchClutRead |= read;
    m_cpuClutStale = true;
    ++m_gpuClutLoads;
}

void GSVulkanBackend::syncCpuClut()
{
    // m_cpu draws with its own CLUT: bring it up to date with the GPU's (rare: CPU-drawn indexed primitives).
    flushGpu(FlushReason::CpuAccess);
    submitOpen();
    waitAll();
    const uint32_t *words = static_cast<const uint32_t *>(m_clutCurrent.mapped);
    uint16_t entries[512];
    for (uint32_t i = 0; i < 256u; ++i)
    {
        entries[i] = static_cast<uint16_t>(words[i] & 0xFFFFu);
        entries[i + 256u] = static_cast<uint16_t>(words[i] >> 16u);
    }
    m_cpu.SetClut(entries);
    m_cpuClutStale = false;
    ++m_cpuClutSyncs;
}

void GSVulkanBackend::BeginTransfer(const GSTransferCommand &command)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    m_transfer = command;
    m_transferUnscaled = false;
    if (command.direction == 1u)
        cpuAccess(transferReadPages(), {}, Access::TransferSetup);
    else if (command.direction == 2u)
        cpuAccess(transferReadPages(), transferWritePages(), Access::TransferSetup);
    m_cpu.BeginTransfer(command);
    if (command.direction == 2u)
    {
        markCpuWrite(transferWritePages());
        unstamp(transferWritePages());
    }
    beginUploadRecord(command);
    m_transferMerges = m_mask && command.direction == 0u && (transferWritePages() & (m_gpuDirty | m_batchWritten | m_hiresPages)).any();
    if (m_transferMerges)
        m_mask->BeginTransfer(command);
    if (m_ref)
        m_ref->BeginTransfer(command);
}

namespace
{
    // 64-bit hash of an upload chunk, four independent lanes so it runs near memory speed.
    uint64_t hashChunk(const uint8_t *data, uint32_t size)
    {
        constexpr uint64_t kMul = 0x9E3779B97F4A7C15ull;
        uint64_t h[4] = {size * kMul, 0x243F6A8885A308D3ull, 0x13198A2E03707344ull, 0xA4093822299F31D0ull};
        uint32_t i = 0u;
        for (; i + 32u <= size; i += 32u)
            for (int lane = 0; lane < 4; ++lane)
            {
                uint64_t w;
                std::memcpy(&w, data + i + lane * 8u, 8u);
                h[lane] = (h[lane] ^ w) * kMul;
                h[lane] ^= h[lane] >> 29;
            }
        uint64_t tail = 0u;
        for (; i < size; ++i)
        {
            tail = (tail ^ data[i]) * kMul;
            tail ^= tail >> 29;
        }
        uint64_t r = (h[0] ^ tail) * kMul;
        for (int lane = 1; lane < 4; ++lane)
            r = (r ^ h[lane] ^ (h[lane] >> 31)) * kMul;
        return r ^ (r >> 32);
    }
}

void GSVulkanBackend::unstampPages(const PageSet &pages)
{
    const PageSet hit = pages & m_tokenPages;
    for (size_t page = hit._Find_first(); page < kPageCount; page = hit._Find_next(page))
        std::fill_n(m_blockToken.begin() + page * 32u, 32u, 0u);
    m_tokenPages &= ~pages;
}

void GSVulkanBackend::beginUploadRecord(const GSTransferCommand &command)
{
    m_uploadRecord = nullptr;
    if (!m_uploadSkip || command.direction != 0u)
        return;
    const auto &t = command;
    if (t.trxreg.rrw == 0u || t.trxreg.rrh == 0u)
        return;
    const uint32_t bw = std::max<uint32_t>(t.bitbltbuf.dbw, 1u);
    const Rect rect{static_cast<int>(t.trxpos.dsax), static_cast<int>(t.trxpos.dsay), static_cast<int>(t.trxpos.dsax + t.trxreg.rrw) - 1,
                    static_cast<int>(t.trxpos.dsay + t.trxreg.rrh) - 1};
    m_uploadBlocks.clear();
    const uint32_t blockMask = static_cast<uint32_t>(m_blockToken.size()) - 1u;
    if (!forEachBlockInRect(t.bitbltbuf.dpsm, t.bitbltbuf.dbp, bw, rect, [&](uint32_t b) { m_uploadBlocks.push_back(b & blockMask); }, true))
    {
        unstamp(transferWritePages()); // a format without a block table: untracked write
        return;
    }
    if (m_uploadRecords.size() > (1u << 16))
        m_uploadRecords.clear(); // stamps stay but name no record any more
    const UploadKey key{static_cast<uint64_t>(t.bitbltbuf.dpsm) | static_cast<uint64_t>(t.bitbltbuf.dbp) << 8 | static_cast<uint64_t>(bw) << 24 |
                            static_cast<uint64_t>(t.trxpos.dsax) << 32 | static_cast<uint64_t>(t.trxpos.dsay) << 48,
                        static_cast<uint64_t>(t.trxreg.rrw) | static_cast<uint64_t>(t.trxreg.rrh) << 32};
    UploadRecord &record = m_uploadRecords[key];
    bool resident = record.token != 0u;
    for (uint32_t b : m_uploadBlocks)
        if (m_blockToken[b] != record.token)
        {
            resident = false;
            break;
        }
    m_uploadPrev.clear();
    if (resident)
        m_uploadPrev.swap(record.chunks);
    m_uploadNext = resident ? 0u : ~size_t{0};
    record.chunks.clear();
    record.token = ++m_nextToken;
    for (uint32_t b : m_uploadBlocks)
    {
        m_blockToken[b] = record.token;
        m_tokenPages.set(b / 32u);
    }
    m_uploadRecord = &record;
}

bool GSVulkanBackend::skipUploadChunk(const uint8_t *data, uint32_t sizeBytes)
{
    if (!data || sizeBytes == 0u || m_transfer.direction != 0u)
        return false;
    const uint64_t h = hashChunk(data, sizeBytes);
    m_uploadRecord->chunks.push_back(h);
    ++m_uploadChunks;
    if (m_uploadNext < m_uploadPrev.size() && m_uploadPrev[m_uploadNext] == h)
    {
        ++m_uploadNext;
        ++m_skippedChunks;
        m_skippedBytes += sizeBytes;
        return true;
    }
    m_uploadNext = ~size_t{0};
    return false;
}

void GSVulkanBackend::UploadImage(const uint8_t *data, uint32_t sizeBytes)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (m_uploadRecord && skipUploadChunk(data, sizeBytes))
    {
        m_cpu.SkipImage(data, sizeBytes);
        if (m_transferMerges)
            m_mask->SkipImage(data, sizeBytes);
        if (m_ref)
            m_ref->UploadImage(data, sizeBytes);
        return;
    }
    const PageSet write = m_transfer.direction == 0u ? transferWritePages() : PageSet{};
    if (m_gpuVersioning)
        versionSampledPages(write);
    // Pages the GPU owns (or is about to: the batch draws them, and the access below cuts it) are
    // merged on the GPU rather than downloaded; so are upscaled pages, whose other layers an upload
    // of the whole page would overwrite with the 1x pixels.
    const PageSet merge = m_transferMerges ? (write & (m_gpuDirty | m_batchWritten | m_hiresPages)) : PageSet{};
    cpuAccess({}, write, Access::Upload, merge);
    m_cpu.UploadImage(data, sizeBytes);
    if (!m_transferUnscaled && (write & m_hiresPages).any())
    {
        // What the transfer writes is the same in every layer once merged (the batch that drew
        // there was cut above): those blocks are no longer upscaled.
        const auto &t = m_transfer;
        const Rect rect{static_cast<int>(t.trxpos.dsax), static_cast<int>(t.trxpos.dsay), static_cast<int>(t.trxpos.dsax + t.trxreg.rrw) - 1,
                        static_cast<int>(t.trxpos.dsay + t.trxreg.rrh) - 1};
        if (forEachBlockInRect(t.bitbltbuf.dpsm, t.bitbltbuf.dbp, std::max<uint32_t>(t.bitbltbuf.dbw, 1u), rect,
                               [&](uint32_t b) { m_hiresBlocks[b / 32u] &= ~(1u << (b % 32u)); }))
            for (size_t page = write._Find_first(); page < kPageCount; page = write._Find_next(page))
                if (m_hiresBlocks[page] == 0u && m_hiresPages.test(page))
                {
                    m_hiresPages.reset(page);
                    ++m_hiresCleared;
                }
        m_transferUnscaled = true;
    }
    if (m_transferMerges)
    {
        const PageSet fresh = merge & ~m_mergePages;
        for (size_t page = fresh._Find_first(); page < kPageCount; page = fresh._Find_next(page))
            std::memset(m_maskMemory.data() + page * kPageSize, 0, kPageSize);
        m_mergePages |= merge;
        if (m_ones.size() < sizeBytes)
            m_ones.assign(sizeBytes, 0xFFu);
        m_mask->UploadImage(m_ones.data(), sizeBytes);
        if (merge.any())
            ++m_mergeUploads;
    }
    markCpuWrite(write & ~merge);
    if (m_ref)
        m_ref->UploadImage(data, sizeBytes);
}

void GSVulkanBackend::Flush()
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    flushGpu();
    submitOpen();
    m_cpu.Flush();
    if (m_ref)
        m_ref->Flush();
}

void GSVulkanBackend::TextureFlush()
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    m_cpu.TextureFlush();
    if (m_ref)
        m_ref->TextureFlush();
}

void GSVulkanBackend::Sync(GSSyncReason reason)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    flushGpu();
    m_cpu.Sync(reason);
    if (m_ref)
        m_ref->Sync(reason);
}

PresentationFrame GSVulkanBackend::Present(const GSPresentationRequest &request)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    preparePresent();
    return m_cpu.Present(request);
}

void GSVulkanBackend::ReportStats()
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    reportStats();
}

void GSVulkanBackend::SnapshotForPresent(std::vector<uint8_t> &out, const GSPresentationRequest &request)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    preparePresent();
    out.resize(static_cast<size_t>(kMemorySize) * m_layers);
    std::memcpy(out.data(), m_shadowBytes, kMemorySize);
    if (m_layers == 1u)
        return;
    // Other layers, only where the display conversion reads: the 1x pixels where the layers agree,
    // their own where they were drawn upscaled.
    const PageSet shown = displayPages(request);
    const PageSet hires = m_hiresPages & shown;
    downloadLayers(hires);
    const auto *layers = static_cast<const uint8_t *>(m_layerShadow.mapped);
    for (uint32_t layer = 1; layer < m_layers; ++layer)
    {
        uint8_t *dst = out.data() + static_cast<size_t>(layer) * kMemorySize;
        const uint8_t *src = layers + static_cast<size_t>(layer - 1u) * kMemorySize;
        for (size_t page = shown._Find_first(); page < kPageCount; page = shown._Find_next(page))
            std::memcpy(dst + page * kPageSize, (hires.test(page) ? src : m_shadowBytes) + page * kPageSize, kPageSize);
    }
}

GSVulkanBackend::PageSet GSVulkanBackend::displayPages(const GSPresentationRequest &request)
{
    // What GSCpuBackend::PresentFromLocalMemory can read: each display circuit's rectangle, and the
    // preferred source and context frames it may show instead, at the larger circuit's size.
    uint32_t width = 0, height = 0;
    for (const uint64_t display : {request.display1, request.display2})
    {
        const uint32_t dw = static_cast<uint32_t>((display >> 32) & 0x0FFFu);
        const uint32_t magh = static_cast<uint32_t>((display >> 23) & 0x0Fu);
        width = std::max(width, (dw + 1u) / (magh + 1u));
        height = std::max(height, static_cast<uint32_t>((display >> 44) & 0x07FFu) + 1u);
    }
    width = std::clamp<uint32_t>(width, 64u, 640u);
    height = std::clamp<uint32_t>(height, 64u, 512u);
    PageSet pages;
    auto add = [&](uint32_t fbp, uint32_t fbw, uint32_t psm, uint32_t x, uint32_t y)
    {
        pages |= pagesForRect(psm, fbp * 32u, std::max<uint32_t>(fbw, 1u), static_cast<int>(x), static_cast<int>(y),
                              static_cast<int>(x + width - 1u), static_cast<int>(y + height - 1u));
    };
    for (const uint64_t dispfb : {request.dispfb1, request.dispfb2})
        add(static_cast<uint32_t>(dispfb & 0x1FFu), static_cast<uint32_t>((dispfb >> 9) & 0x3Fu), static_cast<uint32_t>((dispfb >> 15) & 0x1Fu),
            static_cast<uint32_t>((dispfb >> 32) & 0x7FFu), static_cast<uint32_t>((dispfb >> 43) & 0x7FFu));
    if (request.hasPreferredSource)
        add(request.preferredSource.fbp, request.preferredSource.fbw, request.preferredSource.psm, 0u, 0u);
    for (const GSFrameReg &frame : request.contextFrames)
        add(frame.fbp, frame.fbw, frame.psm, 0u, 0u);
    return pages;
}

void GSVulkanBackend::downloadLayers(const PageSet &hires)
{
    // After preparePresent: the batch is flushed and layer 0 is downloaded; merges still pending
    // apply to every layer first.
    if (hires.none())
        return;
    if (m_mergePages.any())
        flushMerges();
    Slot &slot = openSlot();
    fullBarrier(slot.cmd);
    std::vector<VkBufferCopy> regions;
    for (size_t page = hires._Find_first(); page < kPageCount; page = hires._Find_next(page))
        for (uint32_t layer = 1; layer < m_layers; ++layer)
            regions.push_back({layer * m_layerBytes + page * kPageSize, (layer - 1u) * static_cast<VkDeviceSize>(kMemorySize) + page * kPageSize,
                               kPageSize});
    vkCmdCopyBuffer(slot.cmd, m_vram.buffer, m_layerShadow.buffer, static_cast<uint32_t>(regions.size()), regions.data());
    hostBarrier(slot.cmd);
    submitOpen();
    waitAll();
}

bool GSVulkanBackend::InterleaveLayers(std::vector<PresentationFrame> &frames, uint32_t scale, PresentationFrame &out)
{
    // Host frames are kHostFrameWidth x kHostFrameHeight buffers (rows kHostFrameWidth apart, see
    // GSCpuBackend); the upscaled one is the same scaled, so its row stride is kHostFrameWidth * scale.
    constexpr uint32_t kHostFrameWidth = 640u, kHostFrameHeight = 512u;
    if (frames.empty() || frames.size() != static_cast<size_t>(scale) * scale)
        return false;
    const uint32_t w = frames[0].width, h = frames[0].height;
    if (w > kHostFrameWidth || h > kHostFrameHeight)
        return false;
    for (const PresentationFrame &f : frames)
        if (f.width != w || f.height != h || f.pixels.size() < static_cast<size_t>(kHostFrameWidth) * h * 4u)
            return false;
    const uint32_t stride = kHostFrameWidth * scale;
    out.width = w * scale;
    out.height = h * scale;
    out.displayFbp = frames[0].displayFbp;
    out.sourceFbp = frames[0].sourceFbp;
    out.usedPreferred = frames[0].usedPreferred;
    out.pixels.assign(static_cast<size_t>(stride) * kHostFrameHeight * scale * 4u, 0u);
    auto *dst = reinterpret_cast<uint32_t *>(out.pixels.data());
    for (uint32_t j = 0; j < scale; ++j)
        for (uint32_t i = 0; i < scale; ++i)
        {
            const auto *src = reinterpret_cast<const uint32_t *>(frames[j * scale + i].pixels.data());
            for (uint32_t y = 0; y < h; ++y)
            {
                uint32_t *row = dst + static_cast<size_t>(y * scale + j) * stride + i;
                const uint32_t *in = src + static_cast<size_t>(y) * kHostFrameWidth;
                for (uint32_t x = 0; x < w; ++x)
                    row[static_cast<size_t>(x) * scale] = in[x];
            }
        }
    return true;
}

void GSVulkanBackend::preparePresent()
{
    cpuAccess(allPages(), {}, Access::Present);
    if (++m_presents % 600u == 0u)
        reportStats();
    static const bool hashVram = [] { const char *h = std::getenv("PS2X_GS_VRAMHASH"); return h && *h && *h != '0'; }();
    if (hashVram)
    {
        // All of local memory as presented (the shadow is complete after the access above): compare
        // two deterministic runs present by present, e.g. a renderer change against the old path.
        uint64_t hash = 0xcbf29ce484222325ull;
        const auto *words = reinterpret_cast<const uint64_t *>(m_shadowBytes);
        for (size_t i = 0; i < kMemorySize / 8u; ++i)
            hash = (hash ^ words[i]) * 0x100000001b3ull;
        std::fprintf(stderr, "[gs-vramhash] present=%llu hash=%016llx\n", static_cast<unsigned long long>(m_presents),
                     static_cast<unsigned long long>(hash));
        static const long dumpAt = [] { const char *d = std::getenv("PS2X_GS_VRAMDUMP"); return d ? std::atol(d) : -1L; }();
        if (dumpAt >= 0 && m_presents == static_cast<uint64_t>(dumpAt))
            if (FILE *f = std::fopen("gs_vram.bin", "wb"))
            {
                std::fwrite(m_shadowBytes, 1, kMemorySize, f);
                std::fclose(f);
            }
    }
}

bool GSVulkanBackend::ClearFramebuffer(const GSContext &context, uint32_t rgba)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    const PageSet write = pagesForRect(context.frame.psm, GSInternal::framePageBaseToBlock(context.frame.fbp),
                                       std::max<uint32_t>(context.frame.fbw, 1u), context.scissor.x0, context.scissor.y0,
                                       std::max(context.scissor.x0, context.scissor.x1), std::max(context.scissor.y0, context.scissor.y1));
    cpuAccess({}, write, Access::Clear);
    const bool cleared = m_cpu.ClearFramebuffer(context, rgba);
    markCpuWrite(write);
    unstamp(write);
    if (m_ref)
        m_ref->ClearFramebuffer(context, rgba);
    return cleared;
}

uint32_t GSVulkanBackend::ConsumeLocalToHostBytes(uint8_t *dst, uint32_t maxBytes)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    const uint32_t n = m_cpu.ConsumeLocalToHostBytes(dst, maxBytes);
    if (m_ref)
    {
        std::vector<uint8_t> scratch(maxBytes);
        m_ref->ConsumeLocalToHostBytes(scratch.data(), maxBytes);
    }
    return n;
}

uint32_t GSVulkanBackend::ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    auto *self = const_cast<GSVulkanBackend *>(this);
    self->cpuAccess(allPages(), {});
    return m_cpu.ReadVram(psm, base, bw, x, y);
}

void GSVulkanBackend::WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    cpuAccess(allPages(), allPages());
    m_cpu.WriteVram(psm, base, bw, x, y, value);
    markCpuWrite(allPages());
    unstamp(allPages());
    if (m_ref)
        m_ref->WriteVram(psm, base, bw, x, y, value);
}

void GSVulkanBackend::SnapshotVram(std::vector<uint8_t> &out) const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    auto *self = const_cast<GSVulkanBackend *>(this);
    self->cpuAccess(allPages(), {});
    m_cpu.SnapshotVram(out);
}

GSTransferSnapshot GSVulkanBackend::GetTransferSnapshot() const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    return m_cpu.GetTransferSnapshot();
}
