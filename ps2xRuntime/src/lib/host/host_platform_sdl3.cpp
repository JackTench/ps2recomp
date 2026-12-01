// Host platform: SDL3 window and input, Vulkan presentation, ImGui debug UI.
#include "runtime/host/host_platform.h"
#include "runtime/vk/vk_context.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#if defined(PS2X_ENABLE_DEBUG_UI)
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_vulkan.h"
#endif

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

namespace ps2host
{
    namespace
    {
        constexpr uint32_t kFramesInFlight = 2;
        // Largest GS display output shown: 640x512 at the GS renderer's largest internal scale (4).
        constexpr uint32_t kMaxFrameWidth = 2560;
        constexpr uint32_t kMaxFrameHeight = 2048;

        SDL_Scancode scancode(Key key)
        {
            switch (key)
            {
            case KEY_UP: return SDL_SCANCODE_UP;
            case KEY_DOWN: return SDL_SCANCODE_DOWN;
            case KEY_LEFT: return SDL_SCANCODE_LEFT;
            case KEY_RIGHT: return SDL_SCANCODE_RIGHT;
            case KEY_A: return SDL_SCANCODE_A;
            case KEY_C: return SDL_SCANCODE_C;
            case KEY_D: return SDL_SCANCODE_D;
            case KEY_E: return SDL_SCANCODE_E;
            case KEY_Q: return SDL_SCANCODE_Q;
            case KEY_S: return SDL_SCANCODE_S;
            case KEY_V: return SDL_SCANCODE_V;
            case KEY_W: return SDL_SCANCODE_W;
            case KEY_X: return SDL_SCANCODE_X;
            case KEY_Z: return SDL_SCANCODE_Z;
            case KEY_ONE: return SDL_SCANCODE_1;
            case KEY_THREE: return SDL_SCANCODE_3;
            case KEY_ENTER: return SDL_SCANCODE_RETURN;
            case KEY_ESCAPE: return SDL_SCANCODE_ESCAPE;
            case KEY_SPACE: return SDL_SCANCODE_SPACE;
            case KEY_TAB: return SDL_SCANCODE_TAB;
            case KEY_LEFT_SHIFT: return SDL_SCANCODE_LSHIFT;
            case KEY_RIGHT_SHIFT: return SDL_SCANCODE_RSHIFT;
            case KEY_LEFT_CONTROL: return SDL_SCANCODE_LCTRL;
            case KEY_RIGHT_CONTROL: return SDL_SCANCODE_RCTRL;
            case KEY_KP_0: return SDL_SCANCODE_KP_0;
            case KEY_KP_1: return SDL_SCANCODE_KP_1;
            case KEY_F1: return SDL_SCANCODE_F1;
            default: return SDL_SCANCODE_UNKNOWN;
            }
        }

        SDL_GamepadButton sdlButton(GamepadButton b)
        {
            switch (b)
            {
            case GAMEPAD_BUTTON_LEFT_FACE_UP: return SDL_GAMEPAD_BUTTON_DPAD_UP;
            case GAMEPAD_BUTTON_LEFT_FACE_DOWN: return SDL_GAMEPAD_BUTTON_DPAD_DOWN;
            case GAMEPAD_BUTTON_LEFT_FACE_LEFT: return SDL_GAMEPAD_BUTTON_DPAD_LEFT;
            case GAMEPAD_BUTTON_LEFT_FACE_RIGHT: return SDL_GAMEPAD_BUTTON_DPAD_RIGHT;
            case GAMEPAD_BUTTON_RIGHT_FACE_UP: return SDL_GAMEPAD_BUTTON_NORTH;
            case GAMEPAD_BUTTON_RIGHT_FACE_DOWN: return SDL_GAMEPAD_BUTTON_SOUTH;
            case GAMEPAD_BUTTON_RIGHT_FACE_LEFT: return SDL_GAMEPAD_BUTTON_WEST;
            case GAMEPAD_BUTTON_RIGHT_FACE_RIGHT: return SDL_GAMEPAD_BUTTON_EAST;
            case GAMEPAD_BUTTON_LEFT_TRIGGER_1: return SDL_GAMEPAD_BUTTON_LEFT_SHOULDER;
            case GAMEPAD_BUTTON_RIGHT_TRIGGER_1: return SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER;
            case GAMEPAD_BUTTON_LEFT_THUMB: return SDL_GAMEPAD_BUTTON_LEFT_STICK;
            case GAMEPAD_BUTTON_RIGHT_THUMB: return SDL_GAMEPAD_BUTTON_RIGHT_STICK;
            case GAMEPAD_BUTTON_MIDDLE_LEFT: return SDL_GAMEPAD_BUTTON_BACK;
            case GAMEPAD_BUTTON_MIDDLE_RIGHT: return SDL_GAMEPAD_BUTTON_START;
            default: return SDL_GAMEPAD_BUTTON_INVALID; // L2/R2 are analog triggers
            }
        }

        float axisValue(SDL_Gamepad *pad, SDL_GamepadAxis axis)
        {
            return std::clamp(static_cast<float>(SDL_GetGamepadAxis(pad, axis)) / 32767.0f, -1.0f, 1.0f);
        }

        struct Buffer
        {
            VkBuffer buffer = VK_NULL_HANDLE;
            VkDeviceMemory memory = VK_NULL_HANDLE;
            void *mapped = nullptr;
        };

        class Sdl3Platform final : public Platform
        {
        public:
            const char *name() const override { return "SDL3/Vulkan"; }

            bool initialize(const char *title, int width, int height, bool debugUi) override
            {
                if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD))
                    return fail(std::string("SDL_Init: ") + SDL_GetError());
                m_window = SDL_CreateWindow(title, width, height, SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE);
                if (!m_window)
                    return fail(std::string("SDL_CreateWindow: ") + SDL_GetError());

                Uint32 extCount = 0;
                const char *const *exts = SDL_Vulkan_GetInstanceExtensions(&extCount);
                std::vector<const char *> extensions(exts, exts + extCount);
                std::string error;
                if (!m_vk.createInstance(title, extensions, error))
                    return fail(error);
                if (!SDL_Vulkan_CreateSurface(m_window, m_vk.instance, nullptr, &m_surface))
                    return fail(std::string("SDL_Vulkan_CreateSurface: ") + SDL_GetError());
                if (!m_vk.createDevice(m_surface, error))
                    return fail(error);
                if (!createFrameResources() || !createSwapchain())
                    return false;
#if defined(PS2X_ENABLE_DEBUG_UI)
                if (debugUi)
                    m_imgui = initImGui();
#else
                (void)debugUi;
#endif
                pumpEvents();
                return true;
            }

            void shutdown() override
            {
                if (m_vk.device)
                    vkDeviceWaitIdle(m_vk.device);
#if defined(PS2X_ENABLE_DEBUG_UI)
                if (m_imgui)
                {
                    ImGui_ImplVulkan_Shutdown();
                    ImGui_ImplSDL3_Shutdown();
                    ImGui::DestroyContext();
                    m_imgui = false;
                }
#endif
                destroySwapchain();
                if (m_vk.device)
                {
                    for (Frame &f : m_frames)
                    {
                        vkDestroyFence(m_vk.device, f.fence, nullptr);
                        vkDestroySemaphore(m_vk.device, f.acquired, nullptr);
                        destroyBuffer(f.staging);
                    }
                    vkDestroyCommandPool(m_vk.device, m_commandPool, nullptr);
                    vkDestroyImage(m_vk.device, m_frameImage, nullptr);
                    vkFreeMemory(m_vk.device, m_frameMemory, nullptr);
                }
                if (m_surface)
                    vkDestroySurfaceKHR(m_vk.instance, m_surface, nullptr);
                m_surface = VK_NULL_HANDLE;
                m_vk.destroy();
                for (SDL_Gamepad *&pad : m_gamepads)
                    if (pad)
                        SDL_CloseGamepad(pad), pad = nullptr;
                if (m_window)
                    SDL_DestroyWindow(m_window);
                m_window = nullptr;
                SDL_Quit();
            }

            bool pumpEvents() override
            {
                bool open = true;
                SDL_Event e;
                while (SDL_PollEvent(&e))
                {
#if defined(PS2X_ENABLE_DEBUG_UI)
                    if (m_imgui)
                        ImGui_ImplSDL3_ProcessEvent(&e);
#endif
                    switch (e.type)
                    {
                    case SDL_EVENT_QUIT:
                    case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
                        open = false;
                        break;
                    case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
                        m_swapchainDirty = true;
                        break;
                    case SDL_EVENT_GAMEPAD_ADDED:
                        for (SDL_Gamepad *&pad : m_gamepads)
                            if (!pad)
                            {
                                pad = SDL_OpenGamepad(e.gdevice.which);
                                break;
                            }
                        break;
                    case SDL_EVENT_GAMEPAD_REMOVED:
                        for (SDL_Gamepad *&pad : m_gamepads)
                            if (pad && SDL_GetGamepadID(pad) == e.gdevice.which)
                                SDL_CloseGamepad(pad), pad = nullptr;
                        break;
                    default:
                        break;
                    }
                }

                InputState s;
                const bool *keys = SDL_GetKeyboardState(nullptr);
                for (int k = 0; k < KEY_COUNT; ++k)
                    if (keys[scancode(static_cast<Key>(k))])
                        s.keys |= 1ull << k;
                s.keysPressed = s.keys & ~m_previousKeys;
                m_previousKeys = s.keys;
                for (int g = 0; g < kMaxGamepads; ++g)
                {
                    SDL_Gamepad *pad = m_gamepads[g];
                    s.gamepadConnected[g] = pad != nullptr;
                    if (!pad)
                        continue;
                    for (int b = 0; b < GAMEPAD_BUTTON_COUNT; ++b)
                    {
                        const SDL_GamepadButton sb = sdlButton(static_cast<GamepadButton>(b));
                        if (sb != SDL_GAMEPAD_BUTTON_INVALID && SDL_GetGamepadButton(pad, sb))
                            s.gamepadButtons[g] |= 1u << b;
                    }
                    if (axisValue(pad, SDL_GAMEPAD_AXIS_LEFT_TRIGGER) > 0.5f)
                        s.gamepadButtons[g] |= 1u << GAMEPAD_BUTTON_LEFT_TRIGGER_2;
                    if (axisValue(pad, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) > 0.5f)
                        s.gamepadButtons[g] |= 1u << GAMEPAD_BUTTON_RIGHT_TRIGGER_2;
                    s.gamepadAxes[g][GAMEPAD_AXIS_LEFT_X] = axisValue(pad, SDL_GAMEPAD_AXIS_LEFTX);
                    s.gamepadAxes[g][GAMEPAD_AXIS_LEFT_Y] = axisValue(pad, SDL_GAMEPAD_AXIS_LEFTY);
                    s.gamepadAxes[g][GAMEPAD_AXIS_RIGHT_X] = axisValue(pad, SDL_GAMEPAD_AXIS_RIGHTX);
                    s.gamepadAxes[g][GAMEPAD_AXIS_RIGHT_Y] = axisValue(pad, SDL_GAMEPAD_AXIS_RIGHTY);
                }
                int windowW = 0, windowH = 0;
                if (m_window && SDL_GetWindowSizeInPixels(m_window, &windowW, &windowH))
                {
                    s.windowWidth = static_cast<uint32_t>(std::max(windowW, 0));
                    s.windowHeight = static_cast<uint32_t>(std::max(windowH, 0));
                }
                publishInput(s);
                return open;
            }

            void present(const FrameView &frame, const std::function<void()> &drawUi) override
            {
                if (m_swapchainDirty && !createSwapchain())
                    return;
                if (m_swapchain == VK_NULL_HANDLE)
                    return; // minimised

                Frame &f = m_frames[m_frameIndex];
                vkWaitForFences(m_vk.device, 1, &f.fence, VK_TRUE, UINT64_MAX);

                uint32_t imageIndex = 0;
                VkResult r = vkAcquireNextImageKHR(m_vk.device, m_swapchain, UINT64_MAX, f.acquired, VK_NULL_HANDLE, &imageIndex);
                if (r == VK_ERROR_OUT_OF_DATE_KHR)
                {
                    m_swapchainDirty = true;
                    return;
                }
                if (r != VK_SUCCESS && r != VK_SUBOPTIMAL_KHR)
                {
                    std::cerr << "[host] vkAcquireNextImageKHR: " << ps2vk::resultName(r) << std::endl;
                    return;
                }
                vkResetFences(m_vk.device, 1, &f.fence);

                bool upload = false;
                if (frame.rgba && frame.width && frame.height)
                {
                    m_frameWidth = std::min(frame.width, kMaxFrameWidth);
                    m_frameHeight = std::min(frame.height, kMaxFrameHeight);
                    uint8_t *dst = static_cast<uint8_t *>(f.staging.mapped);
                    for (uint32_t y = 0; y < m_frameHeight; ++y)
                        std::memcpy(dst + static_cast<size_t>(y) * m_frameWidth * 4u,
                                    frame.rgba + static_cast<size_t>(y) * frame.width * 4u, static_cast<size_t>(m_frameWidth) * 4u);
                    upload = true;
                }

#if defined(PS2X_ENABLE_DEBUG_UI)
                const bool ui = m_imgui && drawUi;
                if (ui)
                {
                    ImGui_ImplVulkan_NewFrame();
                    ImGui_ImplSDL3_NewFrame();
                    ImGui::NewFrame();
                    drawUi();
                    ImGui::Render();
                }
#else
                (void)drawUi;
                const bool ui = false;
#endif

                VkCommandBuffer cmd = f.cmd;
                vkResetCommandBuffer(cmd, 0);
                VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
                begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &begin);

                if (upload)
                {
                    imageBarrier(cmd, m_frameImage, m_frameImageReady ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_UNDEFINED,
                                 VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
                    VkBufferImageCopy copy{};
                    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                    copy.imageExtent = {m_frameWidth, m_frameHeight, 1};
                    vkCmdCopyBufferToImage(cmd, f.staging.buffer, m_frameImage, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
                    imageBarrier(cmd, m_frameImage, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_ACCESS_TRANSFER_READ_BIT);
                    m_frameImageReady = true;
                }

                VkImage target = m_swapImages[imageIndex];
                imageBarrier(cmd, target, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
                const VkClearColorValue black{{0.0f, 0.0f, 0.0f, 1.0f}};
                const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                vkCmdClearColorImage(cmd, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &black, 1, &range);
                if (m_frameImageReady)
                {
                    imageBarrier(cmd, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_ACCESS_TRANSFER_WRITE_BIT);
                    // Letterbox: largest rectangle with the display aspect (4:3 unless a patch set
                    // widescreen) that fits the window; the frame is stretched to it like on a TV.
                    const float aspect = displayAspect();
                    const float extentW = static_cast<float>(m_extent.width), extentH = static_cast<float>(m_extent.height);
                    const float fitW = std::min(extentW, extentH * aspect);
                    const int32_t w = std::max(1, static_cast<int32_t>(fitW + 0.5f));
                    const int32_t h = std::max(1, static_cast<int32_t>(fitW / aspect + 0.5f));
                    const int32_t x = (static_cast<int32_t>(m_extent.width) - w) / 2;
                    const int32_t y = (static_cast<int32_t>(m_extent.height) - h) / 2;
                    VkImageBlit blit{};
                    blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                    blit.srcOffsets[1] = {static_cast<int32_t>(m_frameWidth), static_cast<int32_t>(m_frameHeight), 1};
                    blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                    blit.dstOffsets[0] = {x, y, 0};
                    blit.dstOffsets[1] = {x + w, y + h, 1};
                    vkCmdBlitImage(cmd, m_frameImage, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                   1, &blit, VK_FILTER_LINEAR);
                }

#if defined(PS2X_ENABLE_DEBUG_UI)
                if (ui)
                {
                    imageBarrier(cmd, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                                 VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                                 VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT);
                    VkRenderingAttachmentInfoKHR color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO_KHR};
                    color.imageView = m_swapViews[imageIndex];
                    color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    color.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
                    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                    VkRenderingInfoKHR rendering{VK_STRUCTURE_TYPE_RENDERING_INFO_KHR};
                    rendering.renderArea = {{0, 0}, m_extent};
                    rendering.layerCount = 1;
                    rendering.colorAttachmentCount = 1;
                    rendering.pColorAttachments = &color;
                    m_vk.cmdBeginRendering(cmd, &rendering);
                    ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), cmd);
                    m_vk.cmdEndRendering(cmd);
                    imageBarrier(cmd, target, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                                 VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                                 VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0);
                }
                else
#endif
                {
                    imageBarrier(cmd, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                                 VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0);
                }
                vkEndCommandBuffer(cmd);

                const VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
                VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
                submit.waitSemaphoreCount = 1;
                submit.pWaitSemaphores = &f.acquired;
                submit.pWaitDstStageMask = &waitStage;
                submit.commandBufferCount = 1;
                submit.pCommandBuffers = &cmd;
                submit.signalSemaphoreCount = 1;
                submit.pSignalSemaphores = &m_renderDone[imageIndex];
                if (VkResult s = vkQueueSubmit(m_vk.queue, 1, &submit, f.fence); s != VK_SUCCESS)
                {
                    std::cerr << "[host] vkQueueSubmit: " << ps2vk::resultName(s) << std::endl;
                    return;
                }

                VkPresentInfoKHR presentInfo{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
                presentInfo.waitSemaphoreCount = 1;
                presentInfo.pWaitSemaphores = &m_renderDone[imageIndex];
                presentInfo.swapchainCount = 1;
                presentInfo.pSwapchains = &m_swapchain;
                presentInfo.pImageIndices = &imageIndex;
                r = vkQueuePresentKHR(m_vk.queue, &presentInfo);
                if (r == VK_ERROR_OUT_OF_DATE_KHR || r == VK_SUBOPTIMAL_KHR)
                    m_swapchainDirty = true;
                m_frameIndex = (m_frameIndex + 1) % kFramesInFlight;
            }

        private:
            struct Frame
            {
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                VkFence fence = VK_NULL_HANDLE;
                VkSemaphore acquired = VK_NULL_HANDLE;
                Buffer staging;
            };

            SDL_Window *m_window = nullptr;
            std::array<SDL_Gamepad *, kMaxGamepads> m_gamepads{};
            uint64_t m_previousKeys = 0;

            ps2vk::Context m_vk;
            VkSurfaceKHR m_surface = VK_NULL_HANDLE;
            VkSwapchainKHR m_swapchain = VK_NULL_HANDLE;
            VkFormat m_swapFormat = VK_FORMAT_UNDEFINED;
            VkExtent2D m_extent{};
            std::vector<VkImage> m_swapImages;
            std::vector<VkImageView> m_swapViews;
            std::vector<VkSemaphore> m_renderDone; // per swapchain image
            bool m_swapchainDirty = false;
            uint32_t m_minImageCount = 2;

            VkCommandPool m_commandPool = VK_NULL_HANDLE;
            std::array<Frame, kFramesInFlight> m_frames{};
            uint32_t m_frameIndex = 0;

            VkImage m_frameImage = VK_NULL_HANDLE;
            VkDeviceMemory m_frameMemory = VK_NULL_HANDLE;
            bool m_frameImageReady = false;
            uint32_t m_frameWidth = 0;
            uint32_t m_frameHeight = 0;

            bool m_imgui = false;

            bool fail(const std::string &message)
            {
                std::cerr << "[host] " << message << std::endl;
                return false;
            }

            static void imageBarrier(VkCommandBuffer cmd, VkImage image, VkImageLayout from, VkImageLayout to,
                                     VkPipelineStageFlags srcStage, VkAccessFlags srcAccess,
                                     VkPipelineStageFlags dstStage, VkAccessFlags dstAccess)
            {
                VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
                b.srcAccessMask = srcAccess;
                b.dstAccessMask = dstAccess;
                b.oldLayout = from;
                b.newLayout = to;
                b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                b.image = image;
                b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &b);
            }

            bool createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, Buffer &out)
            {
                VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
                info.size = size;
                info.usage = usage;
                if (vkCreateBuffer(m_vk.device, &info, nullptr, &out.buffer) != VK_SUCCESS)
                    return false;
                VkMemoryRequirements req;
                vkGetBufferMemoryRequirements(m_vk.device, out.buffer, &req);
                VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
                alloc.allocationSize = req.size;
                alloc.memoryTypeIndex = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
                if (alloc.memoryTypeIndex == UINT32_MAX || vkAllocateMemory(m_vk.device, &alloc, nullptr, &out.memory) != VK_SUCCESS)
                    return false;
                vkBindBufferMemory(m_vk.device, out.buffer, out.memory, 0);
                return vkMapMemory(m_vk.device, out.memory, 0, VK_WHOLE_SIZE, 0, &out.mapped) == VK_SUCCESS;
            }

            void destroyBuffer(Buffer &b)
            {
                if (b.buffer)
                    vkDestroyBuffer(m_vk.device, b.buffer, nullptr);
                if (b.memory)
                    vkFreeMemory(m_vk.device, b.memory, nullptr);
                b = {};
            }

            bool createFrameResources()
            {
                VkCommandPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
                poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
                poolInfo.queueFamilyIndex = m_vk.queueFamily;
                if (vkCreateCommandPool(m_vk.device, &poolInfo, nullptr, &m_commandPool) != VK_SUCCESS)
                    return fail("vkCreateCommandPool");
                for (Frame &f : m_frames)
                {
                    VkCommandBufferAllocateInfo alloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
                    alloc.commandPool = m_commandPool;
                    alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                    alloc.commandBufferCount = 1;
                    VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
                    fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
                    VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
                    if (vkAllocateCommandBuffers(m_vk.device, &alloc, &f.cmd) != VK_SUCCESS ||
                        vkCreateFence(m_vk.device, &fence, nullptr, &f.fence) != VK_SUCCESS ||
                        vkCreateSemaphore(m_vk.device, &sem, nullptr, &f.acquired) != VK_SUCCESS ||
                        !createBuffer(static_cast<VkDeviceSize>(kMaxFrameWidth) * kMaxFrameHeight * 4u, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, f.staging))
                        return fail("frame resources");
                }

                VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
                image.imageType = VK_IMAGE_TYPE_2D;
                image.format = VK_FORMAT_R8G8B8A8_UNORM;
                image.extent = {kMaxFrameWidth, kMaxFrameHeight, 1};
                image.mipLevels = 1;
                image.arrayLayers = 1;
                image.samples = VK_SAMPLE_COUNT_1_BIT;
                image.tiling = VK_IMAGE_TILING_OPTIMAL;
                image.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
                image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                if (vkCreateImage(m_vk.device, &image, nullptr, &m_frameImage) != VK_SUCCESS)
                    return fail("vkCreateImage (frame)");
                VkMemoryRequirements req;
                vkGetImageMemoryRequirements(m_vk.device, m_frameImage, &req);
                VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
                alloc.allocationSize = req.size;
                alloc.memoryTypeIndex = m_vk.findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
                if (alloc.memoryTypeIndex == UINT32_MAX || vkAllocateMemory(m_vk.device, &alloc, nullptr, &m_frameMemory) != VK_SUCCESS)
                    return fail("frame image memory");
                vkBindImageMemory(m_vk.device, m_frameImage, m_frameMemory, 0);
                return true;
            }

            void destroySwapchain()
            {
                if (!m_vk.device)
                    return;
                for (VkImageView v : m_swapViews)
                    vkDestroyImageView(m_vk.device, v, nullptr);
                for (VkSemaphore s : m_renderDone)
                    vkDestroySemaphore(m_vk.device, s, nullptr);
                m_swapViews.clear();
                m_renderDone.clear();
                m_swapImages.clear();
                if (m_swapchain)
                    vkDestroySwapchainKHR(m_vk.device, m_swapchain, nullptr);
                m_swapchain = VK_NULL_HANDLE;
            }

            bool createSwapchain()
            {
                vkDeviceWaitIdle(m_vk.device);
                m_swapchainDirty = false;
                VkSurfaceCapabilitiesKHR caps;
                vkGetPhysicalDeviceSurfaceCapabilitiesKHR(m_vk.physicalDevice, m_surface, &caps);
                VkExtent2D extent = caps.currentExtent;
                if (extent.width == UINT32_MAX)
                {
                    int w = 0, h = 0;
                    SDL_GetWindowSizeInPixels(m_window, &w, &h);
                    extent = {static_cast<uint32_t>(w), static_cast<uint32_t>(h)};
                }
                if (extent.width == 0 || extent.height == 0)
                {
                    destroySwapchain(); // minimised: nothing to present into
                    return true;
                }

                if (m_swapFormat == VK_FORMAT_UNDEFINED)
                {
                    uint32_t n = 0;
                    vkGetPhysicalDeviceSurfaceFormatsKHR(m_vk.physicalDevice, m_surface, &n, nullptr);
                    std::vector<VkSurfaceFormatKHR> formats(n);
                    vkGetPhysicalDeviceSurfaceFormatsKHR(m_vk.physicalDevice, m_surface, &n, formats.data());
                    // The GS output is display-referred already: present it without sRGB encoding.
                    m_swapFormat = formats.empty() ? VK_FORMAT_B8G8R8A8_UNORM : formats[0].format;
                    for (const auto &f : formats)
                        if ((f.format == VK_FORMAT_B8G8R8A8_UNORM || f.format == VK_FORMAT_R8G8B8A8_UNORM) &&
                            f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
                        {
                            m_swapFormat = f.format;
                            break;
                        }
                }

                VkPresentModeKHR mode = VK_PRESENT_MODE_FIFO_KHR;
                if (const char *vsync = std::getenv("PS2X_VSYNC"); vsync && vsync[0] == '0')
                {
                    uint32_t n = 0;
                    vkGetPhysicalDeviceSurfacePresentModesKHR(m_vk.physicalDevice, m_surface, &n, nullptr);
                    std::vector<VkPresentModeKHR> modes(n);
                    vkGetPhysicalDeviceSurfacePresentModesKHR(m_vk.physicalDevice, m_surface, &n, modes.data());
                    for (VkPresentModeKHR m : modes)
                        if (m == VK_PRESENT_MODE_MAILBOX_KHR || (m == VK_PRESENT_MODE_IMMEDIATE_KHR && mode == VK_PRESENT_MODE_FIFO_KHR))
                            mode = m;
                }

                m_minImageCount = std::max(2u, caps.minImageCount);
                uint32_t imageCount = m_minImageCount + 1;
                if (caps.maxImageCount && imageCount > caps.maxImageCount)
                    imageCount = caps.maxImageCount;

                VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
                info.surface = m_surface;
                info.minImageCount = imageCount;
                info.imageFormat = m_swapFormat;
                info.imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
                info.imageExtent = extent;
                info.imageArrayLayers = 1;
                info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
                info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
                info.preTransform = caps.currentTransform;
                info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
                info.presentMode = mode;
                info.clipped = VK_TRUE;
                info.oldSwapchain = m_swapchain;
                VkSwapchainKHR swapchain = VK_NULL_HANDLE;
                if (VkResult r = vkCreateSwapchainKHR(m_vk.device, &info, nullptr, &swapchain); r != VK_SUCCESS)
                    return fail(std::string("vkCreateSwapchainKHR: ") + ps2vk::resultName(r));
                destroySwapchain();
                m_swapchain = swapchain;
                m_extent = extent;

                uint32_t n = 0;
                vkGetSwapchainImagesKHR(m_vk.device, m_swapchain, &n, nullptr);
                m_swapImages.resize(n);
                vkGetSwapchainImagesKHR(m_vk.device, m_swapchain, &n, m_swapImages.data());
                for (VkImage image : m_swapImages)
                {
                    VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
                    view.image = image;
                    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
                    view.format = m_swapFormat;
                    view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkImageView v = VK_NULL_HANDLE;
                    vkCreateImageView(m_vk.device, &view, nullptr, &v);
                    m_swapViews.push_back(v);
                    VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
                    VkSemaphore s = VK_NULL_HANDLE;
                    vkCreateSemaphore(m_vk.device, &sem, nullptr, &s);
                    m_renderDone.push_back(s);
                }
#if defined(PS2X_ENABLE_DEBUG_UI)
                if (m_imgui)
                    ImGui_ImplVulkan_SetMinImageCount(m_minImageCount);
#endif
                return true;
            }

#if defined(PS2X_ENABLE_DEBUG_UI)
            VkFormat m_uiFormat = VK_FORMAT_UNDEFINED;

            bool initImGui()
            {
                IMGUI_CHECKVERSION();
                ImGui::CreateContext();
                ImGui::StyleColorsDark();
                ImGui_ImplSDL3_InitForVulkan(m_window);
                m_uiFormat = m_swapFormat;
                ImGui_ImplVulkan_InitInfo info{};
                info.ApiVersion = m_vk.apiVersion;
                info.Instance = m_vk.instance;
                info.PhysicalDevice = m_vk.physicalDevice;
                info.Device = m_vk.device;
                info.QueueFamily = m_vk.queueFamily;
                info.Queue = m_vk.queue;
                info.DescriptorPoolSize = 16;
                info.MinImageCount = m_minImageCount;
                info.ImageCount = static_cast<uint32_t>(std::max<size_t>(m_swapImages.size(), m_minImageCount));
                info.UseDynamicRendering = true;
                info.PipelineInfoMain.PipelineRenderingCreateInfo = {VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO_KHR};
                info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
                info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &m_uiFormat;
                if (!ImGui_ImplVulkan_Init(&info))
                {
                    ImGui_ImplSDL3_Shutdown();
                    ImGui::DestroyContext();
                    return fail("ImGui Vulkan backend");
                }
                return true;
            }
#endif
        };
    }

    bool initAudio()
    {
        static const bool ok = []()
        {
            if (SDL_InitSubSystem(SDL_INIT_AUDIO))
                return true;
            std::cerr << "[host] no audio: " << SDL_GetError() << std::endl;
            return false;
        }();
        return ok;
    }

    bool audioMuted()
    {
        static const bool muted = []()
        {
            const char *mute = std::getenv("PS2X_MUTE");
            return mute && *mute && *mute != '0';
        }();
        return muted;
    }

    std::unique_ptr<Platform> createPlatform()
    {
        return std::make_unique<Sdl3Platform>();
    }
}
