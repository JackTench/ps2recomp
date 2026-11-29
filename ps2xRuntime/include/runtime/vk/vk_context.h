#ifndef PS2_VK_CONTEXT_H
#define PS2_VK_CONTEXT_H

// The runtime's Vulkan device, shared by the presenter and the GS renderer.
//
// Requirements are kept low for old and integrated GPUs: Vulkan 1.1 plus VK_KHR_dynamic_rendering
// (available on every driver with Vulkan 1.3 and most 1.2 ones). PS2X_VK_VALIDATION=1 enables the
// Khronos validation layer and prints its messages; PS2X_VK_DEVICE=<index> picks a GPU.

#include <vulkan/vulkan.h>

#include <cstdint>
#include <string>
#include <vector>

namespace ps2vk
{
    struct Context
    {
        VkInstance instance = VK_NULL_HANDLE;
        VkDebugUtilsMessengerEXT messenger = VK_NULL_HANDLE;
        VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
        VkDevice device = VK_NULL_HANDLE;
        uint32_t queueFamily = 0;
        VkQueue queue = VK_NULL_HANDLE;
        uint32_t apiVersion = 0; // negotiated with the instance and device
        VkPhysicalDeviceProperties properties{};
        VkPhysicalDeviceMemoryProperties memoryProperties{};
        bool validation = false;

        PFN_vkCmdBeginRenderingKHR cmdBeginRendering = nullptr;
        PFN_vkCmdEndRenderingKHR cmdEndRendering = nullptr;

        // Instance with the extensions the window system needs (from SDL).
        bool createInstance(const char *appName, const std::vector<const char *> &extensions, std::string &error);
        // Picks a GPU with a graphics queue that can present to `surface` (discrete first) and
        // creates the device.
        bool createDevice(VkSurfaceKHR surface, std::string &error);
        // A device for compute work only (no window): the GPU with a compute queue (discrete first,
        // PS2X_VK_DEVICE picks one), with shaderFloat64 enabled where the GPU has it.
        bool createComputeDevice(std::string &error);
        bool shaderFloat64 = false;
        void destroy();

        // A memory type among `typeBits` with all of `required`, or UINT32_MAX.
        uint32_t findMemoryType(uint32_t typeBits, VkMemoryPropertyFlags required) const;
    };

    const char *resultName(VkResult result);
}

#endif
