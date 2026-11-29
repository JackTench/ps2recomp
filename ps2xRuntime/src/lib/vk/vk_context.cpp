#include "runtime/vk/vk_context.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>

namespace ps2vk
{
    namespace
    {
        VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                                     VkDebugUtilsMessageTypeFlagsEXT,
                                                     const VkDebugUtilsMessengerCallbackDataEXT *data, void *)
        {
            const char *level = (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)     ? "error"
                                : (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) ? "warning"
                                                                                                : "info";
            std::cerr << "[vulkan " << level << "] " << (data && data->pMessage ? data->pMessage : "") << std::endl;
            return VK_FALSE;
        }

        bool hasExtension(const std::vector<VkExtensionProperties> &list, const char *name)
        {
            for (const auto &e : list)
                if (std::strcmp(e.extensionName, name) == 0)
                    return true;
            return false;
        }
    }

    const char *resultName(VkResult r)
    {
        switch (r)
        {
        case VK_SUCCESS: return "VK_SUCCESS";
        case VK_NOT_READY: return "VK_NOT_READY";
        case VK_TIMEOUT: return "VK_TIMEOUT";
        case VK_SUBOPTIMAL_KHR: return "VK_SUBOPTIMAL_KHR";
        case VK_ERROR_OUT_OF_HOST_MEMORY: return "VK_ERROR_OUT_OF_HOST_MEMORY";
        case VK_ERROR_OUT_OF_DEVICE_MEMORY: return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
        case VK_ERROR_INITIALIZATION_FAILED: return "VK_ERROR_INITIALIZATION_FAILED";
        case VK_ERROR_DEVICE_LOST: return "VK_ERROR_DEVICE_LOST";
        case VK_ERROR_LAYER_NOT_PRESENT: return "VK_ERROR_LAYER_NOT_PRESENT";
        case VK_ERROR_EXTENSION_NOT_PRESENT: return "VK_ERROR_EXTENSION_NOT_PRESENT";
        case VK_ERROR_FEATURE_NOT_PRESENT: return "VK_ERROR_FEATURE_NOT_PRESENT";
        case VK_ERROR_INCOMPATIBLE_DRIVER: return "VK_ERROR_INCOMPATIBLE_DRIVER";
        case VK_ERROR_SURFACE_LOST_KHR: return "VK_ERROR_SURFACE_LOST_KHR";
        case VK_ERROR_OUT_OF_DATE_KHR: return "VK_ERROR_OUT_OF_DATE_KHR";
        default: return "VkResult(?)";
        }
    }

    bool Context::createInstance(const char *appName, const std::vector<const char *> &windowExtensions, std::string &error)
    {
        uint32_t loaderVersion = VK_API_VERSION_1_0;
        if (auto enumerate = reinterpret_cast<PFN_vkEnumerateInstanceVersion>(vkGetInstanceProcAddr(nullptr, "vkEnumerateInstanceVersion")))
            enumerate(&loaderVersion);
        if (loaderVersion < VK_API_VERSION_1_1)
        {
            error = "the Vulkan loader is older than 1.1";
            return false;
        }
        apiVersion = std::min<uint32_t>(loaderVersion, VK_API_VERSION_1_3);

        std::vector<const char *> extensions = windowExtensions;
        std::vector<const char *> layers;
        const char *v = std::getenv("PS2X_VK_VALIDATION");
        if (v && *v && *v != '0')
        {
            uint32_t n = 0;
            vkEnumerateInstanceLayerProperties(&n, nullptr);
            std::vector<VkLayerProperties> available(n);
            vkEnumerateInstanceLayerProperties(&n, available.data());
            for (const auto &l : available)
                if (std::strcmp(l.layerName, "VK_LAYER_KHRONOS_validation") == 0)
                    validation = true;
            if (validation)
            {
                layers.push_back("VK_LAYER_KHRONOS_validation");
                extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
            }
            else
                std::cerr << "[vulkan] PS2X_VK_VALIDATION: VK_LAYER_KHRONOS_validation is not installed" << std::endl;
        }

        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName = appName;
        app.pEngineName = "ps2recomp";
        app.apiVersion = apiVersion;
        VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        info.pApplicationInfo = &app;
        info.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
        info.ppEnabledExtensionNames = extensions.data();
        info.enabledLayerCount = static_cast<uint32_t>(layers.size());
        info.ppEnabledLayerNames = layers.data();
        if (VkResult r = vkCreateInstance(&info, nullptr, &instance); r != VK_SUCCESS)
        {
            error = std::string("vkCreateInstance: ") + resultName(r);
            return false;
        }

        if (validation)
        {
            VkDebugUtilsMessengerCreateInfoEXT m{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
            m.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            m.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
            m.pfnUserCallback = debugCallback;
            if (auto create = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT")))
                create(instance, &m, nullptr, &messenger);
        }
        return true;
    }

    bool Context::createDevice(VkSurfaceKHR surface, std::string &error)
    {
        uint32_t count = 0;
        vkEnumeratePhysicalDevices(instance, &count, nullptr);
        std::vector<VkPhysicalDevice> devices(count);
        vkEnumeratePhysicalDevices(instance, &count, devices.data());

        struct Candidate
        {
            VkPhysicalDevice device;
            uint32_t family;
            int score;
            uint32_t index;
        };
        std::vector<Candidate> candidates;
        for (uint32_t i = 0; i < count; ++i)
        {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(devices[i], &props);
            if (props.apiVersion < VK_API_VERSION_1_1)
                continue;
            uint32_t extCount = 0;
            vkEnumerateDeviceExtensionProperties(devices[i], nullptr, &extCount, nullptr);
            std::vector<VkExtensionProperties> exts(extCount);
            vkEnumerateDeviceExtensionProperties(devices[i], nullptr, &extCount, exts.data());
            if (!hasExtension(exts, VK_KHR_SWAPCHAIN_EXTENSION_NAME) || !hasExtension(exts, VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME))
                continue;
            uint32_t familyCount = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &familyCount, nullptr);
            std::vector<VkQueueFamilyProperties> families(familyCount);
            vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &familyCount, families.data());
            for (uint32_t f = 0; f < familyCount; ++f)
            {
                VkBool32 present = VK_FALSE;
                vkGetPhysicalDeviceSurfaceSupportKHR(devices[i], f, surface, &present);
                if ((families[f].queueFlags & VK_QUEUE_GRAPHICS_BIT) && present)
                {
                    const int score = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU     ? 3
                                      : props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2
                                                                                                   : 1;
                    candidates.push_back({devices[i], f, score, i});
                    break;
                }
            }
        }
        if (candidates.empty())
        {
            error = "no GPU with Vulkan 1.1, VK_KHR_dynamic_rendering and a presentable graphics queue";
            return false;
        }
        std::stable_sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b)
                         { return a.score > b.score; });
        Candidate chosen = candidates.front();
        if (const char *pick = std::getenv("PS2X_VK_DEVICE"))
            for (const Candidate &c : candidates)
                if (c.index == static_cast<uint32_t>(std::atoi(pick)))
                    chosen = c;

        physicalDevice = chosen.device;
        queueFamily = chosen.family;
        vkGetPhysicalDeviceProperties(physicalDevice, &properties);
        vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memoryProperties);
        apiVersion = std::min(apiVersion, properties.apiVersion);

        const float priority = 1.0f;
        VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queueInfo.queueFamilyIndex = queueFamily;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;

        VkPhysicalDeviceDynamicRenderingFeaturesKHR dynamicRendering{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DYNAMIC_RENDERING_FEATURES_KHR};
        dynamicRendering.dynamicRendering = VK_TRUE;
        const char *deviceExtensions[] = {VK_KHR_SWAPCHAIN_EXTENSION_NAME, VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME,
                                          // Dependencies of dynamic rendering on 1.1 devices (core in 1.2).
                                          VK_KHR_DEPTH_STENCIL_RESOLVE_EXTENSION_NAME, VK_KHR_CREATE_RENDERPASS_2_EXTENSION_NAME};
        const uint32_t extensionCount = apiVersion >= VK_API_VERSION_1_2 ? 2u : 4u;

        VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        info.pNext = &dynamicRendering;
        info.queueCreateInfoCount = 1;
        info.pQueueCreateInfos = &queueInfo;
        info.enabledExtensionCount = extensionCount;
        info.ppEnabledExtensionNames = deviceExtensions;
        if (VkResult r = vkCreateDevice(physicalDevice, &info, nullptr, &device); r != VK_SUCCESS)
        {
            error = std::string("vkCreateDevice: ") + resultName(r);
            return false;
        }
        vkGetDeviceQueue(device, queueFamily, 0, &queue);
        cmdBeginRendering = reinterpret_cast<PFN_vkCmdBeginRenderingKHR>(vkGetDeviceProcAddr(device, "vkCmdBeginRenderingKHR"));
        cmdEndRendering = reinterpret_cast<PFN_vkCmdEndRenderingKHR>(vkGetDeviceProcAddr(device, "vkCmdEndRenderingKHR"));

        std::cerr << "[vulkan] " << properties.deviceName << ", Vulkan " << VK_API_VERSION_MAJOR(apiVersion) << "."
                  << VK_API_VERSION_MINOR(apiVersion) << (validation ? ", validation on" : "") << std::endl;
        return true;
    }

    bool Context::createComputeDevice(std::string &error)
    {
        uint32_t count = 0;
        vkEnumeratePhysicalDevices(instance, &count, nullptr);
        std::vector<VkPhysicalDevice> devices(count);
        vkEnumeratePhysicalDevices(instance, &count, devices.data());

        int bestScore = -1;
        uint32_t bestFamily = 0;
        VkPhysicalDevice best = VK_NULL_HANDLE;
        const char *pick = std::getenv("PS2X_VK_DEVICE");
        for (uint32_t i = 0; i < count; ++i)
        {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(devices[i], &props);
            if (props.apiVersion < VK_API_VERSION_1_1)
                continue;
            uint32_t familyCount = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &familyCount, nullptr);
            std::vector<VkQueueFamilyProperties> families(familyCount);
            vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &familyCount, families.data());
            for (uint32_t f = 0; f < familyCount; ++f)
            {
                if ((families[f].queueFlags & VK_QUEUE_COMPUTE_BIT) == 0u)
                    continue;
                int score = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU     ? 3
                            : props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2
                                                                                         : 1;
                if (pick && static_cast<uint32_t>(std::atoi(pick)) == i)
                    score = 100;
                if (score > bestScore)
                {
                    bestScore = score;
                    best = devices[i];
                    bestFamily = f;
                }
                break;
            }
        }
        if (best == VK_NULL_HANDLE)
        {
            error = "no GPU with Vulkan 1.1 and a compute queue";
            return false;
        }

        physicalDevice = best;
        queueFamily = bestFamily;
        vkGetPhysicalDeviceProperties(physicalDevice, &properties);
        vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memoryProperties);
        apiVersion = std::min(apiVersion, properties.apiVersion);
        VkPhysicalDeviceFeatures supported{};
        vkGetPhysicalDeviceFeatures(physicalDevice, &supported);

        const float priority = 1.0f;
        VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queueInfo.queueFamilyIndex = queueFamily;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;
        VkPhysicalDeviceFeatures features{};
        features.shaderFloat64 = supported.shaderFloat64;
        features.shaderInt64 = supported.shaderInt64;
        shaderFloat64 = supported.shaderFloat64 == VK_TRUE;

        VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        info.queueCreateInfoCount = 1;
        info.pQueueCreateInfos = &queueInfo;
        info.pEnabledFeatures = &features;
        if (VkResult r = vkCreateDevice(physicalDevice, &info, nullptr, &device); r != VK_SUCCESS)
        {
            error = std::string("vkCreateDevice: ") + resultName(r);
            return false;
        }
        vkGetDeviceQueue(device, queueFamily, 0, &queue);
        std::cerr << "[vulkan] compute: " << properties.deviceName << (shaderFloat64 ? ", fp64" : ", no fp64")
                  << (validation ? ", validation on" : "") << std::endl;
        return true;
    }

    void Context::destroy()
    {
        if (device)
        {
            vkDeviceWaitIdle(device);
            vkDestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (messenger)
        {
            if (auto destroyMessenger = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT")))
                destroyMessenger(instance, messenger, nullptr);
            messenger = VK_NULL_HANDLE;
        }
        if (instance)
        {
            vkDestroyInstance(instance, nullptr);
            instance = VK_NULL_HANDLE;
        }
    }

    uint32_t Context::findMemoryType(uint32_t typeBits, VkMemoryPropertyFlags required) const
    {
        for (uint32_t i = 0; i < memoryProperties.memoryTypeCount; ++i)
            if ((typeBits & (1u << i)) && (memoryProperties.memoryTypes[i].propertyFlags & required) == required)
                return i;
        return UINT32_MAX;
    }
}
