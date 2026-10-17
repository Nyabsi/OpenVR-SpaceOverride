// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <stdio.h>
#include <string.h>

#include <vector>
#include <string>
#include <sstream>
#include <format>
#include <stdexcept>

#include <vulkan/vulkan.h>
#include <openvr.h>

#define VK_VALIDATE_RESULT(e)                                                                                  \
    do {                                                                                                       \
        if (e != VK_SUCCESS)                                                                                   \
            fprintf(stderr, "[Vulkan] Error: VkResult = %d\n", e);                                             \
        if (e < 0)                                                                                             \
            throw std::runtime_error(std::format("A Vulkan call failed (VkResult {})", static_cast<int>(e)));  \
    } while (0)

inline auto IsVulkanInstanceExtensionAvailable(std::string extension) -> bool 
{
    auto IsExtensionAvailable = [](const std::vector<VkExtensionProperties>& properties, std::string extension) {
        for (const VkExtensionProperties& p : properties)
            if (strcmp(p.extensionName, extension.c_str()) == 0)
                return true;
        return false;
    };

    uint32_t extension_properties_count = {};
    std::vector<VkExtensionProperties> extension_properties = {};

    vkEnumerateInstanceExtensionProperties(nullptr, &extension_properties_count, nullptr);

    if (extension_properties_count > 0) {
        extension_properties.resize(extension_properties_count);
        vkEnumerateInstanceExtensionProperties(nullptr, &extension_properties_count, extension_properties.data());
    }
    else {
        throw std::runtime_error("Vulkan reported no instance extensions, make sure your graphics drivers are installed and up to date.");
    }

    return IsExtensionAvailable(extension_properties, extension);
}

inline auto IsVulkanDeviceExtensionAvailable(const VkPhysicalDevice& physical_device, std::string extension) -> bool
{
    auto IsExtensionAvailable = [](const std::vector<VkExtensionProperties>& properties, std::string extension) {
        for (const VkExtensionProperties& p : properties)
            if (strcmp(p.extensionName, extension.c_str()) == 0)
                return true;
        return false;
    };

    uint32_t extension_properties_count = {};
    std::vector<VkExtensionProperties> extension_properties = {};

    vkEnumerateDeviceExtensionProperties(physical_device, nullptr, &extension_properties_count, nullptr);

    if (extension_properties_count > 0) {
        extension_properties.resize(extension_properties_count);
        vkEnumerateDeviceExtensionProperties(physical_device, nullptr, &extension_properties_count, extension_properties.data());
    }
    else {
        throw std::runtime_error("Vulkan reported no device extensions, make sure your graphics drivers are installed and up to date.");
    }

    return IsExtensionAvailable(extension_properties, extension);
}

inline auto GetVulkanInstanceExtensionsRequiredByOpenVR() -> std::vector<std::string>
{
    std::vector<std::string> result{};

    if (!vr::VRCompositor())
    {
        throw std::runtime_error("The SteamVR compositor is not available.");
    }

    uint32_t buffer_len = vr::VRCompositor()->GetVulkanInstanceExtensionsRequired(nullptr, 0);
    if (buffer_len > 0) 
    {
        std::vector<char> buffer(buffer_len + 1);
        vr::VRCompositor()->GetVulkanInstanceExtensionsRequired(buffer.data(), buffer_len);
        buffer[buffer_len] = '\0';

        std::string token{};
        std::istringstream token_stream(buffer.data());
        while (std::getline(token_stream, token, ' ')) {
            if (IsVulkanInstanceExtensionAvailable(token)) {
                result.push_back(token);
            } else {
                throw std::runtime_error(std::format("{} instance extension asked by OpenVR was NOT available.", token));
            }
        }
    } else {
        throw std::runtime_error("SteamVR did not report the Vulkan instance extensions it requires.");
    }

    return result;
}

inline auto GetVulkanDeviceExtensionsRequiredByOpenVR(const VkPhysicalDevice& device) -> std::vector<std::string> 
{
    std::vector<std::string> result{};

    if (!vr::VRCompositor()) {
        throw std::runtime_error("The SteamVR compositor is not available.");
    }

    uint32_t buffer_len = vr::VRCompositor()->GetVulkanDeviceExtensionsRequired(device, nullptr, 0);
    if (buffer_len > 0) {
        std::vector<char> buffer(buffer_len + 1);
        vr::VRCompositor()->GetVulkanDeviceExtensionsRequired(device, buffer.data(), buffer_len);
        buffer[buffer_len] = '\0';

        std::string token{};
        std::istringstream token_stream(buffer.data());
        while (std::getline(token_stream, token, ' ')) {
            if (IsVulkanDeviceExtensionAvailable(device, token.data())) {
                result.push_back(token);
            } else {
                throw std::runtime_error(std::format("{} device extension asked by OpenVR was NOT available.", token));
            }
        }
    } else {
        throw std::runtime_error("SteamVR did not report the Vulkan device extensions it requires.");
    }

    return result;
}
