// SPDX-License-Identifier: AGPL-3.0-only

#include "ProfileStore.h"

#include <windows.h>

#include <format>
#include <stdexcept>
#include <system_error>

#define REGISTRY_KEY    "Software\\OpenVR-SpaceOverride"
#define REGISTRY_VALUE  "Config"

static auto ValidateRegistryResult(LSTATUS result) -> void
{
    if (result != ERROR_SUCCESS)
        throw std::runtime_error(std::format("The registry is not available ({})", std::system_category().message(static_cast<int>(result))));
}

auto ProfileStore::Read() -> std::string
{
    DWORD size = 0;
    LSTATUS result = RegGetValueA(HKEY_CURRENT_USER_LOCAL_SETTINGS, REGISTRY_KEY, REGISTRY_VALUE, RRF_RT_REG_SZ, nullptr, nullptr, &size);
    if (result == ERROR_FILE_NOT_FOUND)
        return "";
    ValidateRegistryResult(result);

    std::string profile(size, '\0');
    result = RegGetValueA(HKEY_CURRENT_USER_LOCAL_SETTINGS, REGISTRY_KEY, REGISTRY_VALUE, RRF_RT_REG_SZ, nullptr, profile.data(), &size);
    ValidateRegistryResult(result);

    profile.resize(size > 0 ? size - 1 : 0);
    return profile;
}

auto ProfileStore::Write(const std::string& profile) -> void
{
    HKEY key = {};
    LSTATUS result = RegCreateKeyExA(HKEY_CURRENT_USER_LOCAL_SETTINGS, REGISTRY_KEY, 0, nullptr, 0, KEY_ALL_ACCESS, nullptr, &key, nullptr);
    ValidateRegistryResult(result);

    result = RegSetValueExA(key, REGISTRY_VALUE, 0, REG_SZ, reinterpret_cast<const BYTE*>(profile.c_str()), static_cast<DWORD>(profile.size() + 1));
    RegCloseKey(key);
    ValidateRegistryResult(result);
}
