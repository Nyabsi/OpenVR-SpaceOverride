// SPDX-License-Identifier: AGPL-3.0-only

#include "ProfileStore.h"

#include <stdlib.h>

#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <stdexcept>

static auto ProfilePath() -> std::filesystem::path
{
    const char* config_home = getenv("XDG_CONFIG_HOME");
    if (config_home != nullptr && config_home[0] == '/')
        return std::filesystem::path(config_home) / "OpenVR-SpaceOverride" / "profile.json";

    const char* home = getenv("HOME");
    if (home == nullptr || home[0] == '\0')
        throw std::runtime_error("The home directory is not available");

    return std::filesystem::path(home) / ".config" / "OpenVR-SpaceOverride" / "profile.json";
}

auto ProfileStore::Read() -> std::string
{
    const std::filesystem::path path = ProfilePath();
    if (!std::filesystem::exists(path))
        return "";

    std::ifstream file(path);
    if (!file.is_open())
        throw std::runtime_error(std::format("\"{}\" could not be opened", path.string()));

    std::stringstream stream = {};
    stream << file.rdbuf();

    if (file.bad())
        throw std::runtime_error(std::format("\"{}\" could not be read", path.string()));

    return stream.str();
}

auto ProfileStore::Write(const std::string& profile) -> void
{
    const std::filesystem::path path = ProfilePath();
    std::filesystem::create_directories(path.parent_path());

    std::filesystem::path temporary_path = path;
    temporary_path += ".tmp";

    std::ofstream file(temporary_path);
    file << profile;
    file.close();

    if (file.fail())
        throw std::runtime_error(std::format("\"{}\" could not be written", temporary_path.string()));

    std::filesystem::rename(temporary_path, path);
}
