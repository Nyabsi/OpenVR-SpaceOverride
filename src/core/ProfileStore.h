// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <string>

namespace ProfileStore {
    auto Read() -> std::string;
    auto Write(const std::string& profile) -> void;
}
