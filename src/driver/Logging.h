// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <format>

#include <openvr_driver.h>

#define LOG(...)                                                        \
    do {                                                                \
        if (vr::VRDriverContext() != nullptr && vr::VRDriverLog())      \
            vr::VRDriverLog()->Log(std::format(__VA_ARGS__).c_str());   \
    } while (0)
