// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <openvr_driver.h>

class ServerTrackedDeviceProvider;

auto InjectHooks(vr::IVRDriverContext* driver_context, ServerTrackedDeviceProvider* provider) -> bool;
auto DisableHooks() -> void;
