// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <string>
#include <vector>

#include <openvr.h>

struct VRDevice {
    int id = -1;
    vr::TrackedDeviceClass device_class;
    std::string model = "";
    std::string serial = "";
    std::string tracking_system = "";
    vr::ETrackedControllerRole controller_role = vr::TrackedControllerRole_Invalid;
};

struct VRState {
    std::vector<std::string> tracking_systems;
    std::vector<VRDevice> devices;
};

class UserInterface {
public:
    auto Render() -> void;
};
