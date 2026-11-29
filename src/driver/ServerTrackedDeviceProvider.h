// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>

#include <openvr_driver.h>

#include <shared/Protocol.h>

#include "IPCServer.h"
#include "OneEuroFilter.h"
#include "VrMaths.h"

class ServerTrackedDeviceProvider final : public vr::IServerTrackedDeviceProvider {
public:
    ServerTrackedDeviceProvider() : server_(this) {}
    ~ServerTrackedDeviceProvider() = default;

    auto Init(vr::IVRDriverContext* driver_context) -> vr::EVRInitError override;
    auto Cleanup() -> void override;
    auto GetInterfaceVersions() -> const char* const* override;
    auto RunFrame() -> void override;
    auto ShouldBlockStandbyMode() -> bool override;
    auto EnterStandby() -> void override;
    auto LeaveStandby() -> void override;

    auto SetHmdTracker(const protocol::SetHmdTracker& command) -> void;
    auto SetSlamSync(const protocol::SetSlamSync& command) -> void;
    auto SetOneEuro(const protocol::SetOneEuro& command) -> void;

    auto HandleDevicePoseUpdated(uint32_t device_id, vr::DriverPose_t& pose) -> bool;

    // Changes the space of the pose the compositor rendered with, and nothing else about it. The
    // rendered pose is the only thing that states which instant the frame depicts, so it goes
    // through rather than being replaced.
    //
    // The caller passes it in and writes it back, because the per-eye layer struct differs between
    // interface versions and only the caller knows which layout it is looking at.
    auto TransformSubmitLayerPose(const vr::HmdMatrix34_t& rendered, vr::HmdMatrix34_t& native) -> bool;
private:
    using Clock = std::chrono::steady_clock;

    struct HeadAlignment {
        bool valid = false;
        VrQuat rotation;

        VrQuat published_rotation;
        double head_speed = 0.0;
        Clock::time_point time;
    };

    struct YawLock {
        bool valid = false;
        VrQuat rotation;
        Clock::time_point last_update;
    };

    struct LayerSpace {
        bool turned = false;
        int mismatches = 0;
        bool reported_tilt = false;
        VrQuat rotation;
    };

    struct TrackerPose {
        bool valid = false;
        VrQuat rotation;
        VrVec3 position;
        VrVec3 velocity;
        VrVec3 angular_velocity;
    };

    struct HmdTracker {
        bool enabled = false;
        bool slam_fallback = true;
        bool hide_tracker = false;
        float prediction_time = 1.0f;
        uint32_t hmd_id = vr::k_unTrackedDeviceIndex_Hmd;
        uint32_t tracker_id = vr::k_unTrackedDeviceIndexInvalid;
        VrQuat offset_rotation;
        VrVec3 offset_translation;
    };

    struct DriftCorrection {
        bool valid = false;
        VrQuat rotation;
        VrVec3 translation;

        Clock::time_point last_update;
        oneeuro::Quat rotation_filter;
        oneeuro::Vec3 translation_filter;

        auto Reset() -> void {
            valid = false;
            rotation_filter.Reset();
            translation_filter.Reset();
        }
    };

    struct HeadFilter {
        bool enabled = false;
        bool valid = false;
        Clock::time_point last_update;
        oneeuro::Vec3 translation_filter;

        auto Reset() -> void {
            valid = false;
            translation_filter.Reset();
        }
    };

    template <typename T>
    class Published {
    public:
        auto Store(const T& new_value) -> void {
            sequence_.fetch_add(1, std::memory_order_release);
            std::atomic_thread_fence(std::memory_order_release);
            value_ = new_value;
            std::atomic_thread_fence(std::memory_order_release);
            sequence_.fetch_add(1, std::memory_order_release);
        }

        [[nodiscard]] auto Load(T& out) const -> bool {
            for (int attempt = 0; attempt < 8; attempt++) {
                uint32_t before = sequence_.load(std::memory_order_acquire);
                if (before & 1u)
                    continue;

                std::atomic_thread_fence(std::memory_order_acquire);
                out = value_;
                std::atomic_thread_fence(std::memory_order_acquire);

                if (sequence_.load(std::memory_order_acquire) == before)
                    return out.valid;
            }

            return false;
        }

        auto Reset() -> void { Store(T()); }
    private:
        std::atomic<uint32_t> sequence_ = 0;
        T value_;
    };

    auto OverrideHmdPose(uint32_t device_id, vr::DriverPose_t& pose) -> void;

    auto UpdateDrift(const VrQuat& corrected_rotation, const VrVec3& corrected_position, const VrQuat& raw_rotation, const VrVec3& raw_position, bool allow_snap) -> void;
    auto ApplyDrift(vr::DriverPose_t& pose) const -> void;

    auto UpdateHeadSpeed(double speed) -> void;
    auto UpdateYawLock(const VrQuat& tracker_rotation, const VrQuat& native_rotation) -> bool;
    auto UpdateLayerSpace(const HeadAlignment& alignment, const vr::HmdMatrix34_t& rendered) -> VrQuat;

    static auto RotateKinematics(vr::DriverPose_t& pose, const VrQuat& rotation) -> void;

    static auto ReadDevicePose(uint32_t device_id, double prediction_seconds) -> TrackerPose;

    IPCServer server_;

    HmdTracker hmd_tracker_;
    std::array<bool, vr::k_unMaxTrackedDeviceCount> slam_sync_ = {};

    DriftCorrection drift_;
    HeadFilter head_filter_;
    YawLock yaw_lock_;
    Published<HeadAlignment> head_alignment_;

    double head_speed_ = 0.0;
    Clock::time_point head_speed_update_;

    std::mutex layer_space_mutex_;
    LayerSpace layer_space_;
};
