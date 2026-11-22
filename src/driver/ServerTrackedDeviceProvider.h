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

    // Rigid map from the space SteamVR renders in - whatever this driver publishes as the headset
    // pose - into the headset's own: x_native = rotation * x + translation.
    struct HeadAlignment {
        bool valid = false;
        VrQuat rotation;
        VrVec3 translation;

        VrQuat published_rotation;
        double angular_speed = 0.0;
        Clock::time_point time;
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
        oneeuro::Quat rotation_filter;
        oneeuro::Vec3 translation_filter;

        auto Reset() -> void {
            valid = false;
            rotation_filter.Reset();
            translation_filter.Reset();
        }
    };

    // The alignment is solved from two poses taken a short time apart, so it carries an error
    // proportional to head speed - right when still, offset while moving. That error sits at
    // head-motion rates and the alignment underneath it moves at SLAM-drift rates, so a cutoff far
    // below both keeps the second and rejects the first.
    //
    // Costs no view latency: the view comes from the rendered pose, which passes through untouched.
    // All this smooths is which space that pose is expressed in.
    struct AlignmentFilter {
        bool primed = false;
        VrQuat rotation;
        Clock::time_point last_update;
        oneeuro::Quat rotation_filter;
        oneeuro::Vec3 translation_filter;

        auto Reset() -> void {
            primed = false;
            rotation_filter.Reset();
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
    auto LogWorldFromDriverChanges(uint32_t device_id, const vr::DriverPose_t& pose) -> void;

    auto UpdateDrift(const VrQuat& corrected_rotation, const VrVec3& corrected_position, const VrQuat& raw_rotation, const VrVec3& raw_position, bool allow_snap) -> void;
    auto ApplyDrift(vr::DriverPose_t& pose) const -> void;

    auto UpdateHeadAlignment(const VrQuat& published_rotation, const VrVec3& published_position, const VrQuat& native_rotation, const VrVec3& native_position, double angular_speed) -> HeadAlignment;
    auto UpdateLayerSpace(const HeadAlignment& alignment, const vr::HmdMatrix34_t& rendered) -> VrQuat;

    // The velocities left in the pose are the headset's own, in the headset's space; the rotation
    // and position we overwrote it with are in the tracker's. vrserver predicts the render pose by
    // integrating p + v*t across both, so the velocity has to be brought into the frame its own
    // pose lives in.
    //
    // Assumes the headset reports an identity qWorldFromDriverRotation, since that field is zeroed
    // before this runs and a rotated one would be lost by here. Measured as exactly identity on
    // this hardware - the log line in LogWorldFromDriverChanges fires if that ever stops being true.
    static auto PublishNativeKinematics(vr::DriverPose_t& pose, const HeadAlignment& alignment) -> void;

    static auto ReadDevicePose(uint32_t device_id, double prediction_seconds) -> TrackerPose;

    IPCServer server_;

    HmdTracker hmd_tracker_;
    std::array<bool, vr::k_unMaxTrackedDeviceCount> slam_sync_ = {};

    DriftCorrection drift_;
    HeadFilter head_filter_;
    AlignmentFilter alignment_filter_;
    Published<HeadAlignment> head_alignment_;

    std::mutex layer_space_mutex_;
    LayerSpace layer_space_;

    VrQuat last_world_from_driver_ = { 0.0, 0.0, 0.0, 0.0 };
};
