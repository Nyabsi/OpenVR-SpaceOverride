// SPDX-License-Identifier: AGPL-3.0-only

#include "ServerTrackedDeviceProvider.h"

#include <math.h>

#include <numbers>

#include <shared/Version.h>

#include "InterfaceHookInjector.h"
#include "Logging.h"

using Clock = std::chrono::steady_clock;

static constexpr double RadToDeg = 180.0 / std::numbers::pi;

static auto WorldPoseOf(const vr::DriverPose_t& pose, VrQuat& out_rotation, VrVec3& out_position) -> void
{
    VrQuat world_from_driver(pose.qWorldFromDriverRotation);
    VrQuat rotation(pose.qRotation);

    out_rotation = (world_from_driver * rotation * VrQuat(pose.qDriverFromHeadRotation)).Normalized();

    VrVec3 head_local = rotation * VrVec3(pose.vecDriverFromHeadTranslation);
    VrVec3 driver_local = VrVec3(pose.vecPosition) + head_local;

    out_position = world_from_driver * driver_local + VrVec3(pose.vecWorldFromDriverTranslation);
}

static auto FilterStep(Clock::time_point& last_update, bool primed) -> double
{
    auto now = Clock::now();

    double dt = primed ? std::chrono::duration<double>(now - last_update).count() : 0.0;
    last_update = now;

    if (dt <= 0.0 || isnan(dt))
        dt = 1.0 / 90.0;
    if (dt > 0.1)
        dt = 0.1;
    return dt;
}

static auto ToFilterParams(const protocol::OneEuroParams& params) -> oneeuro::Params
{
    return {
        .min_cutoff = params.min_cutoff < 0.01 ? 0.01 : params.min_cutoff,
        .beta = params.beta < 0.0 ? 0.0 : params.beta,
        .d_cutoff = params.d_cutoff < 0.01 ? 0.01 : params.d_cutoff,
    };
}

auto ServerTrackedDeviceProvider::Init(vr::IVRDriverContext* driver_context) -> vr::EVRInitError
{
    VR_INIT_SERVER_DRIVER_CONTEXT(driver_context)

    LOG("OpenVR-SpaceOverride " SPACEOVERRIDE_VERSION_STRING " loaded");

    slam_sync_.fill(false);

    drift_.rotation_filter.params = { 3.0, 1.3, 0.6 };
    drift_.translation_filter.params = { 3.0, 1.3, 0.6 };
    head_filter_.rotation_filter.params = { 5.0, 0.8, 1.0 };
    head_filter_.translation_filter.params = { 5.0, 0.8, 1.0 };

    // Far below head motion, so only the space relationship survives it.
    alignment_filter_.rotation_filter.params = { 0.02, 0.0, 1.0 };
    alignment_filter_.translation_filter.params = { 0.02, 0.0, 1.0 };

    if (!InjectHooks(driver_context, this)) {
        LOG("Failed to inject hooks");
        DisableHooks();
        VR_CLEANUP_SERVER_DRIVER_CONTEXT()
        return vr::VRInitError_Driver_Failed;
    }

    server_.Run();

    return vr::VRInitError_None;
}

auto ServerTrackedDeviceProvider::Cleanup() -> void
{
    LOG("OpenVR-SpaceOverride unloaded");

    server_.Stop();
    DisableHooks();

    VR_CLEANUP_SERVER_DRIVER_CONTEXT()
}

auto ServerTrackedDeviceProvider::GetInterfaceVersions() -> const char* const*
{
    return vr::k_InterfaceVersions;
}

auto ServerTrackedDeviceProvider::RunFrame() -> void
{
}

auto ServerTrackedDeviceProvider::ShouldBlockStandbyMode() -> bool
{
    return false;
}

auto ServerTrackedDeviceProvider::EnterStandby() -> void
{
}

auto ServerTrackedDeviceProvider::LeaveStandby() -> void
{
}

auto ServerTrackedDeviceProvider::SetHmdTracker(const protocol::SetHmdTracker& command) -> void
{
    hmd_tracker_.enabled = command.enabled;
    hmd_tracker_.slam_fallback = command.slam_fallback;
    hmd_tracker_.hide_tracker = command.hide_tracker;
    hmd_tracker_.prediction_time = command.prediction_time;
    hmd_tracker_.hmd_id = command.hmd_id;
    hmd_tracker_.tracker_id = command.tracker_id;
    hmd_tracker_.offset_rotation = command.offset_rotation;
    hmd_tracker_.offset_translation = command.offset_translation;

    if (!command.enabled) {
        head_alignment_.Reset();
        alignment_filter_.Reset();
        drift_.Reset();
        head_filter_.Reset();
        slam_sync_.fill(false);

        std::scoped_lock lock(layer_space_mutex_);
        layer_space_ = LayerSpace();
    }
}

auto ServerTrackedDeviceProvider::SetSlamSync(const protocol::SetSlamSync& command) -> void
{
    if (command.device_id < slam_sync_.size())
        slam_sync_[command.device_id] = command.enabled;
}

auto ServerTrackedDeviceProvider::SetOneEuro(const protocol::SetOneEuro& command) -> void
{
    head_filter_.rotation_filter.params = ToFilterParams(command.head);
    head_filter_.translation_filter.params = ToFilterParams(command.head);
    drift_.rotation_filter.params = ToFilterParams(command.drift);
    drift_.translation_filter.params = ToFilterParams(command.drift);

    if (head_filter_.enabled && !command.head_enabled)
        head_filter_.Reset();
    head_filter_.enabled = command.head_enabled;
}

auto ServerTrackedDeviceProvider::UpdateDrift(const VrQuat& corrected_rotation, const VrVec3& corrected_position, const VrQuat& raw_rotation, const VrVec3& raw_position, bool allow_snap) -> void
{
    VrQuat instant_rotation = (corrected_rotation * raw_rotation.Conjugate()).Normalized().ProjectYaw();
    VrVec3 instant_translation = corrected_position - instant_rotation * raw_position;

    double dt = FilterStep(drift_.last_update, drift_.valid);

    if (drift_.valid && allow_snap) {
        constexpr double snap_distance = 0.02;
        constexpr double snap_angle = 0.0174533;

        double distance_squared = (instant_translation - drift_.translation).LengthSquared();

        double dot = fabs(VrQuat::Dot(instant_rotation, drift_.rotation));
        if (dot > 1.0)
            dot = 1.0;

        if (distance_squared > snap_distance * snap_distance || 2.0 * acos(dot) > snap_angle) {
            drift_.rotation_filter.Reset();
            drift_.translation_filter.Reset();
        }
    }

    drift_.rotation = drift_.rotation_filter.Filter(instant_rotation, dt);
    drift_.translation = drift_.translation_filter.Filter(instant_translation, dt);
    drift_.valid = true;
}

auto ServerTrackedDeviceProvider::ApplyDrift(vr::DriverPose_t& pose) const -> void
{
    pose.qWorldFromDriverRotation = (drift_.rotation * VrQuat(pose.qWorldFromDriverRotation)).Normalized();

    VrVec3 translation = drift_.rotation * VrVec3(pose.vecWorldFromDriverTranslation) + drift_.translation;
    translation.CopyToArray(pose.vecWorldFromDriverTranslation);
}

auto ServerTrackedDeviceProvider::ReadDevicePose(uint32_t device_id, double prediction_seconds) -> TrackerPose
{
    if (device_id >= vr::k_unMaxTrackedDeviceCount)
        return {};

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr::VRServerDriverHost()->GetRawTrackedDevicePoses(static_cast<float>(prediction_seconds), poses, vr::k_unMaxTrackedDeviceCount);

    const auto& device_pose = poses[device_id];

    TrackerPose out = {};
    out.valid = device_pose.bPoseIsValid;
    if (out.valid) {
        out.rotation = VrQuat::FromMatrix(device_pose.mDeviceToAbsoluteTracking);
        out.position = VrVec3::FromMatrix(device_pose.mDeviceToAbsoluteTracking);
        out.velocity = device_pose.vVelocity;
        out.angular_velocity = device_pose.vAngularVelocity;
    }

    return out;
}

auto ServerTrackedDeviceProvider::UpdateHeadAlignment(const VrQuat& published_rotation, const VrVec3& published_position, const VrQuat& native_rotation, const VrVec3& native_position, double angular_speed) -> HeadAlignment
{
    VrQuat rotation = (native_rotation * published_rotation.Normalized().Conjugate()).Normalized();
    VrVec3 translation = native_position - rotation * published_position;

    constexpr double snap_angle = 5.0 / RadToDeg;
    constexpr double steady_speed = 0.30;

    if (alignment_filter_.primed && angular_speed < steady_speed && VrQuat::Angle(rotation, alignment_filter_.rotation) > snap_angle) {
        LOG("The space of the headset was turned by {:.1f} deg", VrQuat::Angle(rotation, alignment_filter_.rotation) * RadToDeg);
        alignment_filter_.Reset();
    }

    double dt = FilterStep(alignment_filter_.last_update, alignment_filter_.primed);
    alignment_filter_.primed = true;

    HeadAlignment alignment = {};
    alignment.valid = true;
    alignment.rotation = alignment_filter_.rotation_filter.Filter(rotation, dt);
    alignment.translation = alignment_filter_.translation_filter.Filter(translation, dt);
    alignment.published_rotation = published_rotation;
    alignment.angular_speed = angular_speed;
    alignment.time = Clock::now();

    alignment_filter_.rotation = alignment.rotation;

    head_alignment_.Store(alignment);
    return alignment;
}

auto ServerTrackedDeviceProvider::PublishNativeKinematics(vr::DriverPose_t& pose, const HeadAlignment& alignment) -> void
{
    VrQuat into_published = alignment.rotation.Conjugate();

    (into_published * VrVec3(pose.vecVelocity)).CopyToArray(pose.vecVelocity);
    (into_published * VrVec3(pose.vecAcceleration)).CopyToArray(pose.vecAcceleration);
    (into_published * VrVec3(pose.vecAngularVelocity)).CopyToArray(pose.vecAngularVelocity);
    (into_published * VrVec3(pose.vecAngularAcceleration)).CopyToArray(pose.vecAngularAcceleration);
}

auto ServerTrackedDeviceProvider::UpdateLayerSpace(const HeadAlignment& alignment, const vr::HmdMatrix34_t& rendered) -> VrQuat
{
    constexpr double enter_angle = 15.0 / RadToDeg;
    constexpr double leave_angle = 10.0 / RadToDeg;
    constexpr double steady_speed = 0.2;
    constexpr int required_mismatches = 20;

    std::scoped_lock lock(layer_space_mutex_);

    if (alignment.angular_speed > steady_speed || Clock::now() - alignment.time > std::chrono::milliseconds(100))
        return layer_space_.rotation;

    VrQuat difference = (alignment.published_rotation * VrQuat::FromMatrix(rendered).Normalized().Conjugate()).Normalized();
    VrQuat turn = difference.ProjectYaw();

    double tilt = VrQuat::Angle(difference, turn);
    if (tilt > enter_angle) {
        if (!layer_space_.reported_tilt) {
            layer_space_.reported_tilt = true;
            LOG("The rendered pose is tilted by {:.1f} deg from the published one, ignoring it", tilt * RadToDeg);
        }
        return layer_space_.rotation;
    }

    bool turned = VrQuat::Angle(turn, VrQuat::Identity) > (layer_space_.turned ? leave_angle : enter_angle);
    if (!turned)
        turn = VrQuat::Identity;

    if (VrQuat::Angle(turn, layer_space_.rotation) > leave_angle) {
        if (++layer_space_.mismatches >= required_mismatches) {
            LOG("The rendered pose is turned by {:.1f} deg from the published one", VrQuat::Angle(turn, VrQuat::Identity) * RadToDeg);

            layer_space_.mismatches = 0;
            layer_space_.turned = turned;
            layer_space_.rotation = turn;
        }
        return layer_space_.rotation;
    }

    layer_space_.mismatches = 0;
    if (layer_space_.turned)
        layer_space_.rotation = VrQuat::Slerp(layer_space_.rotation, turn, 0.05);

    return layer_space_.rotation;
}

auto ServerTrackedDeviceProvider::TransformSubmitLayerPose(const vr::HmdMatrix34_t& rendered, vr::HmdMatrix34_t& native) -> bool
{
    if (!hmd_tracker_.enabled)
        return false;

    HeadAlignment alignment = {};
    if (!head_alignment_.Load(alignment))
        return false;

    // Applied to the matrix rather than to a quaternion recovered from it: the rendered pose arrives
    // as floats, and the recovery's copysign branches are exactly where a nearly-degenerate basis
    // flips a component's sign.
    VrMat3 basis = (alignment.rotation * UpdateLayerSpace(alignment, rendered)).ToMatrix();

    // Rotation only - the translation column stays at the origin. The reprojection uses
    // orientation, and orientation is the part that survives a positional dropout; submitting a
    // position would put re-localisation steps into the view and tie the whole thing to tracking
    // that can go away.
    //
    // Built aside and assigned at the end, because callers pass the same matrix in and out.
    vr::HmdMatrix34_t out = {};
    for (int row = 0; row < 3; row++) {
        for (int column = 0; column < 3; column++) {
            double sum = 0.0;
            for (int k = 0; k < 3; k++)
                sum += basis.m[row][k] * rendered.m[k][column];

            out.m[row][column] = static_cast<float>(sum);
        }
    }

    native = out;
    return true;
}

auto ServerTrackedDeviceProvider::HandleDevicePoseUpdated(uint32_t device_id, vr::DriverPose_t& pose) -> bool
{
    if (!hmd_tracker_.enabled)
        return true;

    if (hmd_tracker_.hide_tracker && device_id == hmd_tracker_.tracker_id) {
        pose.deviceIsConnected = false;
        return true;
    }

    if (device_id == hmd_tracker_.hmd_id)
        OverrideHmdPose(device_id, pose);
    else if (device_id < slam_sync_.size() && slam_sync_[device_id] && drift_.valid)
        ApplyDrift(pose);

    return true;
}

auto ServerTrackedDeviceProvider::OverrideHmdPose(uint32_t device_id, vr::DriverPose_t& pose) -> void
{
    bool raw_usable = pose.poseIsValid && pose.deviceIsConnected;
    bool raw_valid = raw_usable && pose.result == vr::TrackingResult_Running_OK;

    VrQuat raw_rotation = VrQuat::Identity;
    VrVec3 raw_position = VrVec3::Zero;

    if (raw_usable) {
        WorldPoseOf(pose, raw_rotation, raw_position);
        LogWorldFromDriverChanges(device_id, pose);
    }

    auto container = vr::VRProperties()->TrackedDeviceToPropertyContainer(device_id);
    float display_frequency = vr::VRProperties()->GetFloatProperty(container, vr::Prop_DisplayFrequency_Float);

    double prediction_seconds = display_frequency > 0.0f ? (1.0 / display_frequency) * hmd_tracker_.prediction_time : 0.0;
    auto tracker = ReadDevicePose(hmd_tracker_.tracker_id, prediction_seconds);

    if (tracker.valid) {
        VrVec3 offset = tracker.rotation * hmd_tracker_.offset_translation;

        pose.qWorldFromDriverRotation = VrQuat::Identity;
        VrVec3::Zero.CopyToArray(pose.vecWorldFromDriverTranslation);

        pose.qDriverFromHeadRotation = VrQuat::Identity;
        VrVec3::Zero.CopyToArray(pose.vecDriverFromHeadTranslation);

        pose.qRotation = (tracker.rotation * hmd_tracker_.offset_rotation).Normalized();
        (tracker.position + offset).CopyToArray(pose.vecPosition);

        if (head_filter_.enabled) {
            double dt = FilterStep(head_filter_.last_update, head_filter_.valid);
            head_filter_.valid = true;

            pose.qRotation = head_filter_.rotation_filter.Filter(pose.qRotation, dt);
            head_filter_.translation_filter.Filter(pose.vecPosition, dt).CopyToArray(pose.vecPosition);
        }

        pose.poseIsValid = true;
        pose.deviceIsConnected = true;
        pose.result = vr::TrackingResult_Running_OK;
        pose.shouldApplyHeadModel = false;
        pose.poseTimeOffset = 0;

        if (raw_valid) {
            constexpr double max_linear_speed = 2.75;
            constexpr double max_angular_speed = 3.5;

            constexpr double steady_linear_speed = 0.15;
            constexpr double steady_angular_speed = 0.30;

            double linear_speed = tracker.velocity.Length();
            double angular_speed = tracker.angular_velocity.Length();

            if (!drift_.valid || (linear_speed < max_linear_speed && angular_speed < max_angular_speed))
                UpdateDrift(pose.qRotation, pose.vecPosition, raw_rotation, raw_position, linear_speed < steady_linear_speed && angular_speed < steady_angular_speed);
        }
    }
    else if (!hmd_tracker_.slam_fallback) {
        pose.qWorldFromDriverRotation = VrQuat::Identity;
        pose.qDriverFromHeadRotation = VrQuat::Identity;
        pose.qRotation = VrQuat::Identity;

        for (int i = 0; i < 3; i++) {
            pose.vecWorldFromDriverTranslation[i] = 0.0;
            pose.vecDriverFromHeadTranslation[i] = 0.0;
            pose.vecPosition[i] = 0.0;
            pose.vecVelocity[i] = 0.0;
            pose.vecAngularVelocity[i] = 0.0;
        }

        pose.poseIsValid = false;
        pose.deviceIsConnected = true;
        pose.result = vr::TrackingResult_Running_OutOfRange;
        pose.shouldApplyHeadModel = false;
        pose.poseTimeOffset = 0;
    }
    else if (drift_.valid) {
        ApplyDrift(pose);

        for (int i = 0; i < 3; i++) {
            pose.vecVelocity[i] = 0.0;
            pose.vecAngularVelocity[i] = 0.0;
            pose.vecAcceleration[i] = 0.0;
            pose.vecAngularAcceleration[i] = 0.0;
        }
    }

    // Both sides of the alignment, read off the one update that knows both: where the
    // headset says it is, and where we are about to tell SteamVR it is. Published as the
    // alignment rather than as a finished pose - SubmitLayer runs later, on another
    // thread, and a pose composed here would be frozen at the wrong instant.
    //
    // raw_usable, not raw_valid. Losing tracking loses position, not orientation - the IMU
    // keeps supplying that - and orientation is the whole of what the reprojection uses.
    // Gating on Running_OK would throw away a good rotation for the sake of a translation
    // that is never submitted.
    if (raw_usable && tracker.valid) {
        VrQuat published_rotation = VrQuat::Identity;
        VrVec3 published_position = VrVec3::Zero;
        WorldPoseOf(pose, published_rotation, published_position);

        auto alignment = UpdateHeadAlignment(published_rotation, published_position, raw_rotation, raw_position, tracker.angular_velocity.Length());
        PublishNativeKinematics(pose, alignment);
    }
}

// PublishNativeKinematics assumes qWorldFromDriverRotation is identity, because that
// field is zeroed before it runs. If the headset ever reports a rotated one, every
// velocity handed to vrserver is short by exactly that rotation - which is a
// prediction that leans off-axis, growing with head speed.
//
// Logged whenever it changes rather than once, so a headset that recenters mid-session
// says so instead of leaving us comparing builds. Universe id alongside it, since that
// is what was being forced when this started.
auto ServerTrackedDeviceProvider::LogWorldFromDriverChanges(uint32_t device_id, const vr::DriverPose_t& pose) -> void
{
    VrQuat world_from_driver(pose.qWorldFromDriverRotation);

    bool changed =
        fabs(world_from_driver.w - last_world_from_driver_.w) > 1e-6 ||
        fabs(world_from_driver.x - last_world_from_driver_.x) > 1e-6 ||
        fabs(world_from_driver.y - last_world_from_driver_.y) > 1e-6 ||
        fabs(world_from_driver.z - last_world_from_driver_.z) > 1e-6;

    if (!changed)
        return;

    last_world_from_driver_ = world_from_driver;

    double half_angle = acos(world_from_driver.w > 1.0 ? 1.0 : (world_from_driver.w < -1.0 ? -1.0 : world_from_driver.w));
    auto container = vr::VRProperties()->TrackedDeviceToPropertyContainer(device_id);

    LOG("HMD qWorldFromDriverRotation = [{:.6f} {:.6f} {:.6f} {:.6f}] ({:.3f} deg off identity), poseTimeOffset {:.3f} ms, universe {}",
        world_from_driver.w, world_from_driver.x, world_from_driver.y, world_from_driver.z,
        half_angle * 2.0 * RadToDeg,
        pose.poseTimeOffset * 1000.0,
        vr::VRProperties()->GetUint64Property(container, vr::Prop_CurrentUniverseId_Uint64));
}
