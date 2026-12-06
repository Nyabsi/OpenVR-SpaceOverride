// SPDX-License-Identifier: AGPL-3.0-only

#include "Calibration.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <core/Configuration.h>
#include <core/ipc/IPCClient.h>

CalibrationContext g_calibration;

static IPCClient g_driver;

struct Pose {
    Eigen::Matrix3d rot;
    Eigen::Vector3d trans;

    Pose() {}
    Pose(vr::HmdMatrix34_t hmd_matrix)
    {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++)
                rot(i, j) = hmd_matrix.m[i][j];
        }
        trans = Eigen::Vector3d(hmd_matrix.m[0][3], hmd_matrix.m[1][3], hmd_matrix.m[2][3]);
    }
};

struct Sample {
    Pose ref, target;
    bool valid = false;

    Sample() = default;
    Sample(Pose ref, Pose target) : ref(ref), target(target), valid(true) {}
};

struct DSample {
    bool valid;
    Eigen::Vector3d ref, target;
};

static auto RotationVector(const Eigen::Matrix3d& rot) -> Eigen::Vector3d
{
    Eigen::AngleAxisd aa(rot);
    return aa.angle() * aa.axis();
}

static auto AngleFromRotationMatrix3(const Eigen::Matrix3d& rot) -> double
{
    double c = (rot(0, 0) + rot(1, 1) + rot(2, 2) - 1.0) / 2.0;
    return acos(std::clamp(c, -1.0, 1.0));
}

static auto GetDeviceSerial(uint32_t id) -> std::string
{
    char serial[vr::k_unMaxPropertyStringSize] = {};
    vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, serial, vr::k_unMaxPropertyStringSize);
    return std::string(serial);
}

static auto GetDeviceTrackingSystem(uint32_t id) -> std::string
{
    char system[vr::k_unMaxPropertyStringSize] = {};
    vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, system, vr::k_unMaxPropertyStringSize);
    return std::string(system);
}

static auto GetDeviceModelNumber(uint32_t id) -> std::string
{
    char model[vr::k_unMaxPropertyStringSize] = {};
    vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, model, vr::k_unMaxPropertyStringSize);
    return std::string(model);
}

struct ModelScaleEntry {
    const char* pattern;
    double scale;
};

static const ModelScaleEntry ModelScales[] = {
    { "tundra tracker", 0.9969 },      // Tundra Tracker
    { "vive tracker 3.0 mv", 1.0034 }, // HTC Vive Tracker 3.0
    { "vive tracker mv", 1.00585 },    // HTC Vive Tracker 1.0 / 2018
};

// Known geometry corrections, by model number. Anything not listed - a SlimeVR, PICO or any other
// tracker - gets 1.0, which is not a fallback so much as the honest answer: the calibration fits a
// scale from motion anyway, and this table only exists to pre-empt the handful of models whose
// reported geometry is known to be off.
static auto GetTrackerModelScale(uint32_t id) -> double
{
    if (id == vr::k_unTrackedDeviceIndexInvalid)
        return 1.0;

    std::string model = GetDeviceModelNumber(id);
    std::transform(model.begin(), model.end(), model.begin(), [](unsigned char c) { return static_cast<char>(tolower(c)); });

    for (auto& entry : ModelScales) {
        if (model.find(entry.pattern) != std::string::npos)
            return entry.scale;
    }

    return 1.0;
}

static auto DeltaRotationSamples(Sample s1, Sample s2) -> DSample
{
    // Difference in rotation between samples.
    auto dref = s1.ref.rot * s2.ref.rot.transpose();
    auto dtarget = s1.target.rot * s2.target.rot.transpose();

    // When stuck together, the two tracked objects rotate as a pair,
    // therefore their axes of rotation must be equal between any given pair of samples.
    DSample ds;
    ds.ref = RotationVector(dref);
    ds.target = RotationVector(dtarget);

    // Reject samples that were too close to each other.
    auto ref_a = AngleFromRotationMatrix3(dref);
    auto target_a = AngleFromRotationMatrix3(dtarget);
    ds.valid = ref_a > 0.4 && target_a > 0.4 && ds.ref.norm() > 0.01 && ds.target.norm() > 0.01;

    return ds;
}

static auto CalibrateRotation(const std::vector<Sample>& samples) -> std::optional<Eigen::Vector3d>
{
    std::vector<DSample> deltas;

    for (size_t i = 0; i < samples.size(); i++) {
        for (size_t j = 0; j < i; j++) {
            auto delta = DeltaRotationSamples(samples[i], samples[j]);
            if (delta.valid)
                deltas.push_back(delta);
        }
    }

    if (deltas.size() < samples.size())
        return std::nullopt;

    Eigen::MatrixXd ref_points(deltas.size(), 3), target_points(deltas.size(), 3);

    for (size_t i = 0; i < deltas.size(); i++) {
        ref_points.row(i) = deltas[i].ref;
        target_points.row(i) = deltas[i].target;
    }

    auto cross_cv = ref_points.transpose() * target_points;

    Eigen::BDCSVD<Eigen::MatrixXd> bdcsvd;
    auto svd = bdcsvd.compute(cross_cv, Eigen::ComputeThinU | Eigen::ComputeThinV);

    Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
    if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0)
        i(2, 2) = -1;

    Eigen::Matrix3d rot = svd.matrixV() * i * svd.matrixU().transpose();
    rot.transposeInPlace();

    Eigen::Vector3d euler = rot.eulerAngles(2, 1, 0) * 180.0 / EIGEN_PI;

    return euler;
}

static auto CalibrateTranslation(const std::vector<Sample>& samples, const Eigen::Matrix3d& rotation, double scale) -> Eigen::Vector3d
{
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> deltas;

    for (size_t i = 0; i < samples.size(); i++) {
        Sample s_i = samples[i];
        s_i.target.rot = rotation * s_i.target.rot;
        s_i.target.trans = scale * (rotation * s_i.target.trans);

        for (size_t j = 0; j < i; j++) {
            Sample s_j = samples[j];
            s_j.target.rot = rotation * s_j.target.rot;
            s_j.target.trans = scale * (rotation * s_j.target.trans);

            auto q_ai = s_i.ref.rot.transpose();
            auto q_aj = s_j.ref.rot.transpose();
            auto d_qa = q_aj - q_ai;
            auto ca = q_aj * (s_j.ref.trans - s_j.target.trans) - q_ai * (s_i.ref.trans - s_i.target.trans);
            deltas.push_back(std::make_pair(ca, d_qa));

            auto q_bi = s_i.target.rot.transpose();
            auto q_bj = s_j.target.rot.transpose();
            auto d_qb = q_bj - q_bi;
            auto cb = q_bj * (s_j.ref.trans - s_j.target.trans) - q_bi * (s_i.ref.trans - s_i.target.trans);
            deltas.push_back(std::make_pair(cb, d_qb));
        }
    }

    Eigen::VectorXd constants(deltas.size() * 3);
    Eigen::MatrixXd coefficients(deltas.size() * 3, 3);

    for (size_t i = 0; i < deltas.size(); i++) {
        for (int axis = 0; axis < 3; axis++) {
            constants(i * 3 + axis) = deltas[i].first(axis);
            coefficients.row(i * 3 + axis) = deltas[i].second.row(axis);
        }
    }

    Eigen::Vector3d trans = coefficients.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(constants);
    auto transcm = trans * 100.0;

    return transcm;
}

static const double AxisVarianceThreshold = 0.0005;

static const double MinSampleAngle = 0.035;

static const double GoodResidual = 0.005;

static auto SecondAxisVariance(const std::vector<Sample>& samples) -> double
{
    std::vector<Eigen::Vector4d> points;
    points.reserve(samples.size());
    Eigen::Vector4d mean = Eigen::Vector4d::Zero();

    for (auto& sample : samples) {
        Eigen::Quaterniond q(sample.target.rot);
        if (q.w() < 0)
            q.coeffs() = -q.coeffs();

        Eigen::Vector4d point(q.w(), q.x(), q.y(), q.z());
        mean += point;
        points.push_back(point);
    }

    if (points.empty())
        return 0.0;

    mean /= static_cast<double>(points.size());

    Eigen::Matrix4d cov = Eigen::Matrix4d::Zero();
    for (auto& point : points) {
        Eigen::Vector4d d = point - mean;
        cov += d * d.transpose();
    }
    cov /= static_cast<double>(points.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(cov);
    return solver.eigenvalues()(1);
}

static auto ComputeRefToTargetOffset(const std::vector<Sample>& samples, const Eigen::Matrix3d& cal_rot, const Eigen::Vector3d& cal_trans, double cal_scale) -> Eigen::Vector3d
{
    Eigen::Vector3d accum = Eigen::Vector3d::Zero();

    for (auto& sample : samples)
        accum += sample.ref.rot.transpose() * (cal_scale * (cal_rot * sample.target.trans) + cal_trans - sample.ref.trans);

    return accum / static_cast<double>(samples.size());
}

static auto RetargetingErrorRMS(
    const std::vector<Sample>& samples, const Eigen::Vector3d& hmd_to_target_pos, const Eigen::Matrix3d& cal_rot, const Eigen::Vector3d& cal_trans, double cal_scale) -> double
{
    double accum = 0;

    for (auto& sample : samples)
        accum += (cal_scale * (cal_rot * sample.target.trans) + cal_trans - (sample.ref.rot * hmd_to_target_pos + sample.ref.trans)).squaredNorm();

    return sqrt(accum / static_cast<double>(samples.size()));
}

static auto CollectSample(const CalibrationContext& ctx) -> Sample
{
    const vr::TrackedDevicePose_t& reference = ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd];
    const vr::TrackedDevicePose_t& target = ctx.device_poses[ctx.target_id];

    if (!reference.bPoseIsValid || !target.bPoseIsValid || target.eTrackingResult != vr::TrackingResult_Running_OK)
        return Sample();

    return Sample(Pose(reference.mDeviceToAbsoluteTracking), Pose(target.mDeviceToAbsoluteTracking));
}

auto InitCalibrator() -> void
{
    g_driver.Connect();
}

auto BeginOffsetEditing(CalibrationContext& ctx) -> void
{
    Eigen::Quaterniond q(ctx.relative_rotation.w, ctx.relative_rotation.x, ctx.relative_rotation.y, ctx.relative_rotation.z);
    q.normalize();

    ctx.offset_rotation_euler = q.toRotationMatrix().eulerAngles(2, 1, 0) * 180.0 / EIGEN_PI;

    for (int i = 0; i < 3; i++)
        ctx.offset_translation_cm(i) = ctx.relative_translation.v[i] * 100.0;
}

auto ApplyOffsetEditing(CalibrationContext& ctx) -> void
{
    Eigen::Vector3d euler = ctx.offset_rotation_euler * EIGEN_PI / 180.0;

    Eigen::Quaterniond q =
        Eigen::AngleAxisd(euler(0), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(euler(1), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(euler(2), Eigen::Vector3d::UnitX());
    q.normalize();

    ctx.relative_rotation.w = q.w();
    ctx.relative_rotation.x = q.x();
    ctx.relative_rotation.y = q.y();
    ctx.relative_rotation.z = q.z();

    for (int i = 0; i < 3; i++)
        ctx.relative_translation.v[i] = ctx.offset_translation_cm(i) * 0.01;

    ctx.valid_relative_offset = true;
}

auto SendOneEuroParams() -> void
{
    protocol::Request req(protocol::RequestType_SetOneEuro);
    req.set_one_euro.head_enabled = g_calibration.head_filter_enabled;
    req.set_one_euro.head = g_calibration.head_filter_params;
    req.set_one_euro.drift = g_calibration.drift_filter_params;
    g_driver.SendBlocking(req);
}

static auto SendHmdTrackerCommand(uint32_t hmd_id, uint32_t tracker_id, bool enabled) -> void
{
    protocol::Request req(protocol::RequestType_SetHmdTracker);
    req.set_hmd_tracker.hmd_id = hmd_id;
    req.set_hmd_tracker.tracker_id = tracker_id;
    req.set_hmd_tracker.enabled = enabled;
    req.set_hmd_tracker.slam_fallback = g_calibration.fallback_to_slam;
    req.set_hmd_tracker.prediction_time = g_calibration.prediction_time;
    req.set_hmd_tracker.hide_tracker = g_calibration.hide_hmd_tracker;
    req.set_hmd_tracker.offset_rotation = g_calibration.relative_rotation;
    req.set_hmd_tracker.offset_translation = g_calibration.relative_translation;
    g_driver.SendBlocking(req);
}

// https://stackoverflow.com/questions/12374087/average-of-multiple-quaternions/27410865
static auto ComputeRelativeOffset(CalibrationContext& ctx, const std::vector<Sample>& samples, const Eigen::Matrix3d& cal_rot, const Eigen::Vector3d& cal_trans, double cal_scale)
    -> void
{
    if (samples.empty())
        return;

    Eigen::Matrix4d quat_accum = Eigen::Matrix4d::Zero();
    Eigen::Vector3d trans_accum = Eigen::Vector3d::Zero();

    for (auto& sample : samples) {
        Eigen::Matrix3d tracker_rot = cal_rot * sample.target.rot;
        Eigen::Vector3d tracker_trans = cal_scale * (cal_rot * sample.target.trans) + cal_trans;

        Eigen::Matrix3d offset_rot = tracker_rot.transpose() * sample.ref.rot;
        Eigen::Vector3d offset_trans = tracker_rot.transpose() * (sample.ref.trans - tracker_trans);

        Eigen::Quaterniond q(offset_rot);
        Eigen::Vector4d v(q.w(), q.x(), q.y(), q.z());
        quat_accum += v * v.transpose();
        trans_accum += offset_trans;
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(quat_accum);
    Eigen::Vector4d avg = solver.eigenvectors().col(3).normalized();

    Eigen::Quaterniond q(avg(0), avg(1), avg(2), avg(3));
    q.normalize();
    if (q.w() < 0)
        q.coeffs() = -q.coeffs();

    trans_accum /= static_cast<double>(samples.size());

    ctx.relative_rotation.w = q.w();
    ctx.relative_rotation.x = q.x();
    ctx.relative_rotation.y = q.y();
    ctx.relative_rotation.z = q.z();
    ctx.relative_translation.v[0] = trans_accum.x();
    ctx.relative_translation.v[1] = trans_accum.y();
    ctx.relative_translation.v[2] = trans_accum.z();
    ctx.valid_relative_offset = true;
}

static_assert(vr::k_unTrackedDeviceIndex_Hmd == 0, "HMD index expected to be 0");

struct NativeBoundary {
    bool valid = false;
    Pose standing_center;
    std::vector<vr::HmdQuad_t> geometry;
    vr::HmdVector2_t play_space_size = {};
};

static NativeBoundary g_native_boundary;
static std::optional<uint64_t> g_written_universe;

static auto GetCurrentUniverse() -> uint64_t
{
    return vr::VRSystem()->GetUint64TrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_CurrentUniverseId_Uint64);
}

static auto CaptureNativeBoundary(const CalibrationContext& ctx) -> void
{
    if (g_written_universe == GetCurrentUniverse())
        return;

    vr::HmdMatrix34_t matrix = {};
    vr::VRChaperoneSetup()->RevertWorkingCopy();

    if (!vr::VRChaperoneSetup()->GetWorkingStandingZeroPoseToRawTrackingPose(&matrix)) {
        matrix = {};
        matrix.m[0][0] = matrix.m[1][1] = matrix.m[2][2] = 1.0f;
    }

    Pose standing_center(matrix);

    Pose ours(ctx.chaperone.standing_center);
    if (ctx.chaperone.valid && (ours.trans - standing_center.trans).norm() < 0.001 && (ours.rot - standing_center.rot).norm() < 0.001) {
        g_written_universe = GetCurrentUniverse();
        return;
    }

    g_native_boundary.valid = true;
    g_native_boundary.standing_center = standing_center;

    uint32_t quad_count = 0;
    vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &quad_count);

    g_native_boundary.geometry.resize(quad_count);
    if (quad_count > 0)
        vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(g_native_boundary.geometry.data(), &quad_count);

    float* size = g_native_boundary.play_space_size.v;
    if (!vr::VRChaperone()->GetPlayAreaSize(&size[0], &size[1]) || size[0] < 0.5f || size[1] < 0.5f)
        g_native_boundary.play_space_size = { 2.0f, 2.0f };
}

static auto GetYaw(const Eigen::Matrix3d& rot) -> double
{
    return atan2(rot(0, 2), rot(2, 2));
}

static auto SetStandingCenter(CalibrationContext& ctx, double yaw, const Eigen::Vector3d& position) -> void
{
    Eigen::Matrix3d rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()).toRotationMatrix();

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++)
            ctx.chaperone.standing_center.m[i][j] = static_cast<float>(rot(i, j));
        ctx.chaperone.standing_center.m[i][3] = static_cast<float>(position(i));
    }

    ctx.chaperone.tracking_system = ctx.target_tracking_system;
    ctx.chaperone.valid = true;
}

static auto AlignBoundary(CalibrationContext& ctx, const std::vector<Sample>& samples, const Eigen::Matrix3d& cal_rot) -> bool
{
    if (!g_native_boundary.valid)
        return false;

    Eigen::Vector3d offset(ctx.relative_translation.v[0], ctx.relative_translation.v[1], ctx.relative_translation.v[2]);
    Eigen::Vector3d native_head = Eigen::Vector3d::Zero();
    Eigen::Vector3d head = Eigen::Vector3d::Zero();

    for (auto& sample : samples) {
        native_head += sample.ref.trans;
        head += sample.target.rot * offset + sample.target.trans;
    }

    native_head /= static_cast<double>(samples.size());
    head /= static_cast<double>(samples.size());

    const Pose& native = g_native_boundary.standing_center;
    double native_yaw = GetYaw(native.rot);
    double yaw = GetYaw(cal_rot.transpose() * native.rot);

    Eigen::Vector3d head_in_room = Eigen::AngleAxisd(-native_yaw, Eigen::Vector3d::UnitY()) * (native_head - native.trans);
    Eigen::Vector3d position = head - Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()) * head_in_room;

    ctx.chaperone.geometry = g_native_boundary.geometry;
    ctx.chaperone.play_space_size = g_native_boundary.play_space_size;
    SetStandingCenter(ctx, yaw, position);

    return true;
}

static auto ApplyChaperoneBounds(CalibrationContext& ctx) -> void
{
    if (!ctx.chaperone.valid)
        return;

    CaptureNativeBoundary(ctx);
    g_written_universe = GetCurrentUniverse();

    // Hiding the preview first because a stale one survives the revert otherwise.
    vr::VRChaperoneSetup()->HideWorkingSetPreview();
    vr::VRChaperoneSetup()->RevertWorkingCopy();

    // Not called at all when there is nothing to set. Handing it a null pointer with a count of
    // zero is asking an API to be careful about something it has no reason to expect, and an empty
    // boundary is the normal case here rather than a rare one.
    if (!ctx.chaperone.geometry.empty())
        vr::VRChaperoneSetup()->SetWorkingCollisionBoundsInfo(&ctx.chaperone.geometry[0], static_cast<uint32_t>(ctx.chaperone.geometry.size()));
    vr::VRChaperoneSetup()->SetWorkingStandingZeroPoseToRawTrackingPose(&ctx.chaperone.standing_center);
    vr::VRChaperoneSetup()->SetWorkingPlayAreaSize(ctx.chaperone.play_space_size.v[0], ctx.chaperone.play_space_size.v[1]);

    vr::VRChaperoneSetup()->CommitWorkingCopy(vr::EChaperoneConfigFile_Live);

    // Reverting straight after committing is not a no-op: the commit pushes the working copy out to
    // live, and the revert pulls live back in, which is what makes everything downstream pick the
    // new bounds up. Without it the record on disk is right and nothing acts on it - which is what
    // people work around by hand, toggling chaperone settings until the boundary appears.
    //
    // Technique from OpenVR-AdvancedSettings (GPL-3.0), MoveCenterTabController::updateChaperoneResetData.
    vr::VRChaperoneSetup()->RevertWorkingCopy();
}

// The headset reports a fresh universe id every session - measured directly in the driver log, a
// different one each launch - so a boundary saved against one is looked up next time under a key
// that never existed again. The profile is therefore the master copy, and SteamVR's per-universe
// record is written from it.
//
// Nothing here listens to chaperone events, deliberately. Committing raises the same events the
// user finishing room setup raises, so reacting to them means reacting to ourselves: read our own
// bounds back, write them out, raise the events again. That oscillates between two standing poses
// rather than settling, which is visible as the floor flicking between two heights. Writing on our
// own state transition instead cannot feed back, because nothing SteamVR reports can trigger it.
static auto UpdateBoundary(CalibrationContext& ctx, bool override_active) -> void
{
    if (!ctx.enabled) {
        ctx.chaperone.applied_for_override = false;
        return;
    }

    // Written on the transition into an active override, into whichever universe SteamVR is in at
    // that moment. Not once per session and not tied to any particular id: the headset generates a
    // new universe each launch, so there is nothing stable to key on and nothing to be gained by
    // arguing with it - the record just goes wherever we are.
    if (ctx.state != CalibrationState_None)
        return;

    if (!override_active) {
        ctx.chaperone.applied_for_override = false;
    }
    else if (!ctx.chaperone.applied_for_override && ctx.chaperone.valid) {
        ctx.chaperone.applied_for_override = true;
        ApplyChaperoneBounds(ctx);
    }
}

static auto ScanAndApplyProfile(CalibrationContext& ctx) -> void
{
    char buffer[vr::k_unMaxPropertyStringSize];
    ctx.enabled = ctx.valid_profile;

    if (ctx.enabled) {
        ctx.target_id = vr::k_unTrackedDeviceIndexInvalid;
        if (!ctx.tracker_serial.empty()) {
            for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
                if (vr::VRSystem()->GetTrackedDeviceClass(id) == vr::TrackedDeviceClass_Invalid)
                    continue;
                if (GetDeviceSerial(id) == ctx.tracker_serial) {
                    ctx.target_id = id;
                    break;
                }
            }
        }
    }

    ctx.override_active = ctx.enabled && ctx.valid_relative_offset && ctx.target_id != vr::k_unTrackedDeviceIndexInvalid;

    // Seeded once, with the headset's own system. Whatever else is present, that one is genuinely in
    // the space the correction maps out of.
    std::string hmd_system = GetDeviceTrackingSystem(vr::k_unTrackedDeviceIndex_Hmd);

    if (ctx.synced_systems.empty() && !hmd_system.empty())
        ctx.synced_systems.push_back(hmd_system);

    for (uint32_t id = 0; ctx.override_active && id < vr::k_unMaxTrackedDeviceCount; ++id) {
        auto device_class = vr::VRSystem()->GetTrackedDeviceClass(id);
        if (device_class == vr::TrackedDeviceClass_Invalid)
            continue;

        bool sync = ctx.continuous_sync && id != vr::k_unTrackedDeviceIndex_Hmd && device_class != vr::TrackedDeviceClass_TrackingReference;

        if (sync) {
            vr::ETrackedPropertyError err = vr::TrackedProp_Success;
            vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize, &err);

            std::string system = err == vr::TrackedProp_Success ? std::string(buffer) : std::string();

            // The target's own devices are excluded whatever the list says - they are already in the
            // space everything else is being corrected into.
            sync = !system.empty() && system != ctx.target_tracking_system && ctx.IsSystemSynced(system);
        }

        protocol::Request req(protocol::RequestType_SetSlamSync);
        req.set_slam_sync = { id, sync };
        g_driver.SendBlocking(req);
    }

    if (ctx.override_active)
        SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, ctx.target_id, true);
    else
        SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

    SendOneEuroParams();

    UpdateBoundary(ctx, ctx.override_active);
}

static constexpr double Pi = std::numbers::pi;
static constexpr double HalfPi = Pi / 2.0;

// How far a device's tracked origin sits above the surface it is resting on. Empirical per model,
// and different depending on which way up it is, because the origin is not centred in the shell.
//
// Only the two that are actually known. Anything else measures its raw origin, which is a couple of
// centimetres off and silently so - StartFloorFix says as much rather than pretending otherwise.
static auto FloorModelOffset(uint32_t device_id, bool face_up, double& offset) -> bool
{
    char type[64] = {};
    auto err = vr::TrackedProp_Success;
    vr::VRSystem()->GetStringTrackedDeviceProperty(device_id, vr::Prop_ControllerType_String, type, sizeof(type), &err);

    if (err != vr::TrackedProp_Success)
        return false;

    if (!strcmp(type, "vive_controller")) {
        offset = face_up ? 0.0064 : 0.0316;
        return true;
    }

    if (!strcmp(type, "knuckles")) {
        offset = face_up ? 0.0311 : 0.034;
        return true;
    }

    return false;
}

static auto AccumulateFloorSample(CalibrationContext::FloorFix::Candidate& c, uint32_t id, const vr::TrackedDevicePose_t& pose) -> void
{
    if (id == vr::k_unTrackedDeviceIndexInvalid)
        return;
    if (!pose.bPoseIsValid || !pose.bDeviceIsConnected || pose.eTrackingResult != vr::TrackingResult_Running_OK)
        return;

    const auto& m = pose.mDeviceToAbsoluteTracking.m;
    double roll = atan2(static_cast<double>(m[1][0]), static_cast<double>(m[1][1]));

    c.id = id;

    if (c.samples == 0) {
        c.y = m[1][3];
        c.roll = roll;
    }
    else {
        c.y += (static_cast<double>(m[1][3]) - c.y) / (c.samples + 1);

        // Averaged as an angle, not a number: a controller sitting near the wrap point would
        // otherwise average to roughly the opposite of where it is.
        double diff = roll - c.roll;
        if (diff > Pi)
            diff -= 2.0 * Pi;
        else if (diff < -Pi)
            diff += 2.0 * Pi;

        c.roll += diff / (c.samples + 1);
        if (c.roll > Pi)
            c.roll -= 2.0 * Pi;
        else if (c.roll < -Pi)
            c.roll += 2.0 * Pi;
    }

    c.samples++;
}

auto StartFloorFix(CalibrationContext& ctx) -> void
{
    auto& fix = ctx.floor_fix;

    fix.Reset();

    if (!ctx.override_active) {
        fix.state = FloorFixState_Failed;
        fix.message = "The override has to be active to calibrate the floor.";
        return;
    }

    fix.state = FloorFixState_Measuring;
    fix.sample_start = std::chrono::steady_clock::now();
    fix.seconds_left = fix.SampleSeconds;
}

static auto UpdateFloorFix(CalibrationContext& ctx) -> void
{
    auto& fix = ctx.floor_fix;

    if (fix.state != FloorFixState_Measuring)
        return;

    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - fix.sample_start).count();

    int left = fix.SampleSeconds - static_cast<int>(elapsed / 1000);
    fix.seconds_left = left > 0 ? left : 0;

    uint32_t left_id = vr::VRSystem()->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
    uint32_t right_id = vr::VRSystem()->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);

    if (left_id != vr::k_unTrackedDeviceIndexInvalid)
        AccumulateFloorSample(fix.left, left_id, ctx.device_poses[left_id]);
    if (right_id != vr::k_unTrackedDeviceIndexInvalid)
        AccumulateFloorSample(fix.right, right_id, ctx.device_poses[right_id]);

    if (elapsed < fix.SampleSeconds * 1000)
        return;

    // Decided at the end, on the averages, rather than on whichever happened to be lower at the
    // first frame - which is how the hand still being lowered wins over the one already down.
    const CalibrationContext::FloorFix::Candidate* chosen = nullptr;

    if (fix.left.samples > 0 && fix.right.samples > 0)
        chosen = fix.left.y < fix.right.y ? &fix.left : &fix.right;
    else if (fix.left.samples > 0)
        chosen = &fix.left;
    else if (fix.right.samples > 0)
        chosen = &fix.right;

    if (!chosen) {
        fix.state = FloorFixState_Failed;
        fix.message = "No tracked controller found, make sure it's turned on and visible.";
        return;
    }

    fix.reference_device = chosen->id;

    bool face_up = fabs(chosen->roll) <= HalfPi;
    bool known = FloorModelOffset(fix.reference_device, face_up, fix.model_offset);

    // device_poses are sampled in TrackingUniverseRawAndUncalibrated, and the standing pose is the
    // standing origin expressed in that same raw space - so the floor is simply where the device
    // is, less however far its origin sits above the surface it is lying on.
    double floor_y = chosen->y - fix.model_offset;

    // No quads. The universe needs a chaperone record so SteamVR treats it as calibrated and stops
    // asking for room setup - which is the part that takes SteamVR down on these headsets - but a
    // boundary we invented would be walls that are not there. An empty one is a real answer: the
    // record exists, the play space is defined, and nothing is drawn.
    if (!ctx.chaperone.valid) {
        Pose head(ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking);

        ctx.chaperone.geometry.clear();
        ctx.chaperone.play_space_size = { 2.0f, 2.0f };
        SetStandingCenter(ctx, GetYaw(head.rot), head.trans);
    }

    // Assigned, not accumulated. The measurement is an absolute height in raw space, so adding it
    // to whatever was already there would double the correction every time this is run.
    ctx.chaperone.standing_center.m[1][3] = static_cast<float>(floor_y);

    SaveProfile(ctx);
    ApplyChaperoneBounds(ctx);

    fix.state = FloorFixState_Done;
    fix.message = known ? "The floor is calibrated." : "The floor is calibrated, but it can be a few centimetres off with this controller. Adjust the height if it is.";
}

static std::vector<Sample> g_collected_samples;

auto StartCalibration(CalibrationContext& ctx, uint32_t tracker_id) -> void
{
    CaptureNativeBoundary(ctx);
    SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

    ctx.target_id = tracker_id;
    ctx.state = CalibrationState_Sampling;
    ctx.override_active = false;
    ctx.sample_progress = 0;
    ctx.sample_target = static_cast<int>(ctx.SampleCount());
    ctx.message.clear();
    ctx.floor_fix.Reset();
    g_collected_samples.clear();
}

auto CancelCalibration(CalibrationContext& ctx) -> void
{
    ctx.state = CalibrationState_None;
    ctx.time_last_scan = 0.0;
    ctx.message.clear();
    g_collected_samples.clear();
}

auto RemoveCalibration(CalibrationContext& ctx) -> void
{
    CaptureNativeBoundary(ctx);
    SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

    if (g_native_boundary.valid && g_written_universe == GetCurrentUniverse()) {
        ctx.chaperone.geometry = g_native_boundary.geometry;
        ctx.chaperone.play_space_size = g_native_boundary.play_space_size;
        SetStandingCenter(ctx, GetYaw(g_native_boundary.standing_center.rot), g_native_boundary.standing_center.trans);
        ApplyChaperoneBounds(ctx);
        g_written_universe.reset();
    }

    ctx.Clear();
    ctx.override_active = false;
    ctx.message.clear();
    ctx.floor_fix.Reset();
    SaveProfile(ctx);
}

static auto UpdateCalibration(CalibrationContext& ctx) -> void
{
    auto& samples = g_collected_samples;

    auto sample = CollectSample(ctx);
    if (!sample.valid)
        return;

    if (!samples.empty() && AngleFromRotationMatrix3(sample.ref.rot * samples.back().ref.rot.transpose()) < MinSampleAngle)
        return;

    samples.push_back(sample);

    ctx.sample_progress = static_cast<int>(samples.size());
    ctx.sample_target = static_cast<int>(ctx.SampleCount());

    if (samples.size() < ctx.SampleCount())
        return;

    auto rotation = CalibrateRotation(samples);
    if (!rotation.has_value() || SecondAxisVariance(samples) < AxisVarianceThreshold) {
        ctx.message = "Look further around, and also up and down instead of just side to side.";
        samples.erase(samples.begin(), samples.begin() + samples.size() / 4);
        return;
    }

    Eigen::Vector3d euler_rad = rotation.value() * EIGEN_PI / 180.0;
    Eigen::Matrix3d cal_rot = (
        Eigen::AngleAxisd(euler_rad(0), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(euler_rad(1), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(euler_rad(2), Eigen::Vector3d::UnitX())
    ).toRotationMatrix();

    double cal_scale = 1.0;
    Eigen::Vector3d cal_trans = CalibrateTranslation(samples, cal_rot, cal_scale);
    Eigen::Vector3d cal_trans_m = cal_trans * 0.01;

    Eigen::Vector3d hmd_to_target = ComputeRefToTargetOffset(samples, cal_rot, cal_trans_m, cal_scale);
    double rms_error = RetargetingErrorRMS(samples, hmd_to_target, cal_rot, cal_trans_m, cal_scale);

    // TODO: this is an problem for future considering automatic calibration fixing.
    if (rms_error > 0.1) {
        CancelCalibration(ctx);
        ctx.message = "The result was too noisy to trust - make sure this is the tracker on your headset, that it's firmly attached, and move more slowly.";
        return;
    }

    ctx.calibrated_rotation = rotation.value();
    ctx.calibrated_translation = cal_trans;
    ctx.calibrated_scale = cal_scale;
    ctx.target_model_scale = GetTrackerModelScale(ctx.target_id);
    ctx.target_tracking_system = GetDeviceTrackingSystem(ctx.target_id);
    ctx.hmd_serial = GetDeviceSerial(vr::k_unTrackedDeviceIndex_Hmd);
    ctx.tracker_serial = GetDeviceSerial(ctx.target_id);

    ComputeRelativeOffset(ctx, samples, cal_rot, cal_trans_m, cal_scale);

    if (!ctx.chaperone.valid || ctx.chaperone.tracking_system != ctx.target_tracking_system) {
        ctx.chaperone.valid = false;

        if (AlignBoundary(ctx, samples, cal_rot)) {
            ctx.floor_fix.state = FloorFixState_Done;
            ctx.floor_fix.message = "The floor was taken from your headset, calibrate it if it feels off.";
        }
    }

    ctx.valid_profile = true;
    SaveProfile(ctx);

    CancelCalibration(ctx);
    ctx.chaperone.applied_for_override = false;

    if (rms_error > GoodResidual) {
        char buf[256];
        snprintf(buf, sizeof buf, "Calibrated, but it may be up to %.0f mm off. Recalibrate while moving more slowly if it doesn't feel right.", rms_error * 1000.0);
        ctx.message = buf;
    }
}

auto CalibrationTick(double time) -> void
{
    if (!vr::VRSystem())
        return;

    auto& ctx = g_calibration;
    if ((time - ctx.time_last_tick) < 0.05)
        return;

    ctx.time_last_tick = time;
    vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0.0f, ctx.device_poses, vr::k_unMaxTrackedDeviceCount);

    UpdateFloorFix(ctx);

    if (ctx.state == CalibrationState_Sampling) {
        UpdateCalibration(ctx);
        return;
    }

    double scan_interval = ctx.state == CalibrationState_Editing ? 0.1 : 1.0;

    if ((time - ctx.time_last_scan) >= scan_interval) {
        ScanAndApplyProfile(ctx);
        ctx.time_last_scan = time;
    }
}

auto StandingHeight(const CalibrationContext& ctx) -> double
{
    const auto& m = ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking.m;
    return static_cast<double>(m[1][3]) - static_cast<double>(ctx.chaperone.standing_center.m[1][3]);
}

auto AdjustHeight(CalibrationContext& ctx, double delta_meters) -> void
{
    // The head is where it is, so a height that reads wrong means the floor is in the wrong place -
    // and raising the reported height means lowering the floor.
    ctx.chaperone.standing_center.m[1][3] -= static_cast<float>(delta_meters);

    SaveProfile(ctx);
    ApplyChaperoneBounds(ctx);
}
