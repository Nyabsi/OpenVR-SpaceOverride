// SPDX-License-Identifier: AGPL-3.0-only

#include "Calibration.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <numbers>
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

struct DetectionState {
    std::vector<uint32_t> candidates;
    std::vector<std::vector<double>> candidate_speeds;
    std::vector<double> hmd_speeds;
    std::vector<Eigen::Matrix3d> prev_rot; // [0] = HMD, [i+1] = candidates[i]
    bool have_prev = false;
    double prev_time = 0;

    auto Clear() -> void
    {
        candidates.clear();
        candidate_speeds.clear();
        hmd_speeds.clear();
        prev_rot.clear();
        have_prev = false;
        prev_time = 0;
    }
};

static DetectionState g_detection;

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

static auto AngularSpeedBetween(const Eigen::Matrix3d& cur, const Eigen::Matrix3d& prev, double dt) -> double
{
    Eigen::Matrix3d delta = cur * prev.transpose();
    double c = (delta(0, 0) + delta(1, 1) + delta(2, 2) - 1.0) / 2.0;
    if (c > 1.0)
        c = 1.0;
    if (c < -1.0)
        c = -1.0;
    return acos(c) / dt;
}

static auto PearsonCorrelation(const std::vector<double>& a, const std::vector<double>& b) -> double
{
    if (a.size() != b.size() || a.empty())
        return 0.0;

    double mean_a = 0, mean_b = 0;
    for (size_t i = 0; i < a.size(); i++) {
        mean_a += a[i];
        mean_b += b[i];
    }
    mean_a /= a.size();
    mean_b /= b.size();

    double cov = 0, var_a = 0, var_b = 0;
    for (size_t i = 0; i < a.size(); i++) {
        double da = a[i] - mean_a, db = b[i] - mean_b;
        cov += da * db;
        var_a += da * da;
        var_b += db * db;
    }

    if (var_a < 1e-9 || var_b < 1e-9)
        return 0.0;

    return cov / sqrt(var_a * var_b);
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

static auto CalibrateRotation(const std::vector<Sample>& samples) -> Eigen::Vector3d
{
    std::vector<DSample> deltas;

    for (size_t i = 0; i < samples.size(); i++) {
        for (size_t j = 0; j < i; j++) {
            auto delta = DeltaRotationSamples(samples[i], samples[j]);
            if (delta.valid)
                deltas.push_back(delta);
        }
    }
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

    if (!reference.bPoseIsValid || !target.bPoseIsValid)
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

    bool override_active = ctx.enabled && ctx.valid_relative_offset && ctx.target_id != vr::k_unTrackedDeviceIndexInvalid;

    // Seeded once, with the headset's own system. Whatever else is present, that one is genuinely in
    // the space the correction maps out of.
    std::string hmd_system = GetDeviceTrackingSystem(vr::k_unTrackedDeviceIndex_Hmd);

    if (ctx.synced_systems.empty() && !hmd_system.empty())
        ctx.synced_systems.push_back(hmd_system);

    for (uint32_t id = 0; override_active && id < vr::k_unMaxTrackedDeviceCount; ++id) {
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

    if (override_active)
        SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, ctx.target_id, true);
    else
        SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

    SendOneEuroParams();

    UpdateBoundary(ctx, override_active);
}

static auto BeginSamplingPhase(CalibrationContext& ctx, uint32_t target_id) -> void
{
    ctx.target_id = target_id;
    ctx.target_tracking_system = GetDeviceTrackingSystem(target_id);
    ctx.hmd_serial = GetDeviceSerial(vr::k_unTrackedDeviceIndex_Hmd);
    ctx.tracker_serial = GetDeviceSerial(target_id);

    SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

    ctx.state = CalibrationState_Sampling;
    ctx.wanted_update_interval = 0.0;
}

static std::vector<Sample> g_collected_samples;
static int g_coplanar_retries = 0;

static auto AbortAndRestoreProfile(CalibrationContext& ctx) -> void
{
    LoadProfile(ctx);
    ctx.state = CalibrationState_None;
    g_collected_samples.clear();
    g_coplanar_retries = 0;
}

auto StartCalibration() -> void
{
    g_calibration.state = CalibrationState_Begin;
    g_calibration.wanted_update_interval = 0.0;
    g_detection.Clear();
    g_collected_samples.clear();
    g_coplanar_retries = 0;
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

    // Before the state machine, and outside it. Every branch below returns early, so anything
    // hanging off ScanAndApplyProfile only runs while idle - which meant the wizard stopped
    // updating the instant calibration began, and sat on the detection page watching the sampler's
    // progress bar instead.
    UpdateFloorFix(ctx);
    UpdateWizard(ctx);

    if (ctx.state == CalibrationState_None) {
        ctx.wanted_update_interval = 1.0;

        if ((time - ctx.time_last_scan) >= 1.0) {
            ScanAndApplyProfile(ctx);
            ctx.time_last_scan = time;
        }
        return;
    }

    if (ctx.state == CalibrationState_Editing) {
        ctx.wanted_update_interval = 0.1;

        if ((time - ctx.time_last_scan) >= 0.1) {
            ScanAndApplyProfile(ctx);
            ctx.time_last_scan = time;
        }
        return;
    }

    if (ctx.state == CalibrationState_Begin) {
        SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

        if (vr::VRSystem()->GetTrackedDeviceClass(vr::k_unTrackedDeviceIndex_Hmd) != vr::TrackedDeviceClass_HMD || !ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid) {
            ctx.state = CalibrationState_None;
            ctx.wizard.message = "No tracking headset found.";
            return;
        }

        // Any generic tracker that is reporting a pose, whatever driver it belongs to. Which system
        // it came from is deliberately not part of this: the calibration fits the relationship
        // between two spaces from motion alone, so a SlimeVR, PICO or lighthouse tracker are all
        // the same problem, and one sharing the headset's own tracking system is still a valid
        // target rather than something to exclude.
        g_detection.Clear();
        for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
            if (vr::VRSystem()->GetTrackedDeviceClass(id) != vr::TrackedDeviceClass_GenericTracker)
                continue;
            if (!ctx.device_poses[id].bPoseIsValid)
                continue;

            g_detection.candidates.push_back(id);
        }

        if (g_detection.candidates.empty()) {
            ctx.state = CalibrationState_None;
            ctx.wizard.message = "No tracked trackers found - make sure the one on your headset is on and visible.";
            return;
        }

        if (g_detection.candidates.size() == 1) {
            ctx.target_id = g_detection.candidates[0];
            BeginSamplingPhase(ctx, g_detection.candidates[0]);
            return;
        }

        g_detection.candidate_speeds.resize(g_detection.candidates.size());
        ctx.state = CalibrationState_Detect;
        ctx.wanted_update_interval = 0.0;
        return;
    }

    if (ctx.state == CalibrationState_Detect) {
        if (!ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid)
            return;

        Eigen::Matrix3d hmd_rot = Pose(ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking).rot;

        std::vector<Eigen::Matrix3d> cur_rot(g_detection.candidates.size());
        for (size_t i = 0; i < g_detection.candidates.size(); i++)
            cur_rot[i] = Pose(ctx.device_poses[g_detection.candidates[i]].mDeviceToAbsoluteTracking).rot;

        double dt = time - g_detection.prev_time;
        if (g_detection.have_prev && dt > 1e-4) {
            g_detection.hmd_speeds.push_back(AngularSpeedBetween(hmd_rot, g_detection.prev_rot[0], dt));
            for (size_t i = 0; i < g_detection.candidates.size(); i++)
                g_detection.candidate_speeds[i].push_back(AngularSpeedBetween(cur_rot[i], g_detection.prev_rot[i + 1], dt));

            g_calibration.sample_progress = static_cast<int>(g_detection.hmd_speeds.size());
            g_calibration.sample_target = 40;
        }

        g_detection.prev_rot.assign(1, hmd_rot);
        g_detection.prev_rot.insert(g_detection.prev_rot.end(), cur_rot.begin(), cur_rot.end());
        g_detection.prev_time = time;
        g_detection.have_prev = true;

        if (static_cast<int>(g_detection.hmd_speeds.size()) < 40)
            return;

        double hmd_peak = 0;
        for (double s : g_detection.hmd_speeds)
            hmd_peak = std::max(hmd_peak, s);

        if (hmd_peak < 0.5) {
            g_detection.Clear();
            ctx.state = CalibrationState_None;
            ctx.wizard.message = "Not enough head movement to tell the trackers apart - move your head more this time.";
            return;
        }

        double best_corr = -2, second_corr = -2;
        int best_idx = -1;
        for (size_t i = 0; i < g_detection.candidates.size(); i++) {
            double corr = PearsonCorrelation(g_detection.hmd_speeds, g_detection.candidate_speeds[i]);
            if (corr > best_corr) {
                second_corr = best_corr;
                best_corr = corr;
                best_idx = static_cast<int>(i);
            }
            else if (corr > second_corr) {
                second_corr = corr;
            }
        }

        if (best_idx == -1 || best_corr < 0.7 || (best_corr - second_corr) < 0.1) {
            g_detection.Clear();
            ctx.state = CalibrationState_None;
            ctx.wizard.message = "Couldn't tell which tracker is on your head - keep the others still while you move.";
            return;
        }

        uint32_t target_id = g_detection.candidates[best_idx];
        g_detection.Clear();
        BeginSamplingPhase(ctx, target_id);
        return;
    }

    // Detection runs straight into sampling, so without a way to hold here the head-movement step
    // would start collecting while its instructions were still being read - and the samples taken
    // while standing still are exactly the useless ones.
    if (ctx.sampling_paused)
        return;

    auto sample = CollectSample(ctx);
    if (!sample.valid) {
        ctx.wizard.message = "Tracking was lost while measuring - make sure both the headset and its tracker stay visible.";
        AbortAndRestoreProfile(ctx);
        return;
    }

    auto& samples = g_collected_samples;
    samples.push_back(sample);

    g_calibration.sample_progress = static_cast<int>(samples.size());
    g_calibration.sample_target = static_cast<int>(g_calibration.SampleCount());

    if (samples.size() >= g_calibration.SampleCount()) {
        double axis_variance = SecondAxisVariance(samples);
        if (axis_variance < AxisVarianceThreshold) {
            if (++g_coplanar_retries >= 10) {
                ctx.wizard.message = "The movements were too flat - try turning your head about different axes, not just side to side.";
                AbortAndRestoreProfile(ctx);
                return;
            }

            samples.erase(samples.begin(), samples.begin() + samples.size() / 4);
            return;
        }
        g_coplanar_retries = 0;

        ctx.calibrated_rotation = CalibrateRotation(samples);

        Eigen::Vector3d euler_rad = ctx.calibrated_rotation * EIGEN_PI / 180.0;
        Eigen::Matrix3d cal_rot = (
            Eigen::AngleAxisd(euler_rad(0), Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(euler_rad(1), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(euler_rad(2), Eigen::Vector3d::UnitX())
        ).toRotationMatrix();

        double cal_scale = 1.0;
        ctx.calibrated_scale = cal_scale;
        ctx.target_model_scale = GetTrackerModelScale(ctx.target_id);

        ctx.calibrated_translation = CalibrateTranslation(samples, cal_rot, cal_scale);
        Eigen::Vector3d cal_trans_m = ctx.calibrated_translation * 0.01;

        Eigen::Vector3d hmd_to_target = ComputeRefToTargetOffset(samples, cal_rot, cal_trans_m, cal_scale);
        double rms_error = RetargetingErrorRMS(samples, hmd_to_target, cal_rot, cal_trans_m, cal_scale);

        // TODO: this is an problem for future considering automatic calibration fixing.
        if (rms_error > 0.1) {
            ctx.wizard.message = "The result was too noisy to trust - move more slowly and smoothly, and check the tracker is firmly attached.";
            AbortAndRestoreProfile(ctx);
            return;
        }

        ComputeRelativeOffset(ctx, samples, cal_rot, cal_trans_m, cal_scale);

        ctx.valid_profile = true;
        ctx.calibration_rms_error = rms_error;
        SaveProfile(ctx);

        if (g_calibration.notification_id != 0) {
            vr::VRNotifications()->RemoveNotification(g_calibration.notification_id);
            g_calibration.notification_id = 0;
        }

        ctx.state = CalibrationState_None;
        samples.clear();
    }
}

auto LoadChaperoneBounds() -> void
{
    vr::VRChaperoneSetup()->RevertWorkingCopy();

    uint32_t quad_count = 0;
    vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &quad_count);

    g_calibration.chaperone.geometry.resize(quad_count);

    // Nothing to copy is not the same as having copied nothing - a universe with no boundary would
    // otherwise be stored as a valid empty one and then written back over a real one later.
    if (quad_count == 0) {
        g_calibration.chaperone.valid = false;
        return;
    }

    vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(&g_calibration.chaperone.geometry[0], &quad_count);
    vr::VRChaperoneSetup()->GetWorkingStandingZeroPoseToRawTrackingPose(&g_calibration.chaperone.standing_center);
    vr::VRChaperoneSetup()->GetWorkingPlayAreaSize(&g_calibration.chaperone.play_space_size.v[0], &g_calibration.chaperone.play_space_size.v[1]);
    g_calibration.chaperone.valid = true;
}

auto ApplyChaperoneBounds() -> void
{
    if (!g_calibration.chaperone.valid)
        return;

    // Hiding the preview first because a stale one survives the revert otherwise.
    vr::VRChaperoneSetup()->HideWorkingSetPreview();
    vr::VRChaperoneSetup()->RevertWorkingCopy();

    // Not called at all when there is nothing to set. Handing it a null pointer with a count of
    // zero is asking an API to be careful about something it has no reason to expect, and an empty
    // boundary is the normal case here rather than a rare one.
    if (!g_calibration.chaperone.geometry.empty())
        vr::VRChaperoneSetup()->SetWorkingCollisionBoundsInfo(&g_calibration.chaperone.geometry[0], static_cast<uint32_t>(g_calibration.chaperone.geometry.size()));
    vr::VRChaperoneSetup()->SetWorkingStandingZeroPoseToRawTrackingPose(&g_calibration.chaperone.standing_center);
    vr::VRChaperoneSetup()->SetWorkingPlayAreaSize(g_calibration.chaperone.play_space_size.v[0], g_calibration.chaperone.play_space_size.v[1]);

    vr::VRChaperoneSetup()->CommitWorkingCopy(vr::EChaperoneConfigFile_Live);

    // Reverting straight after committing is not a no-op: the commit pushes the working copy out to
    // live, and the revert pulls live back in, which is what makes everything downstream pick the
    // new bounds up. Without it the record on disk is right and nothing acts on it - which is what
    // people work around by hand, toggling chaperone settings until the boundary appears.
    //
    // Technique from OpenVR-AdvancedSettings (GPL-3.0), MoveCenterTabController::updateChaperoneResetData.
    vr::VRChaperoneSetup()->RevertWorkingCopy();
}

auto BuildBoundary(CalibrationContext& ctx, float size_x, float size_z) -> void
{
    if (size_x < 0.5f)
        size_x = 0.5f;
    if (size_z < 0.5f)
        size_z = 0.5f;

    // No quads. The universe needs a chaperone record so SteamVR treats it as calibrated and stops
    // asking for room setup - which is the part that takes SteamVR down on these headsets - but a
    // boundary we invented would be walls that are not there. An empty one is a real answer: the
    // record exists, the play space is defined, and nothing is drawn.
    ctx.chaperone.geometry.clear();
    ctx.chaperone.play_space_size = { size_x, size_z };

    // Left where it is if we already have one, so rebuilding at a different size does not also
    // move the floor the user just set.
    if (!ctx.chaperone.valid) {
        ctx.chaperone.standing_center = {};
        ctx.chaperone.standing_center.m[0][0] = 1.0f;
        ctx.chaperone.standing_center.m[1][1] = 1.0f;
        ctx.chaperone.standing_center.m[2][2] = 1.0f;
    }

    ctx.chaperone.valid = true;

    SaveProfile(ctx);
    ApplyChaperoneBounds();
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

    if (!ctx.chaperone.valid) {
        fix.state = FloorFixState_Failed;
        fix.message = "No boundary yet - build one first.";
        return;
    }

    fix.state = FloorFixState_Measuring;
    fix.sample_start = std::chrono::steady_clock::now();
    fix.seconds_left = fix.SampleSeconds;
    fix.message = "Measuring, leave the controller where it is.";
}

auto UpdateFloorFix(CalibrationContext& ctx) -> void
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
        fix.message = "No tracked controller found.";
        return;
    }

    fix.reference_device = chosen->id;

    bool face_up = fabs(chosen->roll) <= HalfPi;
    bool known = FloorModelOffset(fix.reference_device, face_up, fix.model_offset);

    // device_poses are sampled in TrackingUniverseRawAndUncalibrated, and the standing pose is the
    // standing origin expressed in that same raw space - so the floor is simply where the device
    // is, less however far its origin sits above the surface it is lying on.
    double floor_y = chosen->y - fix.model_offset;
    double shift = floor_y - ctx.chaperone.standing_center.m[1][3];

    // Assigned, not accumulated. The measurement is an absolute height in raw space, so adding it
    // to whatever was already there would double the correction every time this is run.
    ctx.chaperone.standing_center.m[1][3] = static_cast<float>(floor_y);

    SaveProfile(ctx);
    ApplyChaperoneBounds();

    char buf[256];
    snprintf(buf, sizeof buf, "Floor moved %+.1f mm using the %s controller (at %.1f mm, %s offset %.1f mm%s).", shift * 1000.0, chosen == &fix.left ? "left" : "right",
        chosen->y * 1000.0, face_up ? "face-up" : "face-down", fix.model_offset * 1000.0, known ? "" : ", model unknown so assumed zero");

    fix.state = FloorFixState_Done;
    fix.message = buf;
}

auto WizardPoseInstruction(const CalibrationContext& ctx) -> const char*
{
    if (ctx.state == CalibrationState_Detect)
        return "Move your head around so the headset tracker can be identified.";

    switch (ctx.wizard.pose_step)
    {
    case 0:
        return "Slowly turn your head to the left.";
    case 1:
        return "Now slowly back to the right.";
    case 2:
        return "Back to the centre.";
    default:
        return "Now slowly look up, then back down.";
    }
}

auto WizardStandingHeight(const CalibrationContext& ctx) -> double
{
    const auto& m = ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking.m;
    return static_cast<double>(m[1][3]) - static_cast<double>(ctx.chaperone.standing_center.m[1][3]);
}

auto WizardAdjustHeight(CalibrationContext& ctx, double delta_meters) -> void
{
    // The head is where it is, so a height that reads wrong means the floor is in the wrong place -
    // and raising the reported height means lowering the floor.
    ctx.chaperone.standing_center.m[1][3] -= static_cast<float>(delta_meters);

    SaveProfile(ctx);
    ApplyChaperoneBounds();
}

static auto WizardRecenter(CalibrationContext& ctx) -> void
{
    const auto& m = ctx.device_poses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking.m;

    // Yaw only. Pitch and roll of the head are how someone happens to be holding it, not where they
    // want the room to face, and folding them in would tilt the whole play space.
    double yaw = atan2(static_cast<double>(m[0][2]), static_cast<double>(m[2][2]));
    float c = static_cast<float>(cos(yaw)), s = static_cast<float>(sin(yaw));

    float floor_y = ctx.chaperone.standing_center.m[1][3];

    ctx.chaperone.standing_center = {};
    ctx.chaperone.standing_center.m[0][0] = c;
    ctx.chaperone.standing_center.m[0][2] = s;
    ctx.chaperone.standing_center.m[1][1] = 1.0f;
    ctx.chaperone.standing_center.m[2][0] = -s;
    ctx.chaperone.standing_center.m[2][2] = c;

    // Height is kept - it was measured off the floor and has nothing to do with where the centre is.
    ctx.chaperone.standing_center.m[0][3] = m[0][3];
    ctx.chaperone.standing_center.m[1][3] = floor_y;
    ctx.chaperone.standing_center.m[2][3] = m[2][3];

    SaveProfile(ctx);
    ApplyChaperoneBounds();
}

auto WizardCountdown(const CalibrationContext& ctx, int& seconds_left, const char*& caption) -> bool
{
    switch (ctx.wizard.page)
    {
    case WizardPage_PoseSampling:
        seconds_left = ctx.wizard.seconds_left;
        caption = WizardPoseInstruction(ctx);
        return true;

    case WizardPage_FloorSampling:
        seconds_left = ctx.floor_fix.seconds_left;
        caption = "Leave the controller where it is.";
        return true;

    case WizardPage_RecenterSampling:
        seconds_left = ctx.wizard.seconds_left;
        caption = "Hold still.";
        return true;

    default:
        return false;
    }
}

auto StartWizard(CalibrationContext& ctx) -> void
{
    ctx.wizard.Reset();
    ctx.wizard.page = WizardPage_Intro;
    ctx.floor_fix.Reset();
    ctx.sampling_paused = false;
}

auto WizardBack(CalibrationContext& ctx) -> void
{
    auto& wiz = ctx.wizard;

    switch (wiz.page)
    {
    case WizardPage_DetectIntro:
        wiz.page = WizardPage_Intro;
        break;

    case WizardPage_TrackerFound:
    case WizardPage_PoseIntro:
        // Backing out abandons the run rather than leaving a paused sampler holding a target that
        // the next attempt would re-detect anyway. Rejecting the tracker lands here too - there is
        // nothing to keep from a run aimed at the wrong device.
        ctx.sampling_paused = false;
        ctx.state = CalibrationState_None;
        wiz.message.clear();
        wiz.page = WizardPage_DetectIntro;
        break;

    case WizardPage_Result:
        wiz.page = WizardPage_Intro;
        break;

    case WizardPage_FloorIntro:
        wiz.page = WizardPage_Result;
        break;

    case WizardPage_FloorResult:
        ctx.floor_fix.Reset();
        wiz.page = WizardPage_FloorIntro;
        break;

    case WizardPage_RecenterIntro:
        wiz.page = WizardPage_FloorResult;
        break;

    default:
        break;
    }
}

auto WizardNext(CalibrationContext& ctx) -> void
{
    auto& wiz = ctx.wizard;

    switch (wiz.page)
    {
    case WizardPage_Intro:
        wiz.page = WizardPage_DetectIntro;
        break;

    case WizardPage_TrackerFound:
        wiz.page = WizardPage_PoseIntro;
        break;

    case WizardPage_PoseIntro: {
        ctx.sampling_paused = false;
        wiz.message.clear();

        // Spread over however long the sampler will take: ticks run at 20 Hz, so the sample target
        // is its own rough duration. Floored at two seconds so a small target still leaves time to
        // read each instruction and act on it.
        int total_seconds = ctx.sample_target > 0 ? static_cast<int>(ctx.sample_target * 0.05) : 8;
        wiz.pose_step_seconds = std::max(2, total_seconds / wiz.PoseSteps);

        wiz.page = WizardPage_PoseSampling;
        wiz.pose_step = 0;
        wiz.step_start = std::chrono::steady_clock::now();
        wiz.seconds_left = wiz.pose_step_seconds;
        break;
    }

    case WizardPage_DetectIntro:
        wiz.page = WizardPage_Detecting;
        wiz.message.clear();

        ctx.sample_progress = 0;
        ctx.sample_target = 40;

        StartCalibration();
        break;

    case WizardPage_Result:
        // Anything above five millimetres of residual is worth a second look, so the confirm is
        // raised rather than the page simply advancing.
        if (ctx.calibration_rms_error > 0.005 && !wiz.confirm_poor_result) {
            wiz.confirm_poor_result = true;
            return;
        }

        wiz.confirm_poor_result = false;
        wiz.page = WizardPage_FloorIntro;
        break;

    case WizardPage_FloorIntro:
        // The empty record goes in before the floor is measured, so there is something calibrated
        // for the floor to be written into.
        BuildBoundary(ctx);

        wiz.page = WizardPage_FloorSampling;
        StartFloorFix(ctx);
        break;

    case WizardPage_FloorResult:
        wiz.page = WizardPage_RecenterIntro;
        break;

    case WizardPage_RecenterIntro:
        wiz.page = WizardPage_RecenterSampling;
        wiz.step_start = std::chrono::steady_clock::now();
        wiz.seconds_left = wiz.RecenterSeconds;
        break;

    case WizardPage_Done:
        wiz.Reset();
        break;

    default:
        break;
    }
}

auto UpdateWizard(CalibrationContext& ctx) -> void
{
    auto& wiz = ctx.wizard;

    auto elapsed_ms = [&wiz]() -> int {
        return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - wiz.step_start).count());
    };

    switch (wiz.page)
    {
    case WizardPage_Detecting:
        // Detection hands straight over to sampling, so the sampler is held while its instructions
        // are read rather than collecting stationary samples behind the page.
        if (ctx.state == CalibrationState_Sampling) {
            ctx.sampling_paused = true;

            std::string model = GetDeviceModelNumber(ctx.target_id);
            wiz.tracker_label = model.empty() ? ctx.tracker_serial : model + "  (" + ctx.tracker_serial + ")";

            wiz.page = WizardPage_TrackerFound;
        }
        else if (ctx.state == CalibrationState_None) {
            // Detection gave up. Back to its own instructions rather than out of the wizard, so
            // the reason is on screen and trying again is one press.
            wiz.page = WizardPage_DetectIntro;
        }
        break;

    case WizardPage_PoseSampling: {
        // The four movements are timed, so the countdown on screen is a real one. The sampler runs
        // underneath the whole time and finishes when it has what it needs - which is what actually
        // ends this page.
        int elapsed = elapsed_ms();
        int left = wiz.pose_step_seconds - elapsed / 1000;
        wiz.seconds_left = left > 0 ? left : 0;

        if (elapsed >= wiz.pose_step_seconds * 1000 && wiz.pose_step + 1 < wiz.PoseSteps) {
            wiz.pose_step++;
            wiz.step_start = std::chrono::steady_clock::now();
            wiz.seconds_left = wiz.pose_step_seconds;
        }

        // An abort leaves a reason behind; a success does not. Dropping straight out of the wizard
        // on failure is how a run that gave up looked like it had simply finished.
        if (ctx.state == CalibrationState_None)
            wiz.page = wiz.message.empty() ? WizardPage_Result : WizardPage_DetectIntro;

        break;
    }

    case WizardPage_FloorSampling:
        if (ctx.floor_fix.state == FloorFixState_Done || ctx.floor_fix.state == FloorFixState_Failed)
            wiz.page = WizardPage_FloorResult;
        break;

    case WizardPage_RecenterSampling: {
        int elapsed = elapsed_ms();
        int left = wiz.RecenterSeconds - elapsed / 1000;
        wiz.seconds_left = left > 0 ? left : 0;

        if (elapsed >= wiz.RecenterSeconds * 1000) {
            WizardRecenter(ctx);
            wiz.page = WizardPage_Done;
        }
        break;
    }

    default:
        break;
    }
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
auto UpdateBoundary(CalibrationContext& ctx, bool override_active) -> void
{
    if (!ctx.enabled) {
        ctx.chaperone.applied_for_override = false;
        return;
    }

    // Written on the transition into an active override, into whichever universe SteamVR is in at
    // that moment. Not once per session and not tied to any particular id: the headset generates a
    // new universe each launch, so there is nothing stable to key on and nothing to be gained by
    // arguing with it - the record just goes wherever we are.
    // Nothing is written while calibrating or while the wizard is up. Calibration switches the
    // override off and on again as part of its own work, and each of those transitions would
    // otherwise stamp the stored play-space pose into the live universe - which lands as the view
    // jumping somewhere else in the middle of a step. The wizard sets the play space itself, at the
    // point it means to.
    if (ctx.state != CalibrationState_None || ctx.wizard.page != WizardPage_None)
        return;

    if (!override_active) {
        ctx.chaperone.applied_for_override = false;
    }
    else if (!ctx.chaperone.applied_for_override && ctx.chaperone.valid) {
        ctx.chaperone.applied_for_override = true;
        ApplyChaperoneBounds();
    }

    // Copied out of whatever universe we started in, once, and only when the profile has nothing of
    // its own yet. Verbatim: the numbers are in raw tracking space, which does not move when the
    // universe id does, so the same values put the boundary in the same physical place.
    if (!ctx.chaperone.seeded) {
        ctx.chaperone.seeded = true;

        if (!ctx.chaperone.valid) {
            LoadChaperoneBounds();
            if (ctx.chaperone.valid)
                SaveProfile(ctx);
        }
    }
}
