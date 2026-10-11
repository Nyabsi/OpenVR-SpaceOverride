// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <openvr.h>

#include <shared/Protocol.h>

enum CalibrationState : uint8_t {
    CalibrationState_None,
    CalibrationState_Begin,
    CalibrationState_Detect,
    CalibrationState_Sampling,
    CalibrationState_Editing,
};

// Every measuring step is preceded by a page that says what is about to happen, so nothing starts
// sampling while the user is still reading.
enum WizardPage : uint8_t {
    WizardPage_None,
    WizardPage_Intro,
    WizardPage_DetectIntro,
    WizardPage_Detecting,
    WizardPage_TrackerFound,
    WizardPage_PoseIntro,
    WizardPage_PoseSampling,
    WizardPage_Result,
    WizardPage_FloorIntro,
    WizardPage_FloorSampling,
    WizardPage_FloorResult,
    WizardPage_RecenterIntro,
    WizardPage_RecenterSampling,
    WizardPage_Done,
};

enum FloorFixState : uint8_t {
    FloorFixState_None,
    FloorFixState_Confirm,
    FloorFixState_Countdown,
    FloorFixState_Measuring,
    FloorFixState_Done,
    FloorFixState_Failed,
};

enum CalibrationSpeed : uint8_t {
    CalibrationSpeed_Fast = 0,
    CalibrationSpeed_Slow = 1,
    CalibrationSpeed_VerySlow = 2,
};

struct CalibrationContext {
    using Clock = std::chrono::steady_clock;

    struct Chaperone {
        bool valid = false;
        bool auto_apply = true;
        std::vector<vr::HmdQuad_t> geometry;
        vr::HmdMatrix34_t standing_center = {};
        vr::HmdVector2_t play_space_size = {};

        // Whether the boundary we started the session with has been copied yet. Not serialised -
        // the copy is per-session, taken before the driver pins the universe id.
        bool seeded = false;

        // Whether the stored boundary has been written into the universe that is live right now.
        // The headset invents a new universe every session and overwrites anything we set on it,
        // so rather than fight it for an id, the record is simply written into whichever universe
        // SteamVR happens to be in each time the override starts. Not serialised.
        bool applied_for_override = false;
    };

    // Measures where the floor actually is by averaging a controller resting on it. Not serialised
    // - the result goes straight into chaperone.standing_center, which is.
    struct FloorFix {
        // Both controllers are averaged for the whole span and the lower one wins at the end.
        // Deciding up front on a single frame gets it wrong whenever the other hand happens to be
        // low at that instant - which is most of the time, since you have just put one down.
        struct Candidate {
            uint32_t id = vr::k_unTrackedDeviceIndexInvalid;
            int samples = 0;
            double y = 0.0;
            double roll = 0.0;
        };

        // Averaged over a fixed span rather than a fixed number of frames, so the result does not
        // quietly depend on how fast the device happens to report.
        static constexpr int SampleSeconds = 5;

        FloorFixState state = FloorFixState_None;

        Candidate left, right;

        Clock::time_point sample_start;
        int seconds_left = 0;

        uint32_t reference_device = vr::k_unTrackedDeviceIndexInvalid;

        // How far the reference device's tracked origin sits above the surface it is lying on -
        // which is not zero, and depends on the model and on which way up it is.
        double model_offset = 0.0;

        std::string message;

        auto Reset() -> void {
            state = FloorFixState_None;
            left = Candidate();
            right = Candidate();
            seconds_left = 0;
            reference_device = vr::k_unTrackedDeviceIndexInvalid;
            model_offset = 0.0;
            message.clear();
        }
    };

    struct Wizard {
        // Which of the four head movements is being asked for, and how long each one gets.
        //
        // The duration is worked out from how many samples the sampler wants, so the four movements
        // span the whole run instead of finishing at some unrelated moment - a fixed five seconds
        // each is twenty seconds of instructions over a five second sample at the fast setting.
        static constexpr int PoseSteps = 4;
        static constexpr int RecenterSeconds = 5;

        WizardPage page = WizardPage_None;

        // Raised when Next is pressed on a result the residual says is poor, so accepting it is a
        // deliberate second action instead of something to click past.
        bool confirm_poor_result = false;

        int pose_step_seconds = 5;
        int pose_step = 0;

        Clock::time_point step_start;
        int seconds_left = 0;

        // Why the last attempt stopped. Detection can fail for several different reasons and they
        // each want a different response from the user, so sending them back to the instructions
        // without saying which one happened just looks like nothing happened.
        std::string message;

        // What detection picked, shown so it can be rejected before anything is measured against it.
        std::string tracker_label;

        auto Reset() -> void {
            page = WizardPage_None;
            confirm_poor_result = false;
            pose_step = 0;
            seconds_left = 0;
            message.clear();
            tracker_label.clear();
        }
    };

    CalibrationState state = CalibrationState_None;
    uint32_t target_id = vr::k_unTrackedDeviceIndexInvalid;

    Eigen::Vector3d calibrated_rotation = Eigen::Vector3d::Zero();
    Eigen::Vector3d calibrated_translation = Eigen::Vector3d::Zero();
    double calibrated_scale = 1.0;
    double target_model_scale = 1.0;

    vr::HmdQuaternion_t relative_rotation = { 1, 0, 0, 0 };
    vr::HmdVector3d_t relative_translation = { 0, 0, 0 };
    bool valid_relative_offset = false;

    Eigen::Vector3d offset_rotation_euler = Eigen::Vector3d::Zero();
    Eigen::Vector3d offset_translation_cm = Eigen::Vector3d::Zero();

    std::string target_tracking_system;

    // Which tracking systems get corrected into the target's space.
    //
    // Nothing OpenVR exposes says which space a device's poses are actually in, and guessing it
    // from the tracking system name is wrong in both directions: correcting everything that is not
    // the target moves devices that are already correct - anything deriving its poses from poses
    // read back out of OpenVR is one - while correcting only the headset's own system misses a
    // driver that builds virtual devices from the headset's raw poses under its own name.
    //
    // So it is stated rather than inferred. Seeded with the headset's own system, which is the one
    // case that is always right.
    std::vector<std::string> synced_systems;

    // Residual from the last calibration, in metres. Shown when asking whether to keep it.
    double calibration_rms_error = 0.0;

    std::string hmd_serial;
    std::string tracker_serial;

    bool enabled = false;
    bool valid_profile = false;
    double time_last_tick = 0, time_last_scan = 0;
    double wanted_update_interval = 1.0;

    bool fallback_to_slam = true;
    bool hide_hmd_tracker = false;
    bool continuous_sync = true;
    float prediction_time = 0.0f;

    bool head_filter_enabled = false;
    protocol::OneEuroParams head_filter_params = { 5.0, 0.8, 1.0 };
    protocol::OneEuroParams drift_filter_params = { 3.0, 1.3, 0.6 };

    vr::VRNotificationId notification_id = 0;

    CalibrationSpeed calibration_speed = CalibrationSpeed_Fast;

    vr::TrackedDevicePose_t device_poses[vr::k_unMaxTrackedDeviceCount] = {};

    Chaperone chaperone;
    FloorFix floor_fix;

    // Sampling progress, kept as plain numbers so the guidance can follow the sampler itself rather
    // than a parallel timer that would drift away from it.
    int sample_progress = 0;
    int sample_target = 0;

    // Holds the sampler between detection finishing and the head-movement step actually starting.
    bool sampling_paused = false;

    Wizard wizard;

    [[nodiscard]] auto IsSystemSynced(const std::string& system) const -> bool { return std::find(synced_systems.begin(), synced_systems.end(), system) != synced_systems.end(); }

    auto Clear() -> void {
        chaperone.geometry.clear();
        chaperone.standing_center = {};
        chaperone.play_space_size = {};
        chaperone.valid = false;

        calibrated_rotation = Eigen::Vector3d::Zero();
        calibrated_translation = Eigen::Vector3d::Zero();
        calibrated_scale = 1.0;
        target_model_scale = 1.0;
        relative_rotation = { 1, 0, 0, 0 };
        relative_translation = { 0, 0, 0 };
        valid_relative_offset = false;
        offset_rotation_euler = Eigen::Vector3d::Zero();
        offset_translation_cm = Eigen::Vector3d::Zero();
        target_tracking_system = "";
        hmd_serial = "";
        tracker_serial = "";
        enabled = false;
        valid_profile = false;
        continuous_sync = true;
    }

    [[nodiscard]] auto SampleCount() const -> size_t {
        switch (calibration_speed)
        {
        case CalibrationSpeed_Fast:
            return 100;
        case CalibrationSpeed_Slow:
            return 250;
        case CalibrationSpeed_VerySlow:
            return 500;
        }
        return 100;
    }
};

extern CalibrationContext g_calibration;

auto InitCalibrator() -> void;
auto CalibrationTick(double time) -> void;
auto StartCalibration() -> void;
auto LoadChaperoneBounds() -> void;
auto ApplyChaperoneBounds() -> void;

// Keeps the boundary alive across sessions: copies the one we started with, re-applies it into the
// universe the driver pins, and re-captures whenever the user finishes room setup. Event-driven -
// see the definition for why it is not a per-tick comparison.
auto UpdateBoundary(CalibrationContext& ctx, bool override_active) -> void;

// Put a controller flat on the floor and call this. It averages it for a moment, works out how far
// the device's tracked origin sits above the surface, and moves the stored boundary's standing
// origin to match - one write, geometry and floor together, so there is no save-adjust-save order
// to get wrong.
auto StartFloorFix(CalibrationContext& ctx) -> void;
auto UpdateFloorFix(CalibrationContext& ctx) -> void;

// Guided setup, one step per page: pose, result, floor, recentre.
auto StartWizard(CalibrationContext& ctx) -> void;
auto WizardNext(CalibrationContext& ctx) -> void;
auto WizardBack(CalibrationContext& ctx) -> void;
auto UpdateWizard(CalibrationContext& ctx) -> void;

// Which way to move the head for the step being asked for right now.
[[nodiscard]] auto WizardPoseInstruction(const CalibrationContext& ctx) -> const char*;

[[nodiscard]] auto WizardCountdown(const CalibrationContext& ctx, int& seconds_left, const char*& caption) -> bool;

// Head height above the stored floor, and a nudge for when it reads wrong. Moving the floor is what
// changes it - the head is wherever it is.
[[nodiscard]] auto WizardStandingHeight(const CalibrationContext& ctx) -> double;
auto WizardAdjustHeight(CalibrationContext& ctx, double delta_meters) -> void;

// Writes an empty boundary - no quads, just a play space and a standing pose - so the universe has
// a chaperone record and SteamVR stops asking for room setup, which is what takes it down on these
// headsets. Nothing is drawn, and no walls are invented.
auto BuildBoundary(CalibrationContext& ctx, float size_x = 2.0f, float size_z = 2.0f) -> void;

auto SendOneEuroParams() -> void;
auto BeginOffsetEditing(CalibrationContext& ctx) -> void;
auto ApplyOffsetEditing(CalibrationContext& ctx) -> void;
