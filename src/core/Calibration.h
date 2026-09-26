// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <Core>
#include <openvr.h>
#include <vector>
#include <string>
#include <iostream>
#include <chrono>
#include <algorithm>

#include "Protocol.h"

enum class CalibrationState
{
	None,
	Begin,
	Detect,
	Sampling,
	Editing,
};

// Every measuring step is preceded by a page that says what is about to happen, so nothing starts
// sampling while the user is still reading.
enum class WizardPage
{
	None,
	Intro,
	DetectIntro,
	Detecting,
	TrackerFound,
	PoseIntro,
	PoseSampling,
	Result,
	FloorIntro,
	FloorSampling,
	FloorResult,
	RecenterIntro,
	RecenterSampling,
	Done,
};

enum class FloorFixState
{
	None,
	Confirm,
	Countdown,
	Measuring,
	Done,
	Failed,
};

struct CalibrationContext
{
	CalibrationState state = CalibrationState::None;
	uint32_t targetID;

	Eigen::Vector3d calibratedRotation;
	Eigen::Vector3d calibratedTranslation;
	double calibratedScale = 1.0;
	double targetModelScale = 1.0;

	vr::HmdQuaternion_t relativeRotation = { 1, 0, 0, 0 };
	vr::HmdVector3d_t relativeTranslation = { 0, 0, 0 };
	bool validRelativeOffset = false;

	Eigen::Vector3d offsetRotationEuler = Eigen::Vector3d::Zero();
	Eigen::Vector3d offsetTranslationCm = Eigen::Vector3d::Zero();

	std::string targetTrackingSystem;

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
	std::vector<std::string> syncedSystems;

	bool IsSystemSynced(const std::string &system) const
	{
		return std::find(syncedSystems.begin(), syncedSystems.end(), system) != syncedSystems.end();
	}

	// Residual from the last calibration, in metres. Shown when asking whether to keep it.
	double calibrationRmsError = 0.0;

	std::string hmdSerial;
	std::string trackerSerial;

	bool enabled = false;
	bool validProfile = false;
	double timeLastTick = 0, timeLastScan = 0;
	double wantedUpdateInterval = 1.0;

	bool fallbackToSlam = true;
	bool hideHmdTracker = false;
	bool continuousSync = true;
	float predictionTime = 0.0f;

	bool headFilterEnabled = false;
	protocol::OneEuroParams headFilterParams = { 5.0, 0.8, 1.0 };
	protocol::OneEuroParams driftFilterParams = { 3.0, 1.3, 0.6 };

	vr::VRNotificationId notificationId = 0;

	enum Speed
	{
		FAST = 0,
		SLOW = 1,
		VERY_SLOW = 2
	};
	Speed calibrationSpeed = FAST;

	vr::TrackedDevicePose_t devicePoses[vr::k_unMaxTrackedDeviceCount];

	struct Chaperone
	{
		bool valid = false;
		bool autoApply = true;
		std::vector<vr::HmdQuad_t> geometry;
		vr::HmdMatrix34_t standingCenter;
		vr::HmdVector2_t playSpaceSize;

		// Whether the boundary we started the session with has been copied yet. Not serialised -
		// the copy is per-session, taken before the driver pins the universe id.
		bool seeded = false;

		// Whether the stored boundary has been written into the universe that is live right now.
		// The headset invents a new universe every session and overwrites anything we set on it,
		// so rather than fight it for an id, the record is simply written into whichever universe
		// SteamVR happens to be in each time the override starts. Not serialised.
		bool appliedForOverride = false;
	} chaperone;

	// Measures where the floor actually is by averaging a controller resting on it. Not serialised
	// - the result goes straight into chaperone.standingCenter, which is.
	struct FloorFix
	{
		FloorFixState state = FloorFixState::None;

		// Both controllers are averaged for the whole span and the lower one wins at the end.
		// Deciding up front on a single frame gets it wrong whenever the other hand happens to be
		// low at that instant - which is most of the time, since you have just put one down.
		struct Candidate
		{
			uint32_t id = vr::k_unTrackedDeviceIndexInvalid;
			int samples = 0;
			double y = 0.0;
			double roll = 0.0;
		};

		Candidate left, right;

		// Averaged over a fixed span rather than a fixed number of frames, so the result does not
		// quietly depend on how fast the device happens to report.
		static const int sampleSeconds = 5;
		std::chrono::steady_clock::time_point sampleStart;
		int secondsLeft = 0;

		uint32_t referenceDevice = vr::k_unTrackedDeviceIndexInvalid;

		// How far the reference device's tracked origin sits above the surface it is lying on -
		// which is not zero, and depends on the model and on which way up it is.
		double modelOffset = 0.0;

		std::string message;

		void reset()
		{
			state = FloorFixState::None;
			left = Candidate();
			right = Candidate();
			secondsLeft = 0;
			referenceDevice = vr::k_unTrackedDeviceIndexInvalid;
			modelOffset = 0.0;
			message.clear();
		}
	} floorFix;

	// Sampling progress, kept as plain numbers so the guidance can follow the sampler itself rather
	// than a parallel timer that would drift away from it.
	int sampleProgress = 0;
	int sampleTarget = 0;

	// Holds the sampler between detection finishing and the head-movement step actually starting.
	bool samplingPaused = false;

	struct Wizard
	{
		WizardPage page = WizardPage::None;

		// Raised when Next is pressed on a result the residual says is poor, so accepting it is a
		// deliberate second action instead of something to click past.
		bool confirmPoorResult = false;

		// Which of the four head movements is being asked for, and how long each one gets.
		//
		// The duration is worked out from how many samples the sampler wants, so the four movements
		// span the whole run instead of finishing at some unrelated moment - a fixed five seconds
		// each is twenty seconds of instructions over a five second sample at the fast setting.
		static const int poseSteps = 4;
		int poseStepSeconds = 5;
		int poseStep = 0;

		static const int recenterSeconds = 5;

		std::chrono::steady_clock::time_point stepStart;
		int secondsLeft = 0;

		// Why the last attempt stopped. Detection can fail for several different reasons and they
		// each want a different response from the user, so sending them back to the instructions
		// without saying which one happened just looks like nothing happened.
		std::string message;

		// What detection picked, shown so it can be rejected before anything is measured against it.
		std::string trackerLabel;

		void reset()
		{
			page = WizardPage::None;
			confirmPoorResult = false;
			poseStep = 0;
			secondsLeft = 0;
			message.clear();
			trackerLabel.clear();
		}
	} wizard;

	void Clear()
	{
		chaperone.geometry.clear();
		chaperone.standingCenter = vr::HmdMatrix34_t();
		chaperone.playSpaceSize = vr::HmdVector2_t();
		chaperone.valid = false;

		calibratedRotation = Eigen::Vector3d();
		calibratedTranslation = Eigen::Vector3d();
		calibratedScale = 1.0;
		targetModelScale = 1.0;
		relativeRotation = { 1, 0, 0, 0 };
		relativeTranslation = { 0, 0, 0 };
		validRelativeOffset = false;
		offsetRotationEuler = Eigen::Vector3d::Zero();
		offsetTranslationCm = Eigen::Vector3d::Zero();
		targetTrackingSystem = "";
		hmdSerial = "";
		trackerSerial = "";
		enabled = false;
		validProfile = false;
		continuousSync = true;
	}

	size_t SampleCount()
	{
		switch (calibrationSpeed)
		{
		case FAST:
			return 100;
		case SLOW:
			return 250;
		case VERY_SLOW:
			return 500;
		}
		return 100;
	}

};

extern CalibrationContext CalCtx;

void InitCalibrator();
void CalibrationTick(double time);
void StartCalibration();
void LoadChaperoneBounds();
void ApplyChaperoneBounds();

// Keeps the boundary alive across sessions: copies the one we started with, re-applies it into the
// universe the driver pins, and re-captures whenever the user finishes room setup. Event-driven -
// see the definition for why it is not a per-tick comparison.
void UpdateBoundary(CalibrationContext &ctx, bool overrideActive);

// Put a controller flat on the floor and call this. It averages it for a moment, works out how far
// the device's tracked origin sits above the surface, and moves the stored boundary's standing
// origin to match - one write, geometry and floor together, so there is no save-adjust-save order
// to get wrong.
void StartFloorFix(CalibrationContext &ctx);
void UpdateFloorFix(CalibrationContext &ctx);

// Guided setup, one step per page: pose, result, floor, recentre.
void StartWizard(CalibrationContext &ctx);
void WizardNext(CalibrationContext &ctx);
void WizardBack(CalibrationContext &ctx);
void UpdateWizard(CalibrationContext &ctx);

// Which way to move the head for the step being asked for right now.
const char *WizardPoseInstruction(const CalibrationContext &ctx);

// Big centred countdown, or nullptr on pages that are not timing anything.
bool WizardCountdown(const CalibrationContext &ctx, int &secondsLeft, const char *&caption);

// Head height above the stored floor, and a nudge for when it reads wrong. Moving the floor is what
// changes it - the head is wherever it is.
double WizardStandingHeight(const CalibrationContext &ctx);
void WizardAdjustHeight(CalibrationContext &ctx, double deltaMeters);

// Writes an empty boundary - no quads, just a play space and a standing pose - so the universe has
// a chaperone record and SteamVR stops asking for room setup, which is what takes it down on these
// headsets. Nothing is drawn, and no walls are invented.
void BuildBoundary(CalibrationContext &ctx, float sizeX = 2.0f, float sizeZ = 2.0f);
void SendOneEuroParams();
void BeginOffsetEditing(CalibrationContext &ctx);
void ApplyOffsetEditing(CalibrationContext &ctx);