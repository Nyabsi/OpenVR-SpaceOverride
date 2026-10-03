// SPDX-License-Identifier: AGPL-3.0-only

#define WIN32_LEAN_AND_MEAN

#include "Calibration.h"
#include "Configuration.h"
#include "IPCClient.h"

#include <string>
#include <vector>
#include <iostream>
#include <algorithm>
#include <cctype>
#include <cmath>

#include <Dense>


static IPCClient Driver;
CalibrationContext CalCtx;

void InitCalibrator()
{
	Driver.Connect();
}

struct Pose
{
	Eigen::Matrix3d rot;
	Eigen::Vector3d trans;

	Pose() { }
	Pose(vr::HmdMatrix34_t hmdMatrix)
	{
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				rot(i,j) = hmdMatrix.m[i][j];
			}
		}
		trans = Eigen::Vector3d(hmdMatrix.m[0][3], hmdMatrix.m[1][3], hmdMatrix.m[2][3]);
	}
	Pose(double x, double y, double z) : trans(Eigen::Vector3d(x,y,z)) { }
};

struct Sample
{
	Pose ref, target;
	bool valid;
	Sample() : valid(false) { }
	Sample(Pose ref, Pose target) : valid(true), ref(ref), target(target) { }
};

struct DSample
{
	bool valid;
	Eigen::Vector3d ref, target;
};

bool StartsWith(const std::string &str, const std::string &prefix)
{
	if (str.length() < prefix.length())
		return false;

	return str.compare(0, prefix.length(), prefix) == 0;
}

bool EndsWith(const std::string &str, const std::string &suffix)
{
	if (str.length() < suffix.length())
		return false;

	return str.compare(str.length() - suffix.length(), suffix.length(), suffix) == 0;
}

Eigen::Vector3d RotationVector(const Eigen::Matrix3d& rot)
{
	Eigen::AngleAxisd aa(rot);
	return aa.angle() * aa.axis();
}

double AngleFromRotationMatrix3(const Eigen::Matrix3d& rot)
{
	double c = (rot(0, 0) + rot(1, 1) + rot(2, 2) - 1.0) / 2.0;
	return acos(max(-1.0, min(1.0, c)));
}

struct DetectionState
{
	std::vector<uint32_t> candidates;
	std::vector<std::vector<double>> candidateSpeeds;
	std::vector<double> hmdSpeeds;
	std::vector<Eigen::Matrix3d> prevRot; // [0] = HMD, [i+1] = candidates[i]
	bool havePrev = false;
	double prevTime = 0;

	void Clear()
	{
		candidates.clear();
		candidateSpeeds.clear();
		hmdSpeeds.clear();
		prevRot.clear();
		havePrev = false;
		prevTime = 0;
	}
};

static DetectionState Detection;

static std::string GetDeviceSerial(uint32_t id)
{
	char serial[vr::k_unMaxPropertyStringSize] = {};
	vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, serial, vr::k_unMaxPropertyStringSize);
	return std::string(serial);
}

static std::string GetDeviceTrackingSystem(uint32_t id)
{
	char system[vr::k_unMaxPropertyStringSize] = {};
	vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, system, vr::k_unMaxPropertyStringSize);
	return std::string(system);
}

static std::string GetDeviceModelNumber(uint32_t id)
{
	char model[vr::k_unMaxPropertyStringSize] = {};
	vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, model, vr::k_unMaxPropertyStringSize);
	return std::string(model);
}

struct ModelScaleEntry
{
	const char *pattern;
	double scale;
};

static const ModelScaleEntry ModelScales[] = {
	{ "tundra tracker",           0.9969 	},  	// Tundra Tracker
	{ "vive tracker 3.0 mv",      1.0034 	},  	// HTC Vive Tracker 3.0
	{ "vive tracker mv",          1.00585 	}, 		// HTC Vive Tracker 1.0 / 2018
};

// Known geometry corrections, by model number. Anything not listed - a SlimeVR, PICO or any other
// tracker - gets 1.0, which is not a fallback so much as the honest answer: the calibration fits a
// scale from motion anyway, and this table only exists to pre-empt the handful of models whose
// reported geometry is known to be off.
static double GetTrackerModelScale(uint32_t id)
{
	if (id == vr::k_unTrackedDeviceIndexInvalid) 
		return 1.0;

	std::string model = GetDeviceModelNumber(id);
	std::transform(model.begin(), model.end(), model.begin(),
		[](unsigned char c) { return (char)std::tolower(c); });

	for (auto &entry : ModelScales)
	{
		if (model.find(entry.pattern) != std::string::npos)
			return entry.scale;
	}

	return 1.0;
}

static double AngularSpeedBetween(const Eigen::Matrix3d &cur, const Eigen::Matrix3d &prev, double dt)
{
	Eigen::Matrix3d delta = cur * prev.transpose();
	double c = (delta(0,0) + delta(1,1) + delta(2,2) - 1.0) / 2.0;
	if (c > 1.0) c = 1.0;
	if (c < -1.0) c = -1.0;
	return acos(c) / dt;
}

static double PearsonCorrelation(const std::vector<double> &a, const std::vector<double> &b)
{
	if (a.size() != b.size() || a.empty())
		return 0.0;

	double meanA = 0, meanB = 0;
	for (size_t i = 0; i < a.size(); i++) { meanA += a[i]; meanB += b[i]; }
	meanA /= a.size();
	meanB /= b.size();

	double cov = 0, varA = 0, varB = 0;
	for (size_t i = 0; i < a.size(); i++)
	{
		double da = a[i] - meanA, db = b[i] - meanB;
		cov += da * db;
		varA += da * da;
		varB += db * db;
	}

	if (varA < 1e-9 || varB < 1e-9)
		return 0.0;

	return cov / std::sqrt(varA * varB);
}

DSample DeltaRotationSamples(Sample s1, Sample s2)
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
	auto refA = AngleFromRotationMatrix3(dref);
	auto targetA = AngleFromRotationMatrix3(dtarget);
	ds.valid = refA > 0.4 && targetA > 0.4 && ds.ref.norm() > 0.01 && ds.target.norm() > 0.01;

	return ds;
}

Eigen::Vector3d CalibrateRotation(const std::vector<Sample>& samples)
{
	std::vector<DSample> deltas;

	for (size_t i = 0; i < samples.size(); i++)
	{
		for (size_t j = 0; j < i; j++)
		{
			auto delta = DeltaRotationSamples(samples[i], samples[j]);
			if (delta.valid)
				deltas.push_back(delta);
		}
	}
	Eigen::MatrixXd refPoints(deltas.size(), 3), targetPoints(deltas.size(), 3);

	for (size_t i = 0; i < deltas.size(); i++)
	{
		refPoints.row(i) = deltas[i].ref;
		targetPoints.row(i) = deltas[i].target;
	}

	auto crossCV = refPoints.transpose() * targetPoints;

	Eigen::BDCSVD<Eigen::MatrixXd> bdcsvd;
	auto svd = bdcsvd.compute(crossCV, Eigen::ComputeThinU | Eigen::ComputeThinV);

	Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
	if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0)
	{
		i(2, 2) = -1;
	}

	Eigen::Matrix3d rot = svd.matrixV() * i * svd.matrixU().transpose();
	rot.transposeInPlace();

	Eigen::Vector3d euler = rot.eulerAngles(2, 1, 0) * 180.0 / EIGEN_PI;

	return euler;
}

static const double ScaleSpreadThreshold = 0.1;
static const double MinCalibratedScale = 0.9;
static const double MaxCalibratedScale = 1.1;

Eigen::Vector3d CalibrateTranslation(const std::vector<Sample>& samples, const Eigen::Matrix3d& rotation, double scale)
{
	std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> deltas;

	for (size_t i = 0; i < samples.size(); i++)
	{
		Sample s_i = samples[i];
		s_i.target.rot = rotation * s_i.target.rot;
		s_i.target.trans = scale * (rotation * s_i.target.trans);

		for (size_t j = 0; j < i; j++)
		{
			Sample s_j = samples[j];
			s_j.target.rot = rotation * s_j.target.rot;
			s_j.target.trans = scale * (rotation * s_j.target.trans);

			auto QAi = s_i.ref.rot.transpose();
			auto QAj = s_j.ref.rot.transpose();
			auto dQA = QAj - QAi;
			auto CA = QAj * (s_j.ref.trans - s_j.target.trans) - QAi * (s_i.ref.trans - s_i.target.trans);
			deltas.push_back(std::make_pair(CA, dQA));

			auto QBi = s_i.target.rot.transpose();
			auto QBj = s_j.target.rot.transpose();
			auto dQB = QBj - QBi;
			auto CB = QBj * (s_j.ref.trans - s_j.target.trans) - QBi * (s_i.ref.trans - s_i.target.trans);
			deltas.push_back(std::make_pair(CB, dQB));
		}
	}

	Eigen::VectorXd constants(deltas.size() * 3);
	Eigen::MatrixXd coefficients(deltas.size() * 3, 3);

	for (size_t i = 0; i < deltas.size(); i++)
	{
		for (int axis = 0; axis < 3; axis++)
		{
			constants(i * 3 + axis) = deltas[i].first(axis);
			coefficients.row(i * 3 + axis) = deltas[i].second.row(axis);
		}
	}

	Eigen::Vector3d trans = coefficients.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(constants);
	auto transcm = trans * 100.0;

	return transcm;
}

static const double AxisVarianceThreshold = 0.0005;

static double SecondAxisVariance(const std::vector<Sample> &samples)
{
	std::vector<Eigen::Vector4d> points;
	points.reserve(samples.size());
	Eigen::Vector4d mean = Eigen::Vector4d::Zero();

	for (auto &sample : samples)
	{
		Eigen::Quaterniond q(sample.target.rot);
		if (q.w() < 0)
			q.coeffs() = -q.coeffs();

		Eigen::Vector4d point(q.w(), q.x(), q.y(), q.z());
		mean += point;
		points.push_back(point);
	}

	if (points.empty())
		return 0.0;

	mean /= (double)points.size();

	Eigen::Matrix4d cov = Eigen::Matrix4d::Zero();
	for (auto &point : points)
	{
		Eigen::Vector4d d = point - mean;
		cov += d * d.transpose();
	}
	cov /= (double)points.size();

	Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(cov);
	return solver.eigenvalues()(1);
}

static Eigen::Vector3d ComputeRefToTargetOffset(const std::vector<Sample> &samples, const Eigen::Matrix3d &calRot, const Eigen::Vector3d &calTrans, double calScale)
{
	Eigen::Vector3d accum = Eigen::Vector3d::Zero();

	for (auto &sample : samples)
		accum += sample.ref.rot.transpose() * (calScale * (calRot * sample.target.trans) + calTrans - sample.ref.trans);

	return accum / (double)samples.size();
}

static double RetargetingErrorRMS(const std::vector<Sample> &samples, const Eigen::Vector3d &hmdToTargetPos, const Eigen::Matrix3d &calRot, const Eigen::Vector3d &calTrans, double calScale)
{
	double accum = 0;

	for (auto &sample : samples)
		accum += (calScale * (calRot * sample.target.trans) + calTrans - (sample.ref.rot * hmdToTargetPos + sample.ref.trans)).squaredNorm();

	return std::sqrt(accum / (double)samples.size());
}

Sample CollectSample(const CalibrationContext &ctx)
{
	vr::TrackedDevicePose_t reference, target;
	reference.bPoseIsValid = false;
	target.bPoseIsValid = false;

	reference = ctx.devicePoses[0];
	target = ctx.devicePoses[ctx.targetID];

	bool ok = true;
	if (!reference.bPoseIsValid)
	{
		ok = false;
	}
	if (!target.bPoseIsValid)
	{
		ok = false;
	}
	if (!ok)
	{
		CalCtx.state = CalibrationState::None;
		return Sample();
	}

	return Sample(
		Pose(reference.mDeviceToAbsoluteTracking),
		Pose(target.mDeviceToAbsoluteTracking)
	);
}

void BeginOffsetEditing(CalibrationContext &ctx)
{
	Eigen::Quaterniond q(ctx.relativeRotation.w, ctx.relativeRotation.x, ctx.relativeRotation.y, ctx.relativeRotation.z);
	q.normalize();

	ctx.offsetRotationEuler = q.toRotationMatrix().eulerAngles(2, 1, 0) * 180.0 / EIGEN_PI;

	for (int i = 0; i < 3; i++)
		ctx.offsetTranslationCm(i) = ctx.relativeTranslation.v[i] * 100.0;
}

void ApplyOffsetEditing(CalibrationContext &ctx)
{
	Eigen::Vector3d euler = ctx.offsetRotationEuler * EIGEN_PI / 180.0;

	Eigen::Quaterniond q =
		Eigen::AngleAxisd(euler(0), Eigen::Vector3d::UnitZ()) *
		Eigen::AngleAxisd(euler(1), Eigen::Vector3d::UnitY()) *
		Eigen::AngleAxisd(euler(2), Eigen::Vector3d::UnitX());
	q.normalize();

	ctx.relativeRotation.w = q.w();
	ctx.relativeRotation.x = q.x();
	ctx.relativeRotation.y = q.y();
	ctx.relativeRotation.z = q.z();

	for (int i = 0; i < 3; i++)
		ctx.relativeTranslation.v[i] = ctx.offsetTranslationCm(i) * 0.01;

	ctx.validRelativeOffset = true;
}

void SendOneEuroParams()
{
	protocol::Request req(protocol::RequestType_SetOneEuro);
	req.set_one_euro.head_enabled = CalCtx.headFilterEnabled;
	req.set_one_euro.head = CalCtx.headFilterParams;
	req.set_one_euro.drift = CalCtx.driftFilterParams;

	try
	{
		Driver.SendBlocking(req);
	}
	catch (const std::runtime_error &e)
	{
		std::cerr << "Failed to send One Euro params: " << e.what() << std::endl;
	}
}

void SendHmdTrackerCommand(uint32_t hmdID, uint32_t trackerID, bool enabled)
{
	protocol::Request req(protocol::RequestType_SetHmdTracker);
	req.set_hmd_tracker.hmd_id = hmdID;
	req.set_hmd_tracker.tracker_id = trackerID;
	req.set_hmd_tracker.enabled = enabled;
	req.set_hmd_tracker.slam_fallback = CalCtx.fallbackToSlam;
	req.set_hmd_tracker.prediction_time = CalCtx.predictionTime;
	req.set_hmd_tracker.hide_tracker = CalCtx.hideHmdTracker;
	req.set_hmd_tracker.offset_rotation = CalCtx.relativeRotation;
	req.set_hmd_tracker.offset_translation = CalCtx.relativeTranslation;
	Driver.SendBlocking(req);
}

// https://stackoverflow.com/questions/12374087/average-of-multiple-quaternions/27410865
void ComputeRelativeOffset(CalibrationContext &ctx, const std::vector<Sample> &samples, const Eigen::Matrix3d &calRot, const Eigen::Vector3d &calTrans, double calScale)
{
	if (samples.empty())
		return;

	Eigen::Matrix4d quatAccum = Eigen::Matrix4d::Zero();
	Eigen::Vector3d transAccum = Eigen::Vector3d::Zero();

	for (auto &sample : samples)
	{
		Eigen::Matrix3d trackerRot = calRot * sample.target.rot;
		Eigen::Vector3d trackerTrans = calScale * (calRot * sample.target.trans) + calTrans;

		Eigen::Matrix3d offsetRot = trackerRot.transpose() * sample.ref.rot;
		Eigen::Vector3d offsetTrans = trackerRot.transpose() * (sample.ref.trans - trackerTrans);

		Eigen::Quaterniond q(offsetRot);
		Eigen::Vector4d v(q.w(), q.x(), q.y(), q.z());
		quatAccum += v * v.transpose();
		transAccum += offsetTrans;
	}

	Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(quatAccum);
	Eigen::Vector4d avg = solver.eigenvectors().col(3).normalized();

	Eigen::Quaterniond q(avg(0), avg(1), avg(2), avg(3));
	q.normalize();
	if (q.w() < 0)
		q.coeffs() = -q.coeffs();

	transAccum /= (double)samples.size();

	ctx.relativeRotation.w = q.w();
	ctx.relativeRotation.x = q.x();
	ctx.relativeRotation.y = q.y();
	ctx.relativeRotation.z = q.z();
	ctx.relativeTranslation.v[0] = transAccum.x();
	ctx.relativeTranslation.v[1] = transAccum.y();
	ctx.relativeTranslation.v[2] = transAccum.z();
	ctx.validRelativeOffset = true;
}

static_assert(vr::k_unTrackedDeviceIndex_Hmd == 0, "HMD index expected to be 0");

void ScanAndApplyProfile(CalibrationContext &ctx)
{
	char buffer[vr::k_unMaxPropertyStringSize];
	ctx.enabled = ctx.validProfile;

	if (ctx.enabled)
	{
		ctx.targetID = vr::k_unTrackedDeviceIndexInvalid;
		if (!ctx.trackerSerial.empty())
		{
			for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
			{
				if (vr::VRSystem()->GetTrackedDeviceClass(id) == vr::TrackedDeviceClass_Invalid)
					continue;
				if (GetDeviceSerial(id) == ctx.trackerSerial)
				{
					ctx.targetID = id;
					break;
				}
			}
		}
	}


	bool overrideActive = ctx.enabled && ctx.validRelativeOffset && ctx.targetID != vr::k_unTrackedDeviceIndexInvalid;

	// Seeded once, with the headset's own system. Whatever else is present, that one is genuinely in
	// the space the correction maps out of.
	std::string hmdSystem = GetDeviceTrackingSystem(vr::k_unTrackedDeviceIndex_Hmd);

	if (ctx.syncedSystems.empty() && !hmdSystem.empty())
		ctx.syncedSystems.push_back(hmdSystem);

	for (uint32_t id = 0; overrideActive && id < vr::k_unMaxTrackedDeviceCount; ++id)
	{
		auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
		if (deviceClass == vr::TrackedDeviceClass_Invalid)
			continue;

		bool sync = ctx.continuousSync
			&& id != vr::k_unTrackedDeviceIndex_Hmd
			&& deviceClass != vr::TrackedDeviceClass_TrackingReference;

		if (sync)
		{
			vr::ETrackedPropertyError err = vr::TrackedProp_Success;
			vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize, &err);

			std::string system = err == vr::TrackedProp_Success ? std::string(buffer) : std::string();

			// The target's own devices are excluded whatever the list says - they are already in the
			// space everything else is being corrected into.
			sync = !system.empty()
				&& system != ctx.targetTrackingSystem
				&& ctx.IsSystemSynced(system);
		}

		protocol::Request req(protocol::RequestType_SetSlamSync);
		req.set_slam_sync = { id, sync };
		Driver.SendBlocking(req);
	}

	if (overrideActive)
	{
		SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, ctx.targetID, true);
	}
	else
	{
		SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);
	}

	SendOneEuroParams();

	UpdateBoundary(ctx, overrideActive);
}

static void BeginSamplingPhase(CalibrationContext &ctx, uint32_t targetID)
{
	ctx.targetID = targetID;
	ctx.targetTrackingSystem = GetDeviceTrackingSystem(targetID);
	ctx.hmdSerial = GetDeviceSerial(vr::k_unTrackedDeviceIndex_Hmd);
	ctx.trackerSerial = GetDeviceSerial(targetID);


	SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

	ctx.state = CalibrationState::Sampling;
	ctx.wantedUpdateInterval = 0.0;
}

static std::vector<Sample> collectedSamples;
static int coplanarRetries = 0;

void StartCalibration()
{
	CalCtx.state = CalibrationState::Begin;
	CalCtx.wantedUpdateInterval = 0.0;
	Detection.Clear();
	collectedSamples.clear();
	coplanarRetries = 0;
}

static void AbortAndRestoreProfile(CalibrationContext &ctx)
{
	LoadProfile(ctx);
	ctx.state = CalibrationState::None;
	collectedSamples.clear();
	coplanarRetries = 0;
}

void CalibrationTick(double time)
{
	if (!vr::VRSystem())
		return;

	auto &ctx = CalCtx;
	if ((time - ctx.timeLastTick) < 0.05)
		return;

	ctx.timeLastTick = time;
	vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0.0f, ctx.devicePoses, vr::k_unMaxTrackedDeviceCount);

	// Before the state machine, and outside it. Every branch below returns early, so anything
	// hanging off ScanAndApplyProfile only runs while idle - which meant the wizard stopped
	// updating the instant calibration began, and sat on the detection page watching the sampler's
	// progress bar instead.
	UpdateFloorFix(ctx);
	UpdateWizard(ctx);

	if (ctx.state == CalibrationState::None)
	{
		ctx.wantedUpdateInterval = 1.0;

		if ((time - ctx.timeLastScan) >= 1.0)
		{
			ScanAndApplyProfile(ctx);
			ctx.timeLastScan = time;
		}
		return;
	}

	if (ctx.state == CalibrationState::Editing)
	{
		ctx.wantedUpdateInterval = 0.1;

		if ((time - ctx.timeLastScan) >= 0.1)
		{
			ScanAndApplyProfile(ctx);
			ctx.timeLastScan = time;
		}
		return;
	}

	if (ctx.state == CalibrationState::Begin)
	{
		SendHmdTrackerCommand(vr::k_unTrackedDeviceIndex_Hmd, vr::k_unTrackedDeviceIndexInvalid, false);

		if (vr::VRSystem()->GetTrackedDeviceClass(vr::k_unTrackedDeviceIndex_Hmd) != vr::TrackedDeviceClass_HMD ||
			!ctx.devicePoses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid)
		{
			ctx.state = CalibrationState::None;
			ctx.wizard.message = "No tracking headset found.";
			return;
		}

		// Any generic tracker that is reporting a pose, whatever driver it belongs to. Which system
		// it came from is deliberately not part of this: the calibration fits the relationship
		// between two spaces from motion alone, so a SlimeVR, PICO or lighthouse tracker are all
		// the same problem, and one sharing the headset's own tracking system is still a valid
		// target rather than something to exclude.
		Detection.Clear();
		for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
		{
			if (vr::VRSystem()->GetTrackedDeviceClass(id) != vr::TrackedDeviceClass_GenericTracker)
				continue;
			if (!ctx.devicePoses[id].bPoseIsValid)
				continue;

			Detection.candidates.push_back(id);
		}

		if (Detection.candidates.empty())
		{
			ctx.state = CalibrationState::None;
			ctx.wizard.message = "No tracked trackers found - make sure the one on your headset is on and visible.";
			return;
		}

		if (Detection.candidates.size() == 1)
		{
			ctx.targetID = Detection.candidates[0];
			BeginSamplingPhase(ctx, Detection.candidates[0]);
			return;
		}

		Detection.candidateSpeeds.resize(Detection.candidates.size());
		ctx.state = CalibrationState::Detect;
		ctx.wantedUpdateInterval = 0.0;
		return;
	}

	if (ctx.state == CalibrationState::Detect)
	{
		if (!ctx.devicePoses[vr::k_unTrackedDeviceIndex_Hmd].bPoseIsValid)
			return;

		Eigen::Matrix3d hmdRot = Pose(ctx.devicePoses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking).rot;

		std::vector<Eigen::Matrix3d> curRot(Detection.candidates.size());
		for (size_t i = 0; i < Detection.candidates.size(); i++)
			curRot[i] = Pose(ctx.devicePoses[Detection.candidates[i]].mDeviceToAbsoluteTracking).rot;

		double dt = time - Detection.prevTime;
		if (Detection.havePrev && dt > 1e-4)
		{
			Detection.hmdSpeeds.push_back(AngularSpeedBetween(hmdRot, Detection.prevRot[0], dt));
			for (size_t i = 0; i < Detection.candidates.size(); i++)
				Detection.candidateSpeeds[i].push_back(AngularSpeedBetween(curRot[i], Detection.prevRot[i + 1], dt));

			CalCtx.sampleProgress = (int) Detection.hmdSpeeds.size();
			CalCtx.sampleTarget = 40;
		}

		Detection.prevRot.assign(1, hmdRot);
		Detection.prevRot.insert(Detection.prevRot.end(), curRot.begin(), curRot.end());
		Detection.prevTime = time;
		Detection.havePrev = true;

		if ((int) Detection.hmdSpeeds.size() < 40)
			return;

		double hmdPeak = 0;
		for (double s : Detection.hmdSpeeds)
			hmdPeak = max(hmdPeak, s);

		if (hmdPeak < 0.5)
		{
			Detection.Clear();
			ctx.state = CalibrationState::None;
			ctx.wizard.message = "Not enough head movement to tell the trackers apart - move your head more this time.";
			return;
		}

		double bestCorr = -2, secondCorr = -2;
		int bestIdx = -1;
		for (size_t i = 0; i < Detection.candidates.size(); i++)
		{
			double corr = PearsonCorrelation(Detection.hmdSpeeds, Detection.candidateSpeeds[i]);
			if (corr > bestCorr)
			{
				secondCorr = bestCorr;
				bestCorr = corr;
				bestIdx = (int) i;
			}
			else if (corr > secondCorr)
			{
				secondCorr = corr;
			}
		}

		if (bestIdx == -1 || bestCorr < 0.7 || (bestCorr - secondCorr) < 0.1)
		{
			Detection.Clear();
			ctx.state = CalibrationState::None;
			ctx.wizard.message = "Couldn't tell which tracker is on your head - keep the others still while you move.";
			return;
		}

		uint32_t targetID = Detection.candidates[bestIdx];
		Detection.Clear();
		BeginSamplingPhase(ctx, targetID);
		return;
	}

	// Detection runs straight into sampling, so without a way to hold here the head-movement step
	// would start collecting while its instructions were still being read - and the samples taken
	// while standing still are exactly the useless ones.
	if (ctx.samplingPaused)
		return;

	auto sample = CollectSample(ctx);
	if (!sample.valid)
	{
		return;
	}

	auto &samples = collectedSamples;
	samples.push_back(sample);

	CalCtx.sampleProgress = (int)samples.size();
	CalCtx.sampleTarget = (int)CalCtx.SampleCount();

	if (samples.size() >= CalCtx.SampleCount())
	{

		double axisVariance = SecondAxisVariance(samples);
		if (axisVariance < AxisVarianceThreshold)
		{
			if (++coplanarRetries >= 10)
			{
					ctx.wizard.message = "The movements were too flat - try turning your head about different axes, not just side to side.";
				AbortAndRestoreProfile(ctx);
				return;
			}

			samples.erase(samples.begin(), samples.begin() + samples.size() / 4);
			return;
		}
		coplanarRetries = 0;

		ctx.calibratedRotation = CalibrateRotation(samples);

		Eigen::Vector3d eulerRad = ctx.calibratedRotation * EIGEN_PI / 180.0;
		Eigen::Matrix3d calRot =
			(Eigen::AngleAxisd(eulerRad(0), Eigen::Vector3d::UnitZ()) *
			 Eigen::AngleAxisd(eulerRad(1), Eigen::Vector3d::UnitY()) *
			 Eigen::AngleAxisd(eulerRad(2), Eigen::Vector3d::UnitX())).toRotationMatrix();

		double calScale = 1.0;
		ctx.calibratedScale = calScale;
		ctx.targetModelScale = GetTrackerModelScale(ctx.targetID);

		ctx.calibratedTranslation = CalibrateTranslation(samples, calRot, calScale);
		Eigen::Vector3d calTransM = ctx.calibratedTranslation * 0.01;

		Eigen::Vector3d hmdToTarget = ComputeRefToTargetOffset(samples, calRot, calTransM, calScale);
		double rmsError = RetargetingErrorRMS(samples, hmdToTarget, calRot, calTransM, calScale);


		// TODO: this is an problem for future considering automatic calibration fixing.
		if (rmsError > 0.1)
		{
			ctx.wizard.message = "The result was too noisy to trust - move more slowly and smoothly, and check the tracker is firmly attached.";
			AbortAndRestoreProfile(ctx);
			return;
		}

		ComputeRelativeOffset(ctx, samples, calRot, calTransM, calScale);

		ctx.validProfile = true;
		ctx.calibrationRmsError = rmsError;
		SaveProfile(ctx);

	
		if (CalCtx.notificationId != 0) {
			vr::VRNotifications()->RemoveNotification(CalCtx.notificationId);
			CalCtx.notificationId = 0;
		}


		ctx.state = CalibrationState::None;
		samples.clear();
	}
}

void LoadChaperoneBounds()
{
	vr::VRChaperoneSetup()->RevertWorkingCopy();

	uint32_t quadCount = 0;
	vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &quadCount);

	CalCtx.chaperone.geometry.resize(quadCount);

	// Nothing to copy is not the same as having copied nothing - a universe with no boundary would
	// otherwise be stored as a valid empty one and then written back over a real one later.
	if (quadCount == 0)
	{
		CalCtx.chaperone.valid = false;
		return;
	}

	vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(&CalCtx.chaperone.geometry[0], &quadCount);
	vr::VRChaperoneSetup()->GetWorkingStandingZeroPoseToRawTrackingPose(&CalCtx.chaperone.standingCenter);
	vr::VRChaperoneSetup()->GetWorkingPlayAreaSize(&CalCtx.chaperone.playSpaceSize.v[0], &CalCtx.chaperone.playSpaceSize.v[1]);
	CalCtx.chaperone.valid = true;
}

void ApplyChaperoneBounds()
{
	if (!CalCtx.chaperone.valid)
		return;

	// Hiding the preview first because a stale one survives the revert otherwise.
	vr::VRChaperoneSetup()->HideWorkingSetPreview();
	vr::VRChaperoneSetup()->RevertWorkingCopy();

	// Not called at all when there is nothing to set. Handing it a null pointer with a count of
	// zero is asking an API to be careful about something it has no reason to expect, and an empty
	// boundary is the normal case here rather than a rare one.
	if (!CalCtx.chaperone.geometry.empty())
	{
		vr::VRChaperoneSetup()->SetWorkingCollisionBoundsInfo(
			&CalCtx.chaperone.geometry[0], (uint32_t)CalCtx.chaperone.geometry.size());
	}
	vr::VRChaperoneSetup()->SetWorkingStandingZeroPoseToRawTrackingPose(&CalCtx.chaperone.standingCenter);
	vr::VRChaperoneSetup()->SetWorkingPlayAreaSize(CalCtx.chaperone.playSpaceSize.v[0], CalCtx.chaperone.playSpaceSize.v[1]);

	vr::VRChaperoneSetup()->CommitWorkingCopy(vr::EChaperoneConfigFile_Live);

	// Reverting straight after committing is not a no-op: the commit pushes the working copy out to
	// live, and the revert pulls live back in, which is what makes everything downstream pick the
	// new bounds up. Without it the record on disk is right and nothing acts on it - which is what
	// people work around by hand, toggling chaperone settings until the boundary appears.
	//
	// Technique from OpenVR-AdvancedSettings (GPL-3.0), MoveCenterTabController::updateChaperoneResetData.
	vr::VRChaperoneSetup()->RevertWorkingCopy();
}

// How far a device's tracked origin sits above the surface it is resting on. Empirical per model,
// and different depending on which way up it is, because the origin is not centred in the shell.
//
// Only the two that are actually known. Anything else measures its raw origin, which is a couple of
// centimetres off and silently so - StartFloorFix says as much rather than pretending otherwise.
void BuildBoundary(CalibrationContext &ctx, float sizeX, float sizeZ)
{
	if (sizeX < 0.5f) sizeX = 0.5f;
	if (sizeZ < 0.5f) sizeZ = 0.5f;

	// No quads. The universe needs a chaperone record so SteamVR treats it as calibrated and stops
	// asking for room setup - which is the part that takes SteamVR down on these headsets - but a
	// boundary we invented would be walls that are not there. An empty one is a real answer: the
	// record exists, the play space is defined, and nothing is drawn.
	ctx.chaperone.geometry.clear();
	ctx.chaperone.playSpaceSize = { sizeX, sizeZ };

	// Left where it is if we already have one, so rebuilding at a different size does not also
	// move the floor the user just set.
	if (!ctx.chaperone.valid)
	{
		ctx.chaperone.standingCenter = {};
		ctx.chaperone.standingCenter.m[0][0] = 1.0f;
		ctx.chaperone.standingCenter.m[1][1] = 1.0f;
		ctx.chaperone.standingCenter.m[2][2] = 1.0f;
	}

	ctx.chaperone.valid = true;

	SaveProfile(ctx);
	ApplyChaperoneBounds();
}

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kHalfPi = kPi / 2.0;

static bool FloorModelOffset(uint32_t deviceId, bool faceUp, double &offset)
{
	char type[64] = {};
	auto err = vr::TrackedProp_Success;
	vr::VRSystem()->GetStringTrackedDeviceProperty(deviceId, vr::Prop_ControllerType_String,
		type, sizeof(type), &err);

	if (err != vr::TrackedProp_Success)
		return false;

	if (!strcmp(type, "vive_controller"))
	{
		offset = faceUp ? 0.0064 : 0.0316;
		return true;
	}

	if (!strcmp(type, "knuckles"))
	{
		offset = faceUp ? 0.0311 : 0.034;
		return true;
	}

	return false;
}

void StartFloorFix(CalibrationContext &ctx)
{
	auto &fix = ctx.floorFix;

	fix.reset();

	if (!ctx.chaperone.valid)
	{
		fix.state = FloorFixState::Failed;
		fix.message = "No boundary yet - build one first.";
		return;
	}

	fix.state = FloorFixState::Measuring;
	fix.sampleStart = std::chrono::steady_clock::now();
	fix.secondsLeft = fix.sampleSeconds;
	fix.message = "Measuring, leave the controller where it is.";
}

static void AccumulateFloorSample(CalibrationContext::FloorFix::Candidate &c, uint32_t id,
	const vr::TrackedDevicePose_t &pose)
{
	if (id == vr::k_unTrackedDeviceIndexInvalid)
		return;
	if (!pose.bPoseIsValid || !pose.bDeviceIsConnected || pose.eTrackingResult != vr::TrackingResult_Running_OK)
		return;

	const auto &m = pose.mDeviceToAbsoluteTracking.m;
	double roll = std::atan2((double)m[1][0], (double)m[1][1]);

	c.id = id;

	if (c.samples == 0)
	{
		c.y = m[1][3];
		c.roll = roll;
	}
	else
	{
		c.y += ((double)m[1][3] - c.y) / (c.samples + 1);

		// Averaged as an angle, not a number: a controller sitting near the wrap point would
		// otherwise average to roughly the opposite of where it is.
		double diff = roll - c.roll;
		if (diff > kPi) diff -= 2.0 * kPi;
		else if (diff < -kPi) diff += 2.0 * kPi;

		c.roll += diff / (c.samples + 1);
		if (c.roll > kPi) c.roll -= 2.0 * kPi;
		else if (c.roll < -kPi) c.roll += 2.0 * kPi;
	}

	c.samples++;
}

void UpdateFloorFix(CalibrationContext &ctx)
{
	auto &fix = ctx.floorFix;

	if (fix.state != FloorFixState::Measuring)
		return;

	auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now() - fix.sampleStart).count();

	int left = fix.sampleSeconds - (int)(elapsed / 1000);
	fix.secondsLeft = left > 0 ? left : 0;

	uint32_t leftId = vr::VRSystem()->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_LeftHand);
	uint32_t rightId = vr::VRSystem()->GetTrackedDeviceIndexForControllerRole(vr::TrackedControllerRole_RightHand);

	if (leftId != vr::k_unTrackedDeviceIndexInvalid)
		AccumulateFloorSample(fix.left, leftId, ctx.devicePoses[leftId]);
	if (rightId != vr::k_unTrackedDeviceIndexInvalid)
		AccumulateFloorSample(fix.right, rightId, ctx.devicePoses[rightId]);

	if (elapsed < fix.sampleSeconds * 1000)
		return;

	// Decided at the end, on the averages, rather than on whichever happened to be lower at the
	// first frame - which is how the hand still being lowered wins over the one already down.
	const CalibrationContext::FloorFix::Candidate *chosen = nullptr;

	if (fix.left.samples > 0 && fix.right.samples > 0)
		chosen = fix.left.y < fix.right.y ? &fix.left : &fix.right;
	else if (fix.left.samples > 0)
		chosen = &fix.left;
	else if (fix.right.samples > 0)
		chosen = &fix.right;

	if (!chosen)
	{
		fix.state = FloorFixState::Failed;
		fix.message = "No tracked controller found.";
		return;
	}

	fix.referenceDevice = chosen->id;

	bool faceUp = std::abs(chosen->roll) <= kHalfPi;
	bool known = FloorModelOffset(fix.referenceDevice, faceUp, fix.modelOffset);

	// devicePoses are sampled in TrackingUniverseRawAndUncalibrated, and the standing pose is the
	// standing origin expressed in that same raw space - so the floor is simply where the device
	// is, less however far its origin sits above the surface it is lying on.
	double floorY = chosen->y - fix.modelOffset;
	double shift = floorY - ctx.chaperone.standingCenter.m[1][3];

	// Assigned, not accumulated. The measurement is an absolute height in raw space, so adding it
	// to whatever was already there would double the correction every time this is run.
	ctx.chaperone.standingCenter.m[1][3] = (float)floorY;

	SaveProfile(ctx);
	ApplyChaperoneBounds();

	char buf[256];
	snprintf(buf, sizeof buf,
		"Floor moved %+.1f mm using the %s controller (at %.1f mm, %s offset %.1f mm%s).",
		shift * 1000.0, chosen == &fix.left ? "left" : "right", chosen->y * 1000.0,
		faceUp ? "face-up" : "face-down", fix.modelOffset * 1000.0,
		known ? "" : ", model unknown so assumed zero");

	fix.state = FloorFixState::Done;
	fix.message = buf;
}

const char *WizardPoseInstruction(const CalibrationContext &ctx)
{
	if (ctx.state == CalibrationState::Detect)
		return "Move your head around so the headset tracker can be identified.";

	switch (ctx.wizard.poseStep)
	{
	case 0:  return "Slowly turn your head to the left.";
	case 1:  return "Now slowly back to the right.";
	case 2:  return "Back to the centre.";
	default: return "Now slowly look up, then back down.";
	}
}

double WizardStandingHeight(const CalibrationContext &ctx)
{
	const auto &m = ctx.devicePoses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking.m;
	return (double)m[1][3] - (double)ctx.chaperone.standingCenter.m[1][3];
}

void WizardAdjustHeight(CalibrationContext &ctx, double deltaMeters)
{
	// The head is where it is, so a height that reads wrong means the floor is in the wrong place -
	// and raising the reported height means lowering the floor.
	ctx.chaperone.standingCenter.m[1][3] -= (float)deltaMeters;

	SaveProfile(ctx);
	ApplyChaperoneBounds();
}

static void WizardRecenter(CalibrationContext &ctx)
{
	const auto &m = ctx.devicePoses[vr::k_unTrackedDeviceIndex_Hmd].mDeviceToAbsoluteTracking.m;

	// Yaw only. Pitch and roll of the head are how someone happens to be holding it, not where they
	// want the room to face, and folding them in would tilt the whole play space.
	double yaw = std::atan2((double)m[0][2], (double)m[2][2]);
	float c = (float)std::cos(yaw), s = (float)std::sin(yaw);

	float floorY = ctx.chaperone.standingCenter.m[1][3];

	ctx.chaperone.standingCenter = {};
	ctx.chaperone.standingCenter.m[0][0] = c;
	ctx.chaperone.standingCenter.m[0][2] = s;
	ctx.chaperone.standingCenter.m[1][1] = 1.0f;
	ctx.chaperone.standingCenter.m[2][0] = -s;
	ctx.chaperone.standingCenter.m[2][2] = c;

	// Height is kept - it was measured off the floor and has nothing to do with where the centre is.
	ctx.chaperone.standingCenter.m[0][3] = m[0][3];
	ctx.chaperone.standingCenter.m[1][3] = floorY;
	ctx.chaperone.standingCenter.m[2][3] = m[2][3];

	SaveProfile(ctx);
	ApplyChaperoneBounds();
}

bool WizardCountdown(const CalibrationContext &ctx, int &secondsLeft, const char *&caption)
{
	switch (ctx.wizard.page)
	{
	case WizardPage::PoseSampling:
		secondsLeft = ctx.wizard.secondsLeft;
		caption = WizardPoseInstruction(ctx);
		return true;

	case WizardPage::FloorSampling:
		secondsLeft = ctx.floorFix.secondsLeft;
		caption = "Leave the controller where it is.";
		return true;

	case WizardPage::RecenterSampling:
		secondsLeft = ctx.wizard.secondsLeft;
		caption = "Hold still.";
		return true;

	default:
		return false;
	}
}

void StartWizard(CalibrationContext &ctx)
{
	ctx.wizard.reset();
	ctx.wizard.page = WizardPage::Intro;
	ctx.floorFix.reset();
	ctx.samplingPaused = false;
}

void WizardBack(CalibrationContext &ctx)
{
	auto &wiz = ctx.wizard;

	switch (wiz.page)
	{
	case WizardPage::DetectIntro:
		wiz.page = WizardPage::Intro;
		break;

	case WizardPage::TrackerFound:
	case WizardPage::PoseIntro:
		// Backing out abandons the run rather than leaving a paused sampler holding a target that
		// the next attempt would re-detect anyway. Rejecting the tracker lands here too - there is
		// nothing to keep from a run aimed at the wrong device.
		ctx.samplingPaused = false;
		ctx.state = CalibrationState::None;
		wiz.message.clear();
		wiz.page = WizardPage::DetectIntro;
		break;

	case WizardPage::Result:
		wiz.page = WizardPage::Intro;
		break;

	case WizardPage::FloorIntro:
		wiz.page = WizardPage::Result;
		break;

	case WizardPage::FloorResult:
		ctx.floorFix.reset();
		wiz.page = WizardPage::FloorIntro;
		break;

	case WizardPage::RecenterIntro:
		wiz.page = WizardPage::FloorResult;
		break;

	default:
		break;
	}
}

void WizardNext(CalibrationContext &ctx)
{
	auto &wiz = ctx.wizard;

	switch (wiz.page)
	{
	case WizardPage::Intro:
		wiz.page = WizardPage::DetectIntro;
		break;

	case WizardPage::TrackerFound:
		wiz.page = WizardPage::PoseIntro;
		break;

	case WizardPage::PoseIntro:
	{
		ctx.samplingPaused = false;
		wiz.message.clear();

		// Spread over however long the sampler will take: ticks run at 20 Hz, so the sample target
		// is its own rough duration. Floored at two seconds so a small target still leaves time to
		// read each instruction and act on it.
		int totalSeconds = ctx.sampleTarget > 0 ? (int)(ctx.sampleTarget * 0.05) : 8;
		wiz.poseStepSeconds = max(2, totalSeconds / wiz.poseSteps);

		wiz.page = WizardPage::PoseSampling;
		wiz.poseStep = 0;
		wiz.stepStart = std::chrono::steady_clock::now();
		wiz.secondsLeft = wiz.poseStepSeconds;
		break;
	}

	case WizardPage::DetectIntro:
		wiz.page = WizardPage::Detecting;
		wiz.message.clear();

		ctx.sampleProgress = 0;
		ctx.sampleTarget = 40;

		StartCalibration();
		break;

	case WizardPage::Result:
		// Anything above five millimetres of residual is worth a second look, so the confirm is
		// raised rather than the page simply advancing.
		if (ctx.calibrationRmsError > 0.005 && !wiz.confirmPoorResult)
		{
			wiz.confirmPoorResult = true;
			return;
		}

		wiz.confirmPoorResult = false;
		wiz.page = WizardPage::FloorIntro;
		break;

	case WizardPage::FloorIntro:
		// The empty record goes in before the floor is measured, so there is something calibrated
		// for the floor to be written into.
		BuildBoundary(ctx);

		wiz.page = WizardPage::FloorSampling;
		StartFloorFix(ctx);
		break;

	case WizardPage::FloorResult:
		wiz.page = WizardPage::RecenterIntro;
		break;

	case WizardPage::RecenterIntro:
		wiz.page = WizardPage::RecenterSampling;
		wiz.stepStart = std::chrono::steady_clock::now();
		wiz.secondsLeft = wiz.recenterSeconds;
		break;

	case WizardPage::Done:
		wiz.reset();
		break;

	default:
		break;
	}
}

void UpdateWizard(CalibrationContext &ctx)
{
	auto &wiz = ctx.wizard;

	auto elapsedMs = [&wiz]() {
		return (int)std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - wiz.stepStart).count();
	};

	switch (wiz.page)
	{
	case WizardPage::Detecting:
		// Detection hands straight over to sampling, so the sampler is held while its instructions
		// are read rather than collecting stationary samples behind the page.
		if (ctx.state == CalibrationState::Sampling)
		{
			ctx.samplingPaused = true;

			std::string model = GetDeviceModelNumber(ctx.targetID);
			wiz.trackerLabel = model.empty()
				? ctx.trackerSerial
				: model + "  (" + ctx.trackerSerial + ")";

			wiz.page = WizardPage::TrackerFound;
		}
		else if (ctx.state == CalibrationState::None)
		{
			// Detection gave up. Back to its own instructions rather than out of the wizard, so
			// the reason is on screen and trying again is one press.
			wiz.page = WizardPage::DetectIntro;
		}
		break;

	case WizardPage::PoseSampling:
	{
		// The four movements are timed, so the countdown on screen is a real one. The sampler runs
		// underneath the whole time and finishes when it has what it needs - which is what actually
		// ends this page.
		int elapsed = elapsedMs();
		int left = wiz.poseStepSeconds - elapsed / 1000;
		wiz.secondsLeft = left > 0 ? left : 0;

		if (elapsed >= wiz.poseStepSeconds * 1000 && wiz.poseStep + 1 < wiz.poseSteps)
		{
			wiz.poseStep++;
			wiz.stepStart = std::chrono::steady_clock::now();
			wiz.secondsLeft = wiz.poseStepSeconds;
		}

		// An abort leaves a reason behind; a success does not. Dropping straight out of the wizard
		// on failure is how a run that gave up looked like it had simply finished.
		if (ctx.state == CalibrationState::None)
			wiz.page = wiz.message.empty() ? WizardPage::Result : WizardPage::PoseIntro;

		break;
	}

	case WizardPage::FloorSampling:
		if (ctx.floorFix.state == FloorFixState::Done || ctx.floorFix.state == FloorFixState::Failed)
			wiz.page = WizardPage::FloorResult;
		break;

	case WizardPage::RecenterSampling:
	{
		int elapsed = elapsedMs();
		int left = wiz.recenterSeconds - elapsed / 1000;
		wiz.secondsLeft = left > 0 ? left : 0;

		if (elapsed >= wiz.recenterSeconds * 1000)
		{
			WizardRecenter(ctx);
			wiz.page = WizardPage::Done;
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
void UpdateBoundary(CalibrationContext &ctx, bool overrideActive)
{
	if (!ctx.enabled)
	{
		ctx.chaperone.appliedForOverride = false;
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
	if (ctx.state != CalibrationState::None || ctx.wizard.page != WizardPage::None)
		return;

	if (!overrideActive)
	{
		ctx.chaperone.appliedForOverride = false;
	}
	else if (!ctx.chaperone.appliedForOverride && ctx.chaperone.valid)
	{
		ctx.chaperone.appliedForOverride = true;
		ApplyChaperoneBounds();
	}

	// Copied out of whatever universe we started in, once, and only when the profile has nothing of
	// its own yet. Verbatim: the numbers are in raw tracking space, which does not move when the
	// universe id does, so the same values put the boundary in the same physical place.
	if (!ctx.chaperone.seeded)
	{
		ctx.chaperone.seeded = true;

		if (!ctx.chaperone.valid)
		{
			LoadChaperoneBounds();
			if (ctx.chaperone.valid)
				SaveProfile(ctx);
		}
	}
}
