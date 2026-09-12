// SPDX-License-Identifier: AGPL-3.0-only

#include "ServerTrackedDeviceProvider.h"
#include "Logging.h"
#include "InterfaceHookInjector.h"

#include "Version.h"

#include <cmath>

inline vr::HmdQuaternion_t operator*(const vr::HmdQuaternion_t& lhs, const vr::HmdQuaternion_t& rhs) {
	return {
		(lhs.w * rhs.w) - (lhs.x * rhs.x) - (lhs.y * rhs.y) - (lhs.z * rhs.z),
		(lhs.w * rhs.x) + (lhs.x * rhs.w) + (lhs.y * rhs.z) - (lhs.z * rhs.y),
		(lhs.w * rhs.y) + (lhs.y * rhs.w) + (lhs.z * rhs.x) - (lhs.x * rhs.z),
		(lhs.w * rhs.z) + (lhs.z * rhs.w) + (lhs.x * rhs.y) - (lhs.y * rhs.x)
	};
}

inline vr::HmdVector3d_t quaternionRotateVector(const vr::HmdQuaternion_t& quat, const double(&vector)[3]) {
	vr::HmdQuaternion_t vectorQuat = { 0.0, vector[0], vector[1] , vector[2] };
	vr::HmdQuaternion_t conjugate = { quat.w, -quat.x, -quat.y, -quat.z };
	auto rotatedVectorQuat = quat * vectorQuat * conjugate;
	return { rotatedVectorQuat.x, rotatedVectorQuat.y, rotatedVectorQuat.z };
}

inline vr::HmdQuaternion_t quaternionNormalize(vr::HmdQuaternion_t q) {
	double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
	if (n > 0.0) {
		q.w /= n; q.x /= n; q.y /= n; q.z /= n;
	}
	return q;
}

inline vr::HmdQuaternion_t quaternionConjugate(const vr::HmdQuaternion_t& q) {
	return { q.w, -q.x, -q.y, -q.z };
}

inline vr::HmdQuaternion_t quaternionProjectYaw(const vr::HmdQuaternion_t& q) {
	double n = std::sqrt(q.w * q.w + q.y * q.y);
	if (n < 1e-9)
		return { 1, 0, 0, 0 };
	return { q.w / n, 0.0, q.y / n, 0.0 };
}

struct Matrix3d
{
	double m[3][3];
};

inline Matrix3d Matrix3d_FromQuaternion(const vr::HmdQuaternion_t& q)
{
	double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
	double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
	double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

	return { {
		{ 1 - 2 * (yy + zz),     2 * (xy - wz),     2 * (xz + wy) },
		{     2 * (xy + wz), 1 - 2 * (xx + zz),     2 * (yz - wx) },
		{     2 * (xz - wy),     2 * (yz + wx), 1 - 2 * (xx + yy) }
	} };
}

template < class T >
inline vr::HmdQuaternion_t HmdQuaternion_FromMatrix(const T& matrix)
{
	vr::HmdQuaternion_t q{};

	q.w = sqrt(fmax(0, 1 + matrix.m[0][0] + matrix.m[1][1] + matrix.m[2][2])) / 2;
	q.x = sqrt(fmax(0, 1 + matrix.m[0][0] - matrix.m[1][1] - matrix.m[2][2])) / 2;
	q.y = sqrt(fmax(0, 1 - matrix.m[0][0] + matrix.m[1][1] - matrix.m[2][2])) / 2;
	q.z = sqrt(fmax(0, 1 - matrix.m[0][0] - matrix.m[1][1] + matrix.m[2][2])) / 2;

	q.x = copysign(q.x, matrix.m[2][1] - matrix.m[1][2]);
	q.y = copysign(q.y, matrix.m[0][2] - matrix.m[2][0]);
	q.z = copysign(q.z, matrix.m[1][0] - matrix.m[0][1]);

	return q;
}

static void WorldPoseOf(const vr::DriverPose_t& pose, vr::HmdQuaternion_t& outRotation, vr::HmdVector3d_t& outPosition)
{
	outRotation = quaternionNormalize(pose.qWorldFromDriverRotation * pose.qRotation * pose.qDriverFromHeadRotation);

	vr::HmdVector3d_t headLocal = quaternionRotateVector(pose.qRotation, pose.vecDriverFromHeadTranslation);
	double driverLocal[3] = {
		pose.vecPosition[0] + headLocal.v[0],
		pose.vecPosition[1] + headLocal.v[1],
		pose.vecPosition[2] + headLocal.v[2]
	};

	vr::HmdVector3d_t world = quaternionRotateVector(pose.qWorldFromDriverRotation, driverLocal);
	outPosition = {
		world.v[0] + pose.vecWorldFromDriverTranslation[0],
		world.v[1] + pose.vecWorldFromDriverTranslation[1],
		world.v[2] + pose.vecWorldFromDriverTranslation[2]
	};
}

static double FilterStep(LARGE_INTEGER& lastUpdate, bool primed)
{
	LARGE_INTEGER now, freq;
	QueryPerformanceCounter(&now);
	QueryPerformanceFrequency(&freq);

	double dt = primed ? (now.QuadPart - lastUpdate.QuadPart) / (double)freq.QuadPart : 0.0;
	lastUpdate = now;
	if (dt <= 0.0 || isnan(dt)) dt = 1.0 / 90.0;
	if (dt > 0.1) dt = 0.1;
	return dt;
}

vr::EVRInitError ServerTrackedDeviceProvider::Init(vr::IVRDriverContext* pDriverContext)
{
	TRACE("ServerTrackedDeviceProvider::Init()");
	VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

	OpenLogFile();
	LOG("OpenVR-SpaceOverride " SPACECAL_VERSION_STRING " loaded");

	memset(slamSync, 0, sizeof slamSync);

	drift.rotationFilter.params = { 3.0, 1.3, 0.6 };
	drift.translationFilter.params = { 3.0, 1.3, 0.6 };
	headFilter.rotationFilter.params = { 5.0, 0.8, 1.0 };
	headFilter.translationFilter.params = { 5.0, 0.8, 1.0 };

	// Far below head motion, so only the space relationship survives it.
	alignmentFilter.rotationFilter.params = { 0.02, 0.0, 1.0 };
	alignmentFilter.translationFilter.params = { 0.02, 0.0, 1.0 };



	InjectHooks(pDriverContext);
	server.Run();

	return vr::VRInitError_None;
}

void ServerTrackedDeviceProvider::Cleanup()
{
	LOG("OpenVR-SpaceOverride unloaded");
	CloseLogFile();

	TRACE("ServerTrackedDeviceProvider::Cleanup()");
	server.Stop();
	DisableHooks();
	VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

void ServerTrackedDeviceProvider::SetHmdTracker(const protocol::SetHmdTracker& cmd)
{
	hmdTracker.enabled = cmd.enabled;
	hmdTracker.slamFallback = cmd.slamFallback;
	hmdTracker.hideTracker = cmd.hideTracker;
	hmdTracker.predictionTime = cmd.predictionTime;
	hmdTracker.hmdID = cmd.hmdID;
	hmdTracker.trackerID = cmd.trackerID;
	hmdTracker.offsetRotation = cmd.offsetRotation;
	hmdTracker.offsetTranslation = cmd.offsetTranslation;

	if (!cmd.enabled)
	{
		headAlignment.reset();
		alignmentFilter.reset();
		drift.valid = false;
		drift.rotationFilter.reset();
		drift.translationFilter.reset();
		headFilter.reset();
		memset(slamSync, 0, sizeof slamSync);
	}
}

void ServerTrackedDeviceProvider::SetSlamSync(const protocol::SetSlamSync& cmd)
{
	if (cmd.openVRID < vr::k_unMaxTrackedDeviceCount)
		slamSync[cmd.openVRID] = cmd.enabled;
}

void ServerTrackedDeviceProvider::SetOneEuro(const protocol::SetOneEuro& cmd)
{
	auto toParams = [](const protocol::OneEuroParams& p) {
		oneeuro::Params out;
		out.minCutoff = p.minCutoff < 0.01 ? 0.01 : p.minCutoff;
		out.beta = p.beta < 0.0 ? 0.0 : p.beta;
		out.dCutoff = p.dCutoff < 0.01 ? 0.01 : p.dCutoff;
		return out;
	};

	headFilter.rotationFilter.params = toParams(cmd.head);
	headFilter.translationFilter.params = toParams(cmd.head);
	drift.rotationFilter.params = toParams(cmd.drift);
	drift.translationFilter.params = toParams(cmd.drift);

	if (headFilter.enabled && !cmd.headEnabled)
		headFilter.reset();
	headFilter.enabled = cmd.headEnabled;
}

void ServerTrackedDeviceProvider::UpdateDrift(const vr::HmdQuaternion_t& correctedRotation, const double(&correctedPosition)[3],
	const vr::HmdQuaternion_t& rawRotation, const double(&rawPosition)[3], bool allowSnap)
{
	vr::HmdQuaternion_t instRot = quaternionProjectYaw(quaternionNormalize(correctedRotation * quaternionConjugate(rawRotation)));
	vr::HmdVector3d_t instRotatedRaw = quaternionRotateVector(instRot, rawPosition);

	vr::HmdVector3d_t instTrans = {
		correctedPosition[0] - instRotatedRaw.v[0],
		correctedPosition[1] - instRotatedRaw.v[1],
		correctedPosition[2] - instRotatedRaw.v[2]
	};

	double dt = FilterStep(drift.lastUpdate, drift.valid);

	if (drift.valid && allowSnap)
	{
		double dx = instTrans.v[0] - drift.translation.v[0];
		double dy = instTrans.v[1] - drift.translation.v[1];
		double dz = instTrans.v[2] - drift.translation.v[2];

		double dot = std::fabs(
			instRot.w * drift.rotation.w + instRot.x * drift.rotation.x +
			instRot.y * drift.rotation.y + instRot.z * drift.rotation.z);
		if (dot > 1.0) dot = 1.0;

		const double snapDistance = 0.02;
		const double snapAngle = 0.0174533;

		if (dx * dx + dy * dy + dz * dz > snapDistance * snapDistance || 2.0 * std::acos(dot) > snapAngle)
		{
			drift.rotationFilter.reset();
			drift.translationFilter.reset();
		}
	}

	drift.rotation = drift.rotationFilter.filter(instRot, dt);
	drift.translation = drift.translationFilter.filter(instTrans, dt);
	drift.valid = true;
}

void ServerTrackedDeviceProvider::ApplyDrift(vr::DriverPose_t& pose) const
{
	pose.qWorldFromDriverRotation = quaternionNormalize(drift.rotation * pose.qWorldFromDriverRotation);

	double worldFromDriver[3] = {
		pose.vecWorldFromDriverTranslation[0],
		pose.vecWorldFromDriverTranslation[1],
		pose.vecWorldFromDriverTranslation[2]
	};
	vr::HmdVector3d_t rotatedTranslation = quaternionRotateVector(drift.rotation, worldFromDriver);
	pose.vecWorldFromDriverTranslation[0] = rotatedTranslation.v[0] + drift.translation.v[0];
	pose.vecWorldFromDriverTranslation[1] = rotatedTranslation.v[1] + drift.translation.v[1];
	pose.vecWorldFromDriverTranslation[2] = rotatedTranslation.v[2] + drift.translation.v[2];
}

ServerTrackedDeviceProvider::TrackerPose ServerTrackedDeviceProvider::ReadDevicePose(uint32_t deviceId, double predictionSeconds)
{
	if (deviceId >= vr::k_unMaxTrackedDeviceCount)
		return TrackerPose();

	vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
	vr::VRServerDriverHost()->GetRawTrackedDevicePoses((float)predictionSeconds, poses, vr::k_unMaxTrackedDeviceCount);

	const auto& tp = poses[deviceId];

	TrackerPose out;
	out.valid = tp.bPoseIsValid;
	if (out.valid)
	{
		out.rotation = HmdQuaternion_FromMatrix(tp.mDeviceToAbsoluteTracking);
		out.position = {
			tp.mDeviceToAbsoluteTracking.m[0][3],
			tp.mDeviceToAbsoluteTracking.m[1][3],
			tp.mDeviceToAbsoluteTracking.m[2][3]
		};
		out.velocity = { tp.vVelocity.v[0], tp.vVelocity.v[1], tp.vVelocity.v[2] };
		out.angularVelocity = { tp.vAngularVelocity.v[0], tp.vAngularVelocity.v[1], tp.vAngularVelocity.v[2] };
	}

	return out;
}

ServerTrackedDeviceProvider::HeadAlignment ServerTrackedDeviceProvider::UpdateHeadAlignment(
	const vr::HmdQuaternion_t& publishedRotation, const vr::HmdVector3d_t& publishedPosition,
	const vr::HmdQuaternion_t& nativeRotation, const vr::HmdVector3d_t& nativePosition)
{
	vr::HmdQuaternion_t rotation = quaternionNormalize(nativeRotation * quaternionConjugate(quaternionNormalize(publishedRotation)));

	double published[3] = { publishedPosition.v[0], publishedPosition.v[1], publishedPosition.v[2] };
	vr::HmdVector3d_t rotated = quaternionRotateVector(rotation, published);
	vr::HmdVector3d_t translation = {
		nativePosition.v[0] - rotated.v[0],
		nativePosition.v[1] - rotated.v[1],
		nativePosition.v[2] - rotated.v[2]
	};

	double dt = FilterStep(alignmentFilter.lastUpdate, alignmentFilter.primed);
	alignmentFilter.primed = true;

	HeadAlignment alignment;
	alignment.valid = true;
	alignment.rotation = alignmentFilter.rotationFilter.filter(rotation, dt);
	alignment.translation = alignmentFilter.translationFilter.filter(translation, dt);

	headAlignment.store(alignment);
	return alignment;
}

void ServerTrackedDeviceProvider::PublishNativeKinematics(vr::DriverPose_t& pose, const HeadAlignment& alignment) const
{
	vr::HmdQuaternion_t intoPublished = quaternionConjugate(alignment.rotation);

	vr::HmdVector3d_t velocity = quaternionRotateVector(intoPublished, pose.vecVelocity);
	vr::HmdVector3d_t acceleration = quaternionRotateVector(intoPublished, pose.vecAcceleration);
	vr::HmdVector3d_t angularVelocity = quaternionRotateVector(intoPublished, pose.vecAngularVelocity);
	vr::HmdVector3d_t angularAcceleration = quaternionRotateVector(intoPublished, pose.vecAngularAcceleration);

	for (int i = 0; i < 3; i++)
	{
		pose.vecVelocity[i] = velocity.v[i];
		pose.vecAcceleration[i] = acceleration.v[i];

		pose.vecAngularVelocity[i] = angularVelocity.v[i];
		pose.vecAngularAcceleration[i] = angularAcceleration.v[i];
	}
}

bool ServerTrackedDeviceProvider::TransformSubmitLayerPose(const vr::HmdMatrix34_t& rendered, vr::HmdMatrix34_t& native)
{
	if (!hmdTracker.enabled)
		return false;

	HeadAlignment alignment;
	if (!headAlignment.load(alignment))
		return false;

	// Applied to the matrix rather than to a quaternion recovered from it: the rendered pose arrives
	// as floats, and the recovery's copysign branches are exactly where a nearly-degenerate basis
	// flips a component's sign.
	Matrix3d basis = Matrix3d_FromQuaternion(alignment.rotation);

	// Rotation only - the translation column stays at the origin. The reprojection uses
	// orientation, and orientation is the part that survives a positional dropout; submitting a
	// position would put re-localisation steps into the view and tie the whole thing to tracking
	// that can go away.
	//
	// Built aside and assigned at the end, because callers pass the same matrix in and out.
	vr::HmdMatrix34_t out{};
	for (int row = 0; row < 3; row++)
	{
		for (int col = 0; col < 3; col++)
		{
			double sum = 0.0;
			for (int k = 0; k < 3; k++)
				sum += basis.m[row][k] * rendered.m[k][col];

			out.m[row][col] = (float)sum;
		}
	}

	native = out;
	return true;
}

bool ServerTrackedDeviceProvider::HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t& pose)
{
	if (hmdTracker.enabled)
	{
		if (hmdTracker.hideTracker && openVRID == hmdTracker.trackerID)
		{
			pose.deviceIsConnected = false;
			return true;
		}

		if (openVRID == hmdTracker.hmdID)
		{
			bool rawUsable = pose.poseIsValid && pose.deviceIsConnected;
			bool rawValid = rawUsable && pose.result == vr::TrackingResult_Running_OK;

			vr::HmdQuaternion_t rawRotation = { 1, 0, 0, 0 };
			vr::HmdVector3d_t rawPosition = { 0, 0, 0 };

			if (rawUsable)
				WorldPoseOf(pose, rawRotation, rawPosition);

			// PublishNativeKinematics assumes qWorldFromDriverRotation is identity, because that
			// field is zeroed before it runs. If the headset ever reports a rotated one, every
			// velocity handed to vrserver is short by exactly that rotation - which is a
			// prediction that leans off-axis, growing with head speed.
			//
			// Logged whenever it changes rather than once, so a headset that recenters mid-session
			// says so instead of leaving us comparing builds. Universe id alongside it, since that
			// is what was being forced when this started.
			if (rawUsable)
			{
				static vr::HmdQuaternion_t lastWorldFromDriver = { 0, 0, 0, 0 };
				const auto &wfd = pose.qWorldFromDriverRotation;

				if (std::fabs(wfd.w - lastWorldFromDriver.w) > 1e-6 ||
					std::fabs(wfd.x - lastWorldFromDriver.x) > 1e-6 ||
					std::fabs(wfd.y - lastWorldFromDriver.y) > 1e-6 ||
					std::fabs(wfd.z - lastWorldFromDriver.z) > 1e-6)
				{
					lastWorldFromDriver = wfd;

					double half = std::acos(wfd.w > 1.0 ? 1.0 : (wfd.w < -1.0 ? -1.0 : wfd.w));

					LOG("HMD qWorldFromDriverRotation = [%.6f %.6f %.6f %.6f] (%.3f deg off identity), "
						"poseTimeOffset %.3f ms, universe %llu",
						wfd.w, wfd.x, wfd.y, wfd.z, half * 2.0 * 57.2957795,
						pose.poseTimeOffset * 1000.0,
						(unsigned long long)vr::VRProperties()->GetUint64Property(
							vr::VRProperties()->TrackedDeviceToPropertyContainer(openVRID),
							vr::Prop_CurrentUniverseId_Uint64));
				}
			}

			vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(openVRID);

			TrackerPose tp = ReadDevicePose(hmdTracker.trackerID,
				(1.0 / vr::VRProperties()->GetFloatProperty(container, vr::Prop_DisplayFrequency_Float)) * hmdTracker.predictionTime);

			if (tp.valid)
			{
				vr::HmdQuaternion_t trackerQuat = tp.rotation;
				vr::HmdVector3d_t trackerSource = tp.position;

				double trackerPos[3] = {
					trackerSource.v[0],
					trackerSource.v[1],
					trackerSource.v[2]
				};

				vr::HmdQuaternion_t hmdRotation = quaternionNormalize(trackerQuat * hmdTracker.offsetRotation);
				vr::HmdVector3d_t offset = quaternionRotateVector(trackerQuat, hmdTracker.offsetTranslation.v);

				pose.qWorldFromDriverRotation = { 1, 0, 0, 0 };
				pose.vecWorldFromDriverTranslation[0] = 0;
				pose.vecWorldFromDriverTranslation[1] = 0;
				pose.vecWorldFromDriverTranslation[2] = 0;

				pose.qDriverFromHeadRotation = { 1, 0, 0, 0 };
				pose.vecDriverFromHeadTranslation[0] = 0;
				pose.vecDriverFromHeadTranslation[1] = 0;
				pose.vecDriverFromHeadTranslation[2] = 0;

				pose.qRotation = hmdRotation;
				pose.vecPosition[0] = trackerPos[0] + offset.v[0];
				pose.vecPosition[1] = trackerPos[1] + offset.v[1];
				pose.vecPosition[2] = trackerPos[2] + offset.v[2];

				if (headFilter.enabled)
				{
					double dt = FilterStep(headFilter.lastUpdate, headFilter.valid);
					headFilter.valid = true;

					pose.qRotation = headFilter.rotationFilter.filter(pose.qRotation, dt);

					vr::HmdVector3d_t headPos = headFilter.translationFilter.filter(
						{ pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2] }, dt);
					pose.vecPosition[0] = headPos.v[0];
					pose.vecPosition[1] = headPos.v[1];
					pose.vecPosition[2] = headPos.v[2];
				}

				double trackerVel[3] = {
					tp.velocity.v[0],
					tp.velocity.v[1],
					tp.velocity.v[2]
				};

				double trackerAngVel[3] = {
					tp.angularVelocity.v[0],
					tp.angularVelocity.v[1],
					tp.angularVelocity.v[2]
				};

				pose.poseIsValid = true;
				pose.deviceIsConnected = true;
				pose.result = vr::TrackingResult_Running_OK;
				pose.shouldApplyHeadModel = false;
				pose.poseTimeOffset = 0;

				if (rawValid)
				{
					double linSpeed = sqrt(
						trackerVel[0] * trackerVel[0] +
						trackerVel[1] * trackerVel[1] +
						trackerVel[2] * trackerVel[2]);

					double angSpeed = sqrt(
						trackerAngVel[0] * trackerAngVel[0] +
						trackerAngVel[1] * trackerAngVel[1] +
						trackerAngVel[2] * trackerAngVel[2]);

					const double maxLinSpeed = 2.75;
					const double maxAngSpeed = 3.5;

					const double steadyLinSpeed = 0.15;
					const double steadyAngSpeed = 0.30;

					if (!drift.valid || (linSpeed < maxLinSpeed && angSpeed < maxAngSpeed))
						UpdateDrift(pose.qRotation, pose.vecPosition, rawRotation, rawPosition.v,
							linSpeed < steadyLinSpeed && angSpeed < steadyAngSpeed);
				}
			}
			else {
				if (!hmdTracker.slamFallback) {
					pose.qWorldFromDriverRotation = { 1, 0, 0, 0 };
					pose.vecWorldFromDriverTranslation[0] = 0;
					pose.vecWorldFromDriverTranslation[1] = 0;
					pose.vecWorldFromDriverTranslation[2] = 0;

					pose.qDriverFromHeadRotation = { 1, 0, 0, 0 };
					pose.vecDriverFromHeadTranslation[0] = 0;
					pose.vecDriverFromHeadTranslation[1] = 0;
					pose.vecDriverFromHeadTranslation[2] = 0;

					pose.qRotation = { 1, 0, 0, 0 };
					pose.vecPosition[0] = 0;
					pose.vecPosition[1] = 0;
					pose.vecPosition[2] = 0;

					for (int i = 0; i < 3; i++)
					{
						pose.vecVelocity[i] = 0;
						pose.vecAngularVelocity[i] = 0;
					}

					pose.poseIsValid = false;
					pose.deviceIsConnected = true;
					pose.result = vr::TrackingResult_Running_OutOfRange;
					pose.shouldApplyHeadModel = false;
					pose.poseTimeOffset = 0;
				}
				else if (drift.valid) {
					ApplyDrift(pose);

					for (int i = 0; i < 3; i++)
					{
						pose.vecVelocity[i] = 0.0;
						pose.vecAngularVelocity[i] = 0.0;
						pose.vecAcceleration[i] = 0.0;
						pose.vecAngularAcceleration[i] = 0.0;
					}
				}
			}

			// Both sides of the alignment, read off the one update that knows both: where the
			// headset says it is, and where we are about to tell SteamVR it is. Published as the
			// alignment rather than as a finished pose - SubmitLayer runs later, on another
			// thread, and a pose composed here would be frozen at the wrong instant.
			//
			// rawUsable, not rawValid. Losing tracking loses position, not orientation - the IMU
			// keeps supplying that - and orientation is the whole of what the reprojection uses.
			// Gating on Running_OK would throw away a good rotation for the sake of a translation
			// that is never submitted.
			if (rawUsable && tp.valid)
			{
				vr::HmdQuaternion_t publishedRotation;
				vr::HmdVector3d_t publishedPosition;
				WorldPoseOf(pose, publishedRotation, publishedPosition);

				HeadAlignment alignment =
					UpdateHeadAlignment(publishedRotation, publishedPosition, rawRotation, rawPosition);

				PublishNativeKinematics(pose, alignment);
			}
		}
		else if (slamSync[openVRID] && drift.valid)
		{
			ApplyDrift(pose);
		}
	}

	return true;
}
