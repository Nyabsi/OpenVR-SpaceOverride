// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include "IPCServer.h"
#include "OneEuroFilter.h"
#include "KalmanFilter.h"

#include <openvr_driver.h>

#include <atomic>

class ServerTrackedDeviceProvider : public vr::IServerTrackedDeviceProvider
{
public:
	////// Start vr::IServerTrackedDeviceProvider functions

	/** initializes the driver. This will be called before any other methods are called. */
	virtual vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;

	/** cleans up the driver right before it is unloaded */
	virtual void Cleanup() override;

	/** Returns the version of the ITrackedDeviceServerDriver interface used by this driver */
	virtual const char * const *GetInterfaceVersions() { return vr::k_InterfaceVersions; }

	/** Allows the driver do to some work in the main loop of the server. */
	virtual void RunFrame() { }

	/** Returns true if the driver wants to block Standby mode. */
	virtual bool ShouldBlockStandbyMode() { return false; }

	/** Called when the system is entering Standby mode. The driver should switch itself into whatever sort of low-power
	* state it has. */
	virtual void EnterStandby() { }

	/** Called when the system is leaving Standby mode. The driver should switch itself back to
	full operation. */
	virtual void LeaveStandby() { }

	////// End vr::IServerTrackedDeviceProvider functions

	ServerTrackedDeviceProvider() : server(this) { }
	void SetHmdTracker(const protocol::SetHmdTracker &cmd);
	void SetSlamSync(const protocol::SetSlamSync &cmd);
	void SetOneEuro(const protocol::SetOneEuro &cmd);
	bool HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t &pose);
	// Changes the space of the pose the compositor rendered with, and nothing else about it. The
	// rendered pose is the only thing that states which instant the frame depicts, so it goes
	// through rather than being replaced.
	//
	// The caller passes it in and writes it back, because the per-eye layer struct differs between
	// interface versions and only the caller knows which layout it is looking at.
	bool TransformSubmitLayerPose(const vr::HmdMatrix34_t &rendered, vr::HmdMatrix34_t &native);


private:
	// Rigid map from the space SteamVR renders in - whatever this driver publishes as the headset
	// pose - into the headset's own: x_native = rotation * (scale * x) + translation.
	struct HeadAlignment
	{
		bool valid = false;
		vr::HmdQuaternion_t rotation = { 1, 0, 0, 0 };
		vr::HmdVector3d_t translation = { 0, 0, 0 };
	};

	void UpdateDrift(const vr::HmdQuaternion_t &correctedRotation, const double (&correctedPosition)[3],
		const vr::HmdQuaternion_t &rawRotation, const double (&rawPosition)[3], bool allowSnap);
	void ApplyDrift(vr::DriverPose_t &pose) const;
	HeadAlignment UpdateHeadAlignment(const vr::HmdQuaternion_t &publishedRotation, const vr::HmdVector3d_t &publishedPosition,
		const vr::HmdQuaternion_t &nativeRotation, const vr::HmdVector3d_t &nativePosition);

	// The velocities left in the pose are the headset's own, in the headset's space; the rotation
	// and position we overwrote it with are in the tracker's. vrserver predicts the render pose by
	// integrating p + v*t across both, so the velocity has to be brought into the frame its own
	// pose lives in.
	//
	// Assumes the headset reports an identity qWorldFromDriverRotation, since that field is zeroed
	// before this runs and a rotated one would be lost by here. Measured as exactly identity on
	// this hardware - the log line in HandleDevicePoseUpdated fires if that ever stops being true.
	void PublishNativeKinematics(vr::DriverPose_t &pose, const HeadAlignment &alignment) const;


	struct TrackerPose
	{
		bool valid = false;
		vr::HmdQuaternion_t rotation = { 1, 0, 0, 0 };
		vr::HmdVector3d_t position = { 0, 0, 0 };
		vr::HmdVector3d_t velocity = { 0, 0, 0 };
		vr::HmdVector3d_t angularVelocity = { 0, 0, 0 };
	};

	TrackerPose ReadDevicePose(uint32_t deviceId, double predictionSeconds);

	IPCServer server;

	struct HmdTracker
	{
		bool enabled = false;
		bool slamFallback = true;
		bool hideTracker = false;
		float predictionTime = 1.0f;
		uint32_t hmdID = vr::k_unTrackedDeviceIndex_Hmd;
		uint32_t trackerID = vr::k_unTrackedDeviceIndexInvalid;
		vr::HmdQuaternion_t offsetRotation = { 1, 0, 0, 0 };
		vr::HmdVector3d_t offsetTranslation = { 0, 0, 0 };
	} hmdTracker;

	bool slamSync[vr::k_unMaxTrackedDeviceCount];

	struct DriftCorrection
	{
		bool valid = false;
		vr::HmdQuaternion_t rotation = { 1, 0, 0, 0 };
		vr::HmdVector3d_t translation = { 0, 0, 0 };

		LARGE_INTEGER lastUpdate = {};
		oneeuro::Quat rotationFilter;
		oneeuro::Vec3 translationFilter;
	} drift;

	struct HeadFilter
	{
		bool enabled = false;
		bool valid = false;
		LARGE_INTEGER lastUpdate = {};
		oneeuro::Quat rotationFilter;
		oneeuro::Vec3 translationFilter;

		void reset() { valid = false; rotationFilter.reset(); translationFilter.reset(); }
	} headFilter;

	// The alignment is solved from two poses taken a short time apart, so it carries an error
	// proportional to head speed - right when still, offset while moving. That error sits at
	// head-motion rates and the alignment underneath it moves at SLAM-drift rates, so a cutoff far
	// below both keeps the second and rejects the first.
	//
	// Costs no view latency: the view comes from the rendered pose, which passes through untouched.
	// All this smooths is which space that pose is expressed in.
	struct AlignmentFilter
	{
		bool primed = false;
		LARGE_INTEGER lastUpdate = {};
		oneeuro::Quat rotationFilter;
		oneeuro::Vec3 translationFilter;

		void reset() { primed = false; rotationFilter.reset(); translationFilter.reset(); }
	} alignmentFilter;


	template <class T>
	struct Published
	{
		std::atomic<uint32_t> sequence{ 0 };
		T value;

		void store(const T &newValue)
		{
			sequence.fetch_add(1, std::memory_order_release);
			std::atomic_thread_fence(std::memory_order_release);
			value = newValue;
			std::atomic_thread_fence(std::memory_order_release);
			sequence.fetch_add(1, std::memory_order_release);
		}

		bool load(T &out) const
		{
			for (int attempt = 0; attempt < 8; attempt++)
			{
				uint32_t before = sequence.load(std::memory_order_acquire);
				if (before & 1u)
					continue;

				std::atomic_thread_fence(std::memory_order_acquire);
				out = value;
				std::atomic_thread_fence(std::memory_order_acquire);

				if (sequence.load(std::memory_order_acquire) == before)
					return out.valid;
			}

			return false;
		}

		void reset() { store(T()); }
	};

	Published<HeadAlignment> headAlignment;

};