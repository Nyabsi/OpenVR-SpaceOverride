// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <cstdint>

#ifndef _OPENVR_API
#include <openvr_driver.h>
#endif

#define OPENVR_SPACECALIBRATOR_PIPE_NAME "\\\\.\\pipe\\OpenVRSpaceOverrideCom"

namespace protocol
{
	const uint32_t Version = 10;

	enum RequestType
	{
		RequestInvalid,
		RequestHandshake,
		RequestSetHmdTracker,
		RequestSetSlamSync,
		RequestSetOneEuro,
	};

	enum ResponseType
	{
		ResponseInvalid,
		ResponseHandshake,
		ResponseSuccess,
	};

	struct Protocol
	{
		uint32_t version = Version;
	};

	struct SetHmdTracker
	{
		uint32_t hmdID;
		uint32_t trackerID;
		bool enabled;
		bool slamFallback;
		bool hideTracker;
		float predictionTime;
		vr::HmdQuaternion_t offsetRotation;
		vr::HmdVector3d_t offsetTranslation;
	};

	struct SetSlamSync
	{
		uint32_t openVRID;
		bool enabled;
	};

	struct OneEuroParams
	{
		double minCutoff;
		double beta;
		double dCutoff;
	};

	struct SetOneEuro
	{
		bool headEnabled;
		OneEuroParams head;
		OneEuroParams drift;
	};

	struct Request
	{
		RequestType type;

		union {
			SetHmdTracker setHmdTracker;
			SetSlamSync setSlamSync;
			SetOneEuro setOneEuro;
		};

		Request() : type(RequestInvalid) { }
		Request(RequestType type) : type(type) { }
	};

	struct Response
	{
		ResponseType type;

		union {
			Protocol protocol;
		};

		Response() : type(ResponseInvalid) { }
		Response(ResponseType type) : type(type) { }
	};
}