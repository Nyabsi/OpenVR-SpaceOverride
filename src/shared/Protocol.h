// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <stdint.h>

#ifndef _OPENVR_API
#include <openvr_driver.h>
#endif

namespace protocol {
    inline constexpr uint32_t Version = 10;

#ifdef _WIN32
    inline constexpr char PipeName[] = "\\\\.\\pipe\\OpenVRSpaceOverrideCom";
#else
    inline constexpr char SocketName[] = "OpenVRSpaceOverrideCom";
#endif

    enum RequestType {
        RequestType_Invalid,
        RequestType_Handshake,
        RequestType_SetHmdTracker,
        RequestType_SetSlamSync,
        RequestType_SetOneEuro,
    };

    enum ResponseType {
        ResponseType_Invalid,
        ResponseType_Handshake,
        ResponseType_Success,
    };

    struct Protocol {
        uint32_t version = Version;
    };

    struct SetHmdTracker {
        uint32_t hmd_id;
        uint32_t tracker_id;
        bool enabled;
        bool slam_fallback;
        bool hide_tracker;
        float prediction_time;
        vr::HmdQuaternion_t offset_rotation;
        vr::HmdVector3d_t offset_translation;
    };

    struct SetSlamSync {
        uint32_t device_id;
        bool enabled;
    };

    struct OneEuroParams {
        double min_cutoff;
        double beta;
        double d_cutoff;
    };

    struct SetOneEuro {
        bool head_enabled;
        OneEuroParams head;
        OneEuroParams drift;
    };

    struct Request {
        RequestType type;

        union {
            SetHmdTracker set_hmd_tracker;
            SetSlamSync set_slam_sync;
            SetOneEuro set_one_euro;
        };

        Request() : type(RequestType_Invalid) {}
        explicit Request(RequestType type) : type(type) {}
    };

    struct Response {
        ResponseType type;

        union {
            Protocol protocol;
        };

        Response() : type(ResponseType_Invalid) {}
        explicit Response(ResponseType type) : type(type) {}
    };
}
