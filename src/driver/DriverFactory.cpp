// SPDX-License-Identifier: AGPL-3.0-only

#include <string.h>

#include <openvr_driver.h>

#include "ServerTrackedDeviceProvider.h"

#ifdef _WIN32
#define EXPORT_FUNC extern "C" __declspec(dllexport)
#else
#define EXPORT_FUNC extern "C" __attribute__((visibility("default")))
#endif

static ServerTrackedDeviceProvider g_server;

EXPORT_FUNC void* HmdDriverFactory(const char* interface_name, int* return_code)
{
    if (strcmp(vr::IServerTrackedDeviceProvider_Version, interface_name) == 0)
        return &g_server;

    if (return_code)
        *return_code = vr::VRInitError_Init_InterfaceNotFound;

    return nullptr;
}
