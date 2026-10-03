// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCServer.h"

#include "Logging.h"
#include "ServerTrackedDeviceProvider.h"

auto IPCServer::HandleRequest(const protocol::Request& request, protocol::Response& response) -> void
{
    switch (request.type)
    {
    case protocol::RequestType_Handshake:
        response.type = protocol::ResponseType_Handshake;
        response.protocol.version = protocol::Version;
        break;

    case protocol::RequestType_SetHmdTracker:
        driver_->SetHmdTracker(request.set_hmd_tracker);
        response.type = protocol::ResponseType_Success;
        break;

    case protocol::RequestType_SetSlamSync:
        driver_->SetSlamSync(request.set_slam_sync);
        response.type = protocol::ResponseType_Success;
        break;

    case protocol::RequestType_SetOneEuro:
        driver_->SetOneEuro(request.set_one_euro);
        response.type = protocol::ResponseType_Success;
        break;

    default:
        LOG("Invalid IPC request: {}", static_cast<int>(request.type));
        response.type = protocol::ResponseType_Invalid;
        break;
    }
}

auto IPCServer::Run() -> void
{
    stop_ = false;
    main_thread_ = std::thread(&IPCServer::RunThread, this);
}

auto IPCServer::Stop() -> void
{
    if (!main_thread_.joinable())
        return;

    stop_ = true;
    WakeThread();
    main_thread_.join();
}
