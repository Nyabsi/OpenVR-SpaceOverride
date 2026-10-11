// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCClient.h"

#include <stdio.h>

#include <chrono>
#include <format>
#include <stdexcept>
#include <thread>

#define MAX_ATTEMPTS 3

IPCClient::~IPCClient()
{
    Disconnect();
}

auto IPCClient::Connect() -> void
{
    auto delay = std::chrono::milliseconds(2000);

    for (int attempt = 1; ; ++attempt) {
        try {
            ConnectInternal();

            auto response = SendBlocking(protocol::Request(protocol::RequestType_Handshake));
            if (response.type != protocol::ResponseType_Handshake || response.protocol.version != protocol::Version)
                throw std::runtime_error(std::format("Incorrect driver version installed, try reinstalling OpenVR-SpaceOverride. (Client: {}, Driver: {})", protocol::Version, response.protocol.version));

            return;
        }
        catch (const std::runtime_error& ex) {
            Disconnect();

            if (attempt >= MAX_ATTEMPTS)
                throw;

            fprintf(stderr, "IPC connect failed (attempt %d/%d), retrying in %dms: %s\n", attempt, MAX_ATTEMPTS, static_cast<int>(delay.count()), ex.what());
            std::this_thread::sleep_for(delay);
            delay *= 2;
        }
    }
}

auto IPCClient::SendBlocking(const protocol::Request& request) -> protocol::Response
{
    Send(request);
    return Receive();
}
