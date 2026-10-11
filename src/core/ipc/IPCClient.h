// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <stdint.h>

#include <shared/Protocol.h>

class IPCClient {
public:
    explicit IPCClient();
    ~IPCClient();

    auto Connect() -> void;

    auto SendBlocking(const protocol::Request& request) -> protocol::Response;
    auto Send(const protocol::Request& request) -> void;
    auto Receive() -> protocol::Response;
private:
    auto ConnectInternal() -> void;
    auto Disconnect() -> void;

#ifndef __linux
    void* pipe_;
#else
    int socket_;
#endif
};
