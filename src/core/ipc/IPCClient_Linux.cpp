// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCClient.h"

#include <errno.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <format>
#include <stdexcept>

#include <shared/IpcSocket.h>

IPCClient::IPCClient()
{
    socket_ = -1;
}

auto IPCClient::ConnectInternal() -> void
{
    socket_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (socket_ < 0)
        throw std::runtime_error(std::format("Couldn't create the IPC socket. Error: {}", strerror(errno)));

    auto [address, address_len] = IpcSocket::Address();
    if (connect(socket_, reinterpret_cast<const sockaddr*>(&address), address_len) != 0)
        throw std::runtime_error("Space Override driver unavailable. Make sure SteamVR is running, and the Space Override addon is enabled in SteamVR settings.");
}

auto IPCClient::Disconnect() -> void
{
    if (socket_ >= 0) {
        close(socket_);
        socket_ = -1;
    }
}

auto IPCClient::Send(const protocol::Request& request) -> void
{
    ssize_t bytes_written = send(socket_, &request, sizeof(request), MSG_NOSIGNAL);
    if (bytes_written < 0)
        throw std::runtime_error(std::format("The connection to the Space Override driver was lost. Error: {}", strerror(errno)));
}

auto IPCClient::Receive() -> protocol::Response
{
    protocol::Response response(protocol::ResponseType_Invalid);

    ssize_t bytes_read = recv(socket_, &response, sizeof(response), 0);
    if (bytes_read < 0)
        throw std::runtime_error(std::format("The connection to the Space Override driver was lost. Error: {}", strerror(errno)));

    if (bytes_read == 0)
        throw std::runtime_error("The connection to the Space Override driver was lost.");

    if (bytes_read != static_cast<ssize_t>(sizeof(response)))
        throw std::runtime_error(std::format("Invalid IPC response with size {}", bytes_read));

    return response;
}
