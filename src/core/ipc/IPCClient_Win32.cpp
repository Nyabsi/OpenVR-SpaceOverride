// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCClient.h"

#include <windows.h>

#include <format>
#include <stdexcept>
#include <string>
#include <system_error>

static auto LastErrorString() -> std::string
{
    return std::system_category().message(static_cast<int>(GetLastError()));
}

IPCClient::IPCClient()
{
    pipe_ = INVALID_HANDLE_VALUE;
}

auto IPCClient::ConnectInternal() -> void
{
    WaitNamedPipeA(protocol::PipeName, 1000);

    pipe_ = CreateFileA(protocol::PipeName, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (pipe_ == INVALID_HANDLE_VALUE)
        throw std::runtime_error("Space Override driver unavailable. Make sure SteamVR is running, and the Space Override addon is enabled in SteamVR settings.");

    DWORD mode = PIPE_READMODE_MESSAGE;
    if (!SetNamedPipeHandleState(pipe_, &mode, nullptr, nullptr))
        throw std::runtime_error(std::format("Couldn't set pipe mode. Error: {}", LastErrorString()));
}

auto IPCClient::Disconnect() -> void
{
    if (pipe_ != INVALID_HANDLE_VALUE) {
        CloseHandle(pipe_);
        pipe_ = INVALID_HANDLE_VALUE;
    }
}

auto IPCClient::Send(const protocol::Request& request) -> void
{
    DWORD bytes_written = {};
    if (!WriteFile(pipe_, &request, sizeof(request), &bytes_written, nullptr))
        throw std::runtime_error(std::format("The connection to the Space Override driver was lost. Error: {}", LastErrorString()));
}

auto IPCClient::Receive() -> protocol::Response
{
    protocol::Response response(protocol::ResponseType_Invalid);

    DWORD bytes_read = {};
    if (!ReadFile(pipe_, &response, sizeof(response), &bytes_read, nullptr) && GetLastError() != ERROR_MORE_DATA)
        throw std::runtime_error(std::format("The connection to the Space Override driver was lost. Error: {}", LastErrorString()));

    if (bytes_read != sizeof(response))
        throw std::runtime_error(std::format("Invalid IPC response with size {}", bytes_read));

    return response;
}
