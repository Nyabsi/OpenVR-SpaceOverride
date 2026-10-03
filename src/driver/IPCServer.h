// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#ifndef __linux
#include <windows.h>

#include <set>
#endif

#include <atomic>
#include <thread>

#include <shared/Protocol.h>

class ServerTrackedDeviceProvider;

class IPCServer {
public:
    explicit IPCServer(ServerTrackedDeviceProvider* driver);
    ~IPCServer();

    auto Run() -> void;
    auto Stop() -> void;
private:
    auto HandleRequest(const protocol::Request& request, protocol::Response& response) -> void;
    auto RunThread() -> void;
    auto WakeThread() -> void;

    ServerTrackedDeviceProvider* driver_;
    std::thread main_thread_;
    std::atomic<bool> stop_;

#ifndef __linux
    struct PipeInstance {
        OVERLAPPED overlap; // Used by the API
        HANDLE pipe;
        IPCServer* server;

        protocol::Request request;
        protocol::Response response;
    };

    auto CreatePipeInstance(HANDLE pipe) -> PipeInstance*;
    auto ClosePipeInstance(PipeInstance* pipe_inst) -> void;

    static auto CreateAndConnectInstance(LPOVERLAPPED overlap, HANDLE& pipe) -> bool;
    static auto WINAPI CompletedReadCallback(DWORD err, DWORD bytes_read, LPOVERLAPPED overlap) -> void;
    static auto WINAPI CompletedWriteCallback(DWORD err, DWORD bytes_written, LPOVERLAPPED overlap) -> void;

    std::set<PipeInstance*> pipes_;
    HANDLE connect_event_;
#else
    auto HandleClient(int client) -> bool;

    int wake_event_;
#endif
};
