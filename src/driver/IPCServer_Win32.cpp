// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCServer.h"

#include "Logging.h"

IPCServer::IPCServer(ServerTrackedDeviceProvider* driver)
{
    driver_ = driver;
    stop_ = false;
    connect_event_ = CreateEventA(nullptr, TRUE, TRUE, nullptr);
}

IPCServer::~IPCServer()
{
    Stop();

    if (connect_event_ != nullptr)
        CloseHandle(connect_event_);
}

auto IPCServer::WakeThread() -> void
{
    SetEvent(connect_event_);
}

auto IPCServer::CreatePipeInstance(HANDLE pipe) -> PipeInstance*
{
    // The parentheses matter: without them the OVERLAPPED is left as heap garbage, and ReadFileEx
    // refuses it. The MSDN sample this came from allocated with GlobalAlloc(GPTR), which zeroes.
    auto pipe_inst = new PipeInstance();
    pipe_inst->pipe = pipe;
    pipe_inst->server = this;
    pipes_.insert(pipe_inst);
    return pipe_inst;
}

auto IPCServer::ClosePipeInstance(PipeInstance* pipe_inst) -> void
{
    DisconnectNamedPipe(pipe_inst->pipe);
    CloseHandle(pipe_inst->pipe);
    pipes_.erase(pipe_inst);
    delete pipe_inst;
}

auto IPCServer::RunThread() -> void
{
    if (connect_event_ == nullptr) {
        LOG("CreateEvent failed in RunThread.");
        return;
    }

    OVERLAPPED connect_overlap = {};
    connect_overlap.hEvent = connect_event_;

    HANDLE next_pipe = INVALID_HANDLE_VALUE;
    bool connect_pending = CreateAndConnectInstance(&connect_overlap, next_pipe);

    while (!stop_) {
        DWORD wait = WaitForSingleObjectEx(connect_event_, INFINITE, TRUE);

        if (stop_)
            break;

        if (wait == WAIT_OBJECT_0) {
            // When connect_pending is false, the last call to CreateAndConnectInstance
            // picked up a connected client and triggered this event, so we can simply
            // create a new pipe instance for it. If true, the client was still pending
            // connection when CreateAndConnectInstance returned, so this event was triggered
            // internally and we need to flush out the result, or something like that.
            if (connect_pending) {
                DWORD bytes_connect = {};
                if (!GetOverlappedResult(next_pipe, &connect_overlap, &bytes_connect, FALSE)) {
                    LOG("GetOverlappedResult failed in RunThread. Error: {}", GetLastError());
                    break;
                }
            }

            LOG("IPC client connected");

            auto pipe_inst = CreatePipeInstance(next_pipe);
            CompletedWriteCallback(0, sizeof(protocol::Response), reinterpret_cast<LPOVERLAPPED>(pipe_inst));

            connect_pending = CreateAndConnectInstance(&connect_overlap, next_pipe);
        }
        else if (wait != WAIT_IO_COMPLETION) {
            LOG("WaitForSingleObjectEx failed in RunThread. Error: {}", GetLastError());
            break;
        }
    }

    while (!pipes_.empty())
        ClosePipeInstance(*pipes_.begin());

    if (next_pipe != INVALID_HANDLE_VALUE)
        CloseHandle(next_pipe);
}

auto IPCServer::CreateAndConnectInstance(LPOVERLAPPED overlap, HANDLE& pipe) -> bool
{
    pipe = CreateNamedPipeA(
        protocol::PipeName,
        PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED,
        PIPE_TYPE_MESSAGE | PIPE_READMODE_MESSAGE | PIPE_WAIT,
        PIPE_UNLIMITED_INSTANCES,
        sizeof(protocol::Request),
        sizeof(protocol::Response),
        1000,
        nullptr
    );

    if (pipe == INVALID_HANDLE_VALUE) {
        LOG("CreateNamedPipe failed. Error: {}", GetLastError());
        return false;
    }

    ConnectNamedPipe(pipe, overlap);

    switch (GetLastError())
    {
    case ERROR_IO_PENDING:
        // Mark a pending connection by returning true, and when the connection
        // completes an event will trigger automatically.
        return true;

    case ERROR_PIPE_CONNECTED:
        // Signal the event loop that a client is connected.
        if (SetEvent(overlap->hEvent))
            return false;
        break;
    }

    LOG("ConnectNamedPipe failed. Error: {}", GetLastError());
    return false;
}

auto WINAPI IPCServer::CompletedReadCallback(DWORD err, DWORD bytes_read, LPOVERLAPPED overlap) -> void
{
    auto pipe_inst = reinterpret_cast<PipeInstance*>(overlap);
    BOOL success = FALSE;

    if (err == 0 && bytes_read > 0) {
        pipe_inst->server->HandleRequest(pipe_inst->request, pipe_inst->response);
        success = WriteFileEx(pipe_inst->pipe, &pipe_inst->response, sizeof(protocol::Response), overlap, CompletedWriteCallback);
    }

    if (!success) {
        if (err == ERROR_BROKEN_PIPE)
            LOG("IPC client disconnecting normally");
        else if (err != 0)
            LOG("IPC read failed, error: {}, bytes_read: {}", err, bytes_read);
        else
            // err is the status of the read that just completed, not of the write we tried to
            // start - reporting it here is how this stayed unexplained.
            LOG("IPC WriteFileEx failed, error: {}", GetLastError());

        pipe_inst->server->ClosePipeInstance(pipe_inst);
    }
}

auto WINAPI IPCServer::CompletedWriteCallback(DWORD err, DWORD bytes_written, LPOVERLAPPED overlap) -> void
{
    auto pipe_inst = reinterpret_cast<PipeInstance*>(overlap);
    BOOL success = FALSE;

    if (err == 0 && bytes_written == sizeof(protocol::Response))
        success = ReadFileEx(pipe_inst->pipe, &pipe_inst->request, sizeof(protocol::Request), overlap, CompletedReadCallback);

    if (!success) {
        if (err == ERROR_BROKEN_PIPE)
            LOG("IPC client disconnecting normally");
        else if (err != 0)
            LOG("IPC write failed, error: {}, bytes_written: {}", err, bytes_written);
        else if (bytes_written != sizeof(protocol::Response))
            LOG("IPC short write: {} of {} bytes", bytes_written, sizeof(protocol::Response));
        else
            LOG("IPC ReadFileEx failed, error: {}", GetLastError());

        pipe_inst->server->ClosePipeInstance(pipe_inst);
    }
}
