// SPDX-License-Identifier: AGPL-3.0-only

#include "IPCServer.h"

#include <errno.h>
#include <poll.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <vector>

#include <shared/IpcSocket.h>

#include "Logging.h"

IPCServer::IPCServer(ServerTrackedDeviceProvider* driver)
{
    driver_ = driver;
    stop_ = false;
    wake_event_ = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
}

IPCServer::~IPCServer()
{
    Stop();
    close(wake_event_);
}

static auto CreateListener() -> int
{
    int listener = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (listener < 0) {
        LOG("IPC socket failed. Error: {}", strerror(errno));
        return -1;
    }

    auto [address, address_len] = IpcSocket::Address();
    if (bind(listener, reinterpret_cast<const sockaddr*>(&address), address_len) != 0 || listen(listener, SOMAXCONN) != 0) {
        LOG("IPC bind failed. Error: {}", strerror(errno));
        close(listener);
        return -1;
    }

    return listener;
}

static auto IsSameUser(int client) -> bool
{
    ucred credentials = {};
    socklen_t credentials_len = sizeof(credentials);

    if (getsockopt(client, SOL_SOCKET, SO_PEERCRED, &credentials, &credentials_len) != 0)
        return false;

    return credentials.uid == geteuid();
}

auto IPCServer::WakeThread() -> void
{
    uint64_t value = 1;
    [[maybe_unused]] auto written = write(wake_event_, &value, sizeof(value));
}

auto IPCServer::HandleClient(int client) -> bool
{
    protocol::Request request = {};
    protocol::Response response = {};

    ssize_t bytes_read = recv(client, &request, sizeof(request), 0);
    if (bytes_read == 0) {
        LOG("IPC client disconnecting normally");
        return false;
    }

    if (bytes_read != static_cast<ssize_t>(sizeof(request))) {
        LOG("IPC read failed, error: {}, bytes_read: {}", strerror(errno), bytes_read);
        return false;
    }

    HandleRequest(request, response);

    if (send(client, &response, sizeof(response), MSG_NOSIGNAL) < 0) {
        LOG("IPC write failed, error: {}", strerror(errno));
        return false;
    }

    return true;
}

auto IPCServer::RunThread() -> void
{
    int listener = CreateListener();
    if (listener < 0)
        return;

    uint64_t value = 0;
    [[maybe_unused]] auto drained = read(wake_event_, &value, sizeof(value));

    std::vector<int> clients = {};

    while (!stop_) {
        std::vector<pollfd> fds = { { wake_event_, POLLIN, 0 }, { listener, POLLIN, 0 } };
        for (int client : clients)
            fds.push_back({ client, POLLIN, 0 });

        if (poll(fds.data(), fds.size(), -1) < 0) {
            if (errno == EINTR)
                continue;

            LOG("IPC poll failed. Error: {}", strerror(errno));
            break;
        }

        if (stop_)
            break;

        for (size_t i = 2; i < fds.size(); ++i) {
            if (fds[i].revents != 0 && !HandleClient(fds[i].fd)) {
                close(fds[i].fd);
                std::erase(clients, fds[i].fd);
            }
        }

        if (fds[1].revents & POLLIN) {
            int client = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
            if (client < 0)
                continue;

            if (!IsSameUser(client)) {
                LOG("IPC client rejected, it's not from the same user");
                close(client);
                continue;
            }

            LOG("IPC client connected");
            clients.push_back(client);
        }
    }

    for (int client : clients)
        close(client);

    close(listener);
}
