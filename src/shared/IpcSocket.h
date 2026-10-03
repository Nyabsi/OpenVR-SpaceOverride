// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <stddef.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <string>
#include <utility>

#include <shared/Protocol.h>

namespace IpcSocket {
    inline auto Address() -> std::pair<sockaddr_un, socklen_t>
    {
        std::string name = std::string(protocol::SocketName) + "-" + std::to_string(geteuid());

        sockaddr_un address = {};
        address.sun_family = AF_UNIX;

        size_t name_len = std::min(name.size(), sizeof(address.sun_path) - 1);
        memcpy(address.sun_path + 1, name.data(), name_len);

        return { address, static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name_len) };
    }
}
