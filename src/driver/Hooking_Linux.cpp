// SPDX-License-Identifier: AGPL-3.0-only

#include "Hooking.h"

#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include <fstream>
#include <sstream>

#include "Logging.h"

static auto GetProtection(const void* address) -> int
{
    uintptr_t target = reinterpret_cast<uintptr_t>(address);

    std::ifstream file("/proc/self/maps");
    std::string line = {};

    while (std::getline(file, line)) {
        std::istringstream stream(line);
        uintptr_t begin = 0, end = 0;
        char separator = 0;
        std::string permissions = {};

        if (!(stream >> std::hex >> begin >> separator >> end >> permissions) || permissions.size() < 3)
            continue;

        if (target >= begin && target < end) {
            int protection = PROT_NONE;
            if (permissions[0] == 'r')
                protection |= PROT_READ;
            if (permissions[1] == 'w')
                protection |= PROT_WRITE;
            if (permissions[2] == 'x')
                protection |= PROT_EXEC;
            return protection;
        }
    }

    return -1;
}

static auto WriteSlot(void** slot, void* value) -> bool
{
    int protection = GetProtection(slot);
    if (protection < 0) {
        errno = EFAULT;
        return false;
    }

    uintptr_t page_size = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE));
    void* page = reinterpret_cast<void*>(reinterpret_cast<uintptr_t>(slot) & ~(page_size - 1));

    if (mprotect(page, page_size, protection | PROT_WRITE) != 0)
        return false;

    __atomic_store_n(slot, value, __ATOMIC_SEQ_CST);

    mprotect(page, page_size, protection);
    return true;
}

auto Hooking::Initialize() -> bool
{
    return true;
}

auto Hooking::Destroy() -> void
{
}

auto Hooking::HookVTable(const std::string& name, void* object, int slot, void* detour, void** original) -> void*
{
    void** vtable = *static_cast<void***>(object);
    void** target = &vtable[slot];

    *original = *target;

    if (!WriteSlot(target, detour)) {
        LOG("Failed to enable hook for {}, error: {}", name, strerror(errno));
        *original = nullptr;
        return nullptr;
    }

    LOG("Enabled hook for {}", name);
    return target;
}

auto Hooking::Remove(void* target, void* original) -> void
{
    WriteSlot(static_cast<void**>(target), original);
}
