// SPDX-License-Identifier: AGPL-3.0-only

#include "Hooking.h"

#include <windows.h>
#include <MinHook.h>

#include "Logging.h"

auto Hooking::Initialize() -> bool
{
    MH_STATUS result = MH_Initialize();
    if (result != MH_OK) {
        LOG("MH_Initialize error: {}", MH_StatusToString(result));
        return false;
    }

    return true;
}

auto Hooking::Destroy() -> void
{
    MH_Uninitialize();
}

auto Hooking::HookVTable(const std::string& name, void* object, int slot, void* detour, void** original) -> void*
{
    // For virtual objects, VC++ adds a pointer to the vtable as the first member.
    // To access the vtable, we simply dereference the object.
    void** vtable = *static_cast<void***>(object);

    // The vtable itself is an array of pointers to member functions,
    // in the order they were declared in.
    void* function = vtable[slot];

    MH_STATUS result = MH_CreateHook(function, detour, original);
    if (result != MH_OK) {
        LOG("Failed to create hook for {}, error: {}", name, MH_StatusToString(result));
        return nullptr;
    }

    result = MH_EnableHook(function);
    if (result != MH_OK) {
        LOG("Failed to enable hook for {}, error: {}", name, MH_StatusToString(result));
        MH_RemoveHook(function);
        return nullptr;
    }

    LOG("Enabled hook for {}", name);
    return function;
}

auto Hooking::Remove(void* target, [[maybe_unused]] void* original) -> void
{
    MH_RemoveHook(target);
}
