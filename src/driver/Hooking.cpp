// SPDX-License-Identifier: AGPL-3.0-only

#include "Hooking.h"

std::mutex IHook::hooks_mutex_;
std::map<std::string, IHook*> IHook::hooks_;

auto IHook::Exists(const std::string& name) -> bool
{
    std::scoped_lock lock(hooks_mutex_);
    return hooks_.contains(name);
}

auto IHook::Register(IHook* hook) -> void
{
    std::scoped_lock lock(hooks_mutex_);
    hooks_[hook->Name()] = hook;
}

auto IHook::DestroyAll() -> void
{
    std::scoped_lock lock(hooks_mutex_);

    for (auto& [name, hook] : hooks_)
        hook->Destroy();

    hooks_.clear();
}
