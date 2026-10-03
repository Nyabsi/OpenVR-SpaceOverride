// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <map>
#include <mutex>
#include <string>

namespace Hooking {
    auto Initialize() -> bool;
    auto Destroy() -> void;

    auto HookVTable(const std::string& name, void* object, int slot, void* detour, void** original) -> void*;
    auto Remove(void* target, void* original) -> void;
}

class IHook {
public:
    explicit IHook(const std::string& name) : name_(name) {}
    virtual ~IHook() = default;

    IHook(const IHook&) = delete;
    IHook& operator=(const IHook&) = delete;

    [[nodiscard]] auto Name() const -> const std::string& { return name_; }

    virtual auto Destroy() -> void = 0;

    static auto Exists(const std::string& name) -> bool;
    static auto Register(IHook* hook) -> void;
    static auto DestroyAll() -> void;
private:
    std::string name_;

    static std::mutex hooks_mutex_;
    static std::map<std::string, IHook*> hooks_;
};

template <typename FuncType>
class Hook : public IHook {
public:
    FuncType original_func = nullptr;

    explicit Hook(const std::string& name) : IHook(name) {}

    auto CreateHookInObjectVTable(void* object, int slot, void* detour) -> bool {
        target_ = Hooking::HookVTable(Name(), object, slot, detour, reinterpret_cast<void**>(&original_func));
        return target_ != nullptr;
    }

    auto Destroy() -> void override {
        if (target_ != nullptr) {
            Hooking::Remove(target_, reinterpret_cast<void*>(original_func));
            target_ = nullptr;
        }
    }
private:
    void* target_ = nullptr;
};
