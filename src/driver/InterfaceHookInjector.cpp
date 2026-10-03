// SPDX-License-Identifier: AGPL-3.0-only

#include "InterfaceHookInjector.h"

#include <string.h>

#include <atomic>
#include <mutex>

#include "Hooking.h"
#include "Logging.h"
#include "ServerTrackedDeviceProvider.h"

// 009 appended flHmdPosePredictionTimeInSecondsFromNow to the per-eye layer, so 008's struct is
// four bytes shorter once padding is accounted for. Reading per_eye[1] with the wrong stride lands
// past the real second eye, and handing the driver back an array it parses at the other stride
// gives it garbage texture handles - which is a black screen, not a crash.
struct SubmitLayerPerEye008_t {
    vr::SharedTextureHandle_t hTexture, hDepthTexture;
    vr::VRTextureBounds_t bounds;
    vr::HmdMatrix44_t mProjection;
    vr::HmdMatrix34_t mHmdPose;
};

using SubmitLayerPerEye009_t = vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t;

static_assert(sizeof(SubmitLayerPerEye009_t) == sizeof(SubmitLayerPerEye008_t) + 8, "009's per-eye layer should be exactly one padded float larger than 008's");

using GetGenericInterfaceFunc = void* (*)(void*, const char*, vr::EVRInitError*);
using TrackedDevicePoseUpdatedFunc = void (*)(void*, uint32_t, const vr::DriverPose_t&, uint32_t);
using TrackedDeviceAddedFunc = bool (*)(void*, const char*, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver*);
using GetComponentFunc = void* (*)(void*, const char*);

static constexpr int MaxGetComponentHooks = 4;

// SubmitLayer sits at index 4 in 009. The 008 to 009 bump changed PostPresent, which is index 6 -
// everything at or before SubmitLayer is unaffected - so the index holds for both.
static constexpr int SubmitLayerSlot = 4;

static Hook<GetGenericInterfaceFunc> g_get_generic_interface_hook("IVRDriverContext::GetGenericInterface");

static Hook<TrackedDevicePoseUpdatedFunc> g_tracked_device_pose_updated_hook_005("IVRServerDriverHost005::TrackedDevicePoseUpdated");
static Hook<TrackedDevicePoseUpdatedFunc> g_tracked_device_pose_updated_hook_006("IVRServerDriverHost006::TrackedDevicePoseUpdated");

static Hook<TrackedDeviceAddedFunc> g_tracked_device_added_hook_005("IVRServerDriverHost005::TrackedDeviceAdded");
static Hook<TrackedDeviceAddedFunc> g_tracked_device_added_hook_006("IVRServerDriverHost006::TrackedDeviceAdded");

static Hook<GetComponentFunc> g_get_component_hooks[MaxGetComponentHooks] = {
    Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[0]"),
    Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[1]"),
    Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[2]"),
    Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[3]"),
};

static Hook<void (*)(void*, const SubmitLayerPerEye008_t*)> g_submit_layer_hook_008("IVRDriverDirectModeComponent008::SubmitLayer");
static Hook<void (*)(void*, const SubmitLayerPerEye009_t*)> g_submit_layer_hook_009("IVRDriverDirectModeComponent009::SubmitLayer");

static std::mutex g_install_mutex;
static std::atomic<ServerTrackedDeviceProvider*> g_provider = nullptr;
static void* g_hooked_get_component_funcs[MaxGetComponentHooks] = {};
static int g_hooked_get_component_count = 0;

template <typename FuncType>
static auto InstallHook(Hook<FuncType>& hook, void* object, int slot, FuncType detour) -> bool
{
    if (IHook::Exists(hook.Name()))
        return true;

    bool created = hook.CreateHookInObjectVTable(object, slot, reinterpret_cast<void*>(detour));

    IHook::Register(&hook);

    return created;
}

static auto HandleTrackedDevicePoseUpdated(const Hook<TrackedDevicePoseUpdatedFunc>& hook, void* _this, uint32_t device_id, const vr::DriverPose_t& new_pose, uint32_t pose_struct_size) -> void
{
    if (sizeof(vr::DriverPose_t) != pose_struct_size)
        return;

    auto pose = new_pose;
    ServerTrackedDeviceProvider* provider = g_provider;

    if (provider == nullptr || provider->HandleDevicePoseUpdated(device_id, pose))
        hook.original_func(_this, device_id, pose, pose_struct_size);
}

static auto DetourTrackedDevicePoseUpdated005(void* _this, uint32_t device_id, const vr::DriverPose_t& new_pose, uint32_t pose_struct_size) -> void
{
    HandleTrackedDevicePoseUpdated(g_tracked_device_pose_updated_hook_005, _this, device_id, new_pose, pose_struct_size);
}

static auto DetourTrackedDevicePoseUpdated006(void* _this, uint32_t device_id, const vr::DriverPose_t& new_pose, uint32_t pose_struct_size) -> void
{
    HandleTrackedDevicePoseUpdated(g_tracked_device_pose_updated_hook_006, _this, device_id, new_pose, pose_struct_size);
}

template <typename LayerType>
static auto HandleSubmitLayer(const Hook<void (*)(void*, const LayerType*)>& hook, void* _this, const LayerType* per_eye) -> void
{
    ServerTrackedDeviceProvider* provider = g_provider;

    LayerType layers[2] = { per_eye[0], per_eye[1] };
    for (auto& eye : layers) {
        if (provider == nullptr || !provider->TransformSubmitLayerPose(eye.mHmdPose, eye.mHmdPose)) {
            hook.original_func(_this, per_eye);
            return;
        }
    }

    hook.original_func(_this, layers);
}

static auto DetourSubmitLayer008(void* _this, const SubmitLayerPerEye008_t* per_eye) -> void
{
    static std::atomic<bool> logged_first_call = false;
    if (!logged_first_call.exchange(true))
        LOG("IVRDriverDirectModeComponent_008::SubmitLayer reached");

    HandleSubmitLayer(g_submit_layer_hook_008, _this, per_eye);
}

static auto DetourSubmitLayer009(void* _this, const SubmitLayerPerEye009_t* per_eye) -> void
{
    static std::atomic<bool> logged_first_call = false;
    if (!logged_first_call.exchange(true))
        LOG("IVRDriverDirectModeComponent_009::SubmitLayer reached");

    HandleSubmitLayer(g_submit_layer_hook_009, _this, per_eye);
}

template <int Slot>
static auto DetourGetComponent(void* _this, const char* component_name) -> void*
{
    void* component = g_get_component_hooks[Slot].original_func(_this, component_name);

    if (component_name == nullptr)
        return component;

    bool is_008 = strcmp(component_name, "IVRDriverDirectModeComponent_008") == 0;
    bool is_009 = strcmp(component_name, vr::IVRDriverDirectModeComponent_Version) == 0;

    if (component != nullptr || is_008 || is_009)
        LOG("GetComponent({}) on {} returned {}", component_name, _this, component);

    if (component != nullptr && is_008) {
        std::scoped_lock lock(g_install_mutex);
        InstallHook(g_submit_layer_hook_008, component, SubmitLayerSlot, &DetourSubmitLayer008);
    }

    if (component != nullptr && is_009) {
        std::scoped_lock lock(g_install_mutex);
        InstallHook(g_submit_layer_hook_009, component, SubmitLayerSlot, &DetourSubmitLayer009);
    }

    return component;
}

static constexpr GetComponentFunc GetComponentDetours[MaxGetComponentHooks] = {
    &DetourGetComponent<0>,
    &DetourGetComponent<1>,
    &DetourGetComponent<2>,
    &DetourGetComponent<3>,
};

static auto HookTrackedDevice(const char* serial_number, vr::ETrackedDeviceClass device_class, vr::ITrackedDeviceServerDriver* driver) -> void
{
    if (serial_number == nullptr)
        serial_number = "(unnamed)";

    // Every class, not just HMD - we need to know whether this fires at all on streamers where no
    // headset ever reaches us. Classes: 1 HMD, 2 Controller, 3 GenericTracker, 4 TrackingReference.
    LOG("TrackedDeviceAdded: {} (class {}, driver {})", serial_number, static_cast<int>(device_class), static_cast<const void*>(driver));

    if (device_class != vr::TrackedDeviceClass_HMD || driver == nullptr)
        return;

    std::scoped_lock lock(g_install_mutex);

    void* get_component = (*reinterpret_cast<void***>(driver))[3];

    LOG("HMD added: {} (driver {}, GetComponent {})", serial_number, static_cast<const void*>(driver), get_component);

    for (int i = 0; i < g_hooked_get_component_count; i++) {
        if (g_hooked_get_component_funcs[i] == get_component || reinterpret_cast<void*>(GetComponentDetours[i]) == get_component)
            return;
    }

    if (g_hooked_get_component_count >= MaxGetComponentHooks) {
        LOG("No GetComponent hook slots left, skipping {}", serial_number);
        return;
    }

    int slot = g_hooked_get_component_count;
    if (!InstallHook(g_get_component_hooks[slot], driver, 3, GetComponentDetours[slot]))
        return;

    g_hooked_get_component_funcs[slot] = get_component;
    g_hooked_get_component_count++;
}

static auto DetourTrackedDeviceAdded005(void* _this, const char* serial_number, vr::ETrackedDeviceClass device_class, vr::ITrackedDeviceServerDriver* driver) -> bool
{
    HookTrackedDevice(serial_number, device_class, driver);
    return g_tracked_device_added_hook_005.original_func(_this, serial_number, device_class, driver);
}

static auto DetourTrackedDeviceAdded006(void* _this, const char* serial_number, vr::ETrackedDeviceClass device_class, vr::ITrackedDeviceServerDriver* driver) -> bool
{
    HookTrackedDevice(serial_number, device_class, driver);
    return g_tracked_device_added_hook_006.original_func(_this, serial_number, device_class, driver);
}

static auto DetourGetGenericInterface(void* _this, const char* interface_version, vr::EVRInitError* error) -> void*
{
    void* original_interface = g_get_generic_interface_hook.original_func(_this, interface_version, error);

    if (interface_version == nullptr || original_interface == nullptr)
        return original_interface;

    if (strcmp(interface_version, "IVRServerDriverHost_005") == 0) {
        std::scoped_lock lock(g_install_mutex);
        InstallHook(g_tracked_device_pose_updated_hook_005, original_interface, 1, &DetourTrackedDevicePoseUpdated005);
        InstallHook(g_tracked_device_added_hook_005, original_interface, 0, &DetourTrackedDeviceAdded005);
    }
    else if (strcmp(interface_version, "IVRServerDriverHost_006") == 0) {
        std::scoped_lock lock(g_install_mutex);
        InstallHook(g_tracked_device_pose_updated_hook_006, original_interface, 1, &DetourTrackedDevicePoseUpdated006);
        InstallHook(g_tracked_device_added_hook_006, original_interface, 0, &DetourTrackedDeviceAdded006);
    }

    return original_interface;
}

auto InjectHooks(vr::IVRDriverContext* driver_context, ServerTrackedDeviceProvider* provider) -> bool
{
    if (!Hooking::Initialize())
        return false;

    g_provider = provider;

    std::scoped_lock lock(g_install_mutex);
    return InstallHook(g_get_generic_interface_hook, driver_context, 0, &DetourGetGenericInterface);
}

auto DisableHooks() -> void
{
    IHook::DestroyAll();
    Hooking::Destroy();

    std::scoped_lock lock(g_install_mutex);
    g_provider = nullptr;
    g_hooked_get_component_count = 0;
}
