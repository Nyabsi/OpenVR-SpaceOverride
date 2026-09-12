// SPDX-License-Identifier: AGPL-3.0-only

#include "Logging.h"
#include "Hooking.h"
#include "InterfaceHookInjector.h"
#include "ServerTrackedDeviceProvider.h"
#include "Main.h"

#include <cstring>

static Hook<void*(*)(void*, const char *, vr::EVRInitError *)>
	GetGenericInterfaceHook("IVRDriverContext::GetGenericInterface");

static Hook<void(*)(void*, uint32_t, const vr::DriverPose_t &, uint32_t)>
	TrackedDevicePoseUpdatedHook005("IVRServerDriverHost005::TrackedDevicePoseUpdated");

static Hook<void(*)(void*, uint32_t, const vr::DriverPose_t &, uint32_t)>
	TrackedDevicePoseUpdatedHook006("IVRServerDriverHost006::TrackedDevicePoseUpdated");

static Hook<bool(*)(void*, const char *, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver *)>
	TrackedDeviceAddedHook005("IVRServerDriverHost005::TrackedDeviceAdded");

static Hook<bool(*)(void*, const char *, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver *)>
	TrackedDeviceAddedHook006("IVRServerDriverHost006::TrackedDeviceAdded");
using GetComponentFunc = void *(*)(void*, const char *);

static const int kMaxGetComponentHooks = 4;

static Hook<GetComponentFunc> GetComponentHooks[kMaxGetComponentHooks] = {
	Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[0]"),
	Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[1]"),
	Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[2]"),
	Hook<GetComponentFunc>("ITrackedDeviceServerDriver::GetComponent[3]"),
};

static void *hookedGetComponentFuncs[kMaxGetComponentHooks] = {};
static int hookedGetComponentCount = 0;


struct SubmitLayerPerEye008_t;

static Hook<void(*)(void*, const vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t*)>
	SubmitLayerHook009("IVRDriverDirectModeComponent009::SubmitLayer");

static Hook<void(*)(void*, const SubmitLayerPerEye008_t*)>
	SubmitLayerHook008("IVRDriverDirectModeComponent008::SubmitLayer");

static void DetourTrackedDevicePoseUpdated005(void* _this, uint32_t unWhichDevice, const vr::DriverPose_t &newPose, uint32_t unPoseStructSize)
{
	if (sizeof(vr::DriverPose_t) != unPoseStructSize)
		return;
	//TRACE("ServerTrackedDeviceProvider::DetourTrackedDevicePoseUpdated(%d)", unWhichDevice);
	auto pose = newPose;
	if (g_server.HandleDevicePoseUpdated(unWhichDevice, pose))
	{
		TrackedDevicePoseUpdatedHook005.originalFunc(_this, unWhichDevice, pose, unPoseStructSize);
	}
}

static void DetourTrackedDevicePoseUpdated006(void* _this, uint32_t unWhichDevice, const vr::DriverPose_t &newPose, uint32_t unPoseStructSize)
{
	if (sizeof(vr::DriverPose_t) != unPoseStructSize)
		return;
	//TRACE("ServerTrackedDeviceProvider::DetourTrackedDevicePoseUpdated(%d)", unWhichDevice);
	auto pose = newPose;
	if (g_server.HandleDevicePoseUpdated(unWhichDevice, pose))
	{
		TrackedDevicePoseUpdatedHook006.originalFunc(_this, unWhichDevice, pose, unPoseStructSize);
	}
}

// 009 appended flHmdPosePredictionTimeInSecondsFromNow to the per-eye layer, so 008's struct is
// four bytes shorter once padding is accounted for. Reading perEye[1] with the wrong stride lands
// past the real second eye, and handing the driver back an array it parses at the other stride
// gives it garbage texture handles - which is a black screen, not a crash.
struct SubmitLayerPerEye008_t
{
	vr::SharedTextureHandle_t hTexture, hDepthTexture;
	vr::VRTextureBounds_t bounds;
	vr::HmdMatrix44_t mProjection;
	vr::HmdMatrix34_t mHmdPose;
};

static_assert(sizeof(vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t) == sizeof(SubmitLayerPerEye008_t) + 8,
	"009's per-eye layer should be exactly one padded float larger than 008's");

static void DetourSubmitLayer009(void* _this, const vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t* perEye)
{
	static bool loggedFirstCall = false;
	if (!loggedFirstCall)
	{
		loggedFirstCall = true;
		LOG("IVRDriverDirectModeComponent_009::SubmitLayer reached");
	}


	vr::IVRDriverDirectModeComponent::SubmitLayerPerEye_t layers[2] = { perEye[0], perEye[1] };
	for (auto &eye : layers)
	{
		if (!g_server.TransformSubmitLayerPose(eye.mHmdPose, eye.mHmdPose))
		{
			SubmitLayerHook009.originalFunc(_this, perEye);
			return;
		}
	}

	SubmitLayerHook009.originalFunc(_this, layers);
}

static void DetourSubmitLayer008(void* _this, const SubmitLayerPerEye008_t* perEye)
{
	static bool loggedFirstCall = false;
	if (!loggedFirstCall)
	{
		loggedFirstCall = true;
		LOG("IVRDriverDirectModeComponent_008::SubmitLayer reached");
	}


	SubmitLayerPerEye008_t layers[2] = { perEye[0], perEye[1] };
	for (auto &eye : layers)
	{
		if (!g_server.TransformSubmitLayerPose(eye.mHmdPose, eye.mHmdPose))
		{
			SubmitLayerHook008.originalFunc(_this, perEye);
			return;
		}
	}

	SubmitLayerHook008.originalFunc(_this, layers);
}

// SubmitLayer sits at index 4 in 009. The 008 to 009 bump changed PostPresent, which is index 6 -
// everything at or before SubmitLayer is unaffected - so the index should hold for both. That is
// an inference, not something read out of a header, so the component's vtable gets dumped before
// anything is patched: if this is wrong, the log says which slot it should have been.
static const int kSubmitLayerSlot = 4;

static void *HandleGetComponent(Hook<GetComponentFunc> &hook, void* _this, const char *pchComponentNameAndVersion)
{
	auto component = hook.originalFunc(_this, pchComponentNameAndVersion);

	if (!pchComponentNameAndVersion)
		return component;

	bool is009 = !strcmp(pchComponentNameAndVersion, vr::IVRDriverDirectModeComponent_Version);
	bool is008 = !strcmp(pchComponentNameAndVersion, "IVRDriverDirectModeComponent_008");

	if (component || is008 || is009)
		LOG("GetComponent(%s) on %p returned %p", pchComponentNameAndVersion, _this, component);

	if (is009 && component && !IHook::Exists(SubmitLayerHook009.name))
	{
		SubmitLayerHook009.CreateHookInObjectVTable(component, kSubmitLayerSlot, &DetourSubmitLayer009);
		IHook::Register(&SubmitLayerHook009);
	}

	if (is008 && component && !IHook::Exists(SubmitLayerHook008.name))
	{
		SubmitLayerHook008.CreateHookInObjectVTable(component, kSubmitLayerSlot, &DetourSubmitLayer008);
		IHook::Register(&SubmitLayerHook008);
	}

	return component;
}

template <int Slot>
static void *DetourGetComponent(void* _this, const char *pchComponentNameAndVersion)
{
	return HandleGetComponent(GetComponentHooks[Slot], _this, pchComponentNameAndVersion);
}

static void *const GetComponentDetours[kMaxGetComponentHooks] = {
	&DetourGetComponent<0>,
	&DetourGetComponent<1>,
	&DetourGetComponent<2>,
	&DetourGetComponent<3>,
};

static void HookTrackedDevice(const char *pchDeviceSerialNumber, vr::ETrackedDeviceClass eDeviceClass, vr::ITrackedDeviceServerDriver *pDriver)
{
	// Every class, not just HMD - we need to know whether this fires at all on streamers where no
	// headset ever reaches us. Classes: 1 HMD, 2 Controller, 3 GenericTracker, 4 TrackingReference.
	LOG("TrackedDeviceAdded: %s (class %d, driver %p)",
		pchDeviceSerialNumber ? pchDeviceSerialNumber : "(unnamed)", (int)eDeviceClass, pDriver);

	if (eDeviceClass != vr::TrackedDeviceClass_HMD || !pDriver)
		return;

	void *getComponent = (*(void ***)pDriver)[3];

	LOG("HMD added: %s (driver %p, GetComponent %p)",
		pchDeviceSerialNumber ? pchDeviceSerialNumber : "(unnamed)", pDriver, getComponent);

	for (int i = 0; i < hookedGetComponentCount; i++)
	{
		if (hookedGetComponentFuncs[i] == getComponent)
			return;
	}

	if (hookedGetComponentCount >= kMaxGetComponentHooks)
	{
		LOG("No GetComponent hook slots left, skipping %s", pchDeviceSerialNumber ? pchDeviceSerialNumber : "(unnamed)");
		return;
	}

	int slot = hookedGetComponentCount;
	if (!GetComponentHooks[slot].CreateHookInObjectVTable(pDriver, 3, GetComponentDetours[slot]))
		return;

	IHook::Register(&GetComponentHooks[slot]);
	hookedGetComponentFuncs[slot] = getComponent;
	hookedGetComponentCount++;
}

static bool DetourTrackedDeviceAdded005(void* _this, const char *pchDeviceSerialNumber, vr::ETrackedDeviceClass eDeviceClass, vr::ITrackedDeviceServerDriver *pDriver)
{
	HookTrackedDevice(pchDeviceSerialNumber, eDeviceClass, pDriver);
	return TrackedDeviceAddedHook005.originalFunc(_this, pchDeviceSerialNumber, eDeviceClass, pDriver);
}

static bool DetourTrackedDeviceAdded006(void* _this, const char *pchDeviceSerialNumber, vr::ETrackedDeviceClass eDeviceClass, vr::ITrackedDeviceServerDriver *pDriver)
{
	HookTrackedDevice(pchDeviceSerialNumber, eDeviceClass, pDriver);
	return TrackedDeviceAddedHook006.originalFunc(_this, pchDeviceSerialNumber, eDeviceClass, pDriver);
}

static void *DetourGetGenericInterface(void* _this, const char *pchInterfaceVersion, vr::EVRInitError *peError)
{
	auto originalInterface = GetGenericInterfaceHook.originalFunc(_this, pchInterfaceVersion, peError);

	// Shows which interfaces get asked for and in what order, so we can tell whether a streamer
	// resolves the driver host before we are loaded. Null-guarded: constructing the string below
	// from a null pointer would take vrserver down with us.
	//LOG("GetGenericInterface(%s) returned %p",
	//	pchInterfaceVersion ? pchInterfaceVersion : "(null)", originalInterface);

	if (!pchInterfaceVersion)
		return originalInterface;

	std::string iface(pchInterfaceVersion);
	if (iface == "IVRServerDriverHost_005")
	{
		if (!IHook::Exists(TrackedDevicePoseUpdatedHook005.name))
		{
			TrackedDevicePoseUpdatedHook005.CreateHookInObjectVTable(originalInterface, 1, &DetourTrackedDevicePoseUpdated005);
			IHook::Register(&TrackedDevicePoseUpdatedHook005);
		}

		if (!IHook::Exists(TrackedDeviceAddedHook005.name))
		{
			TrackedDeviceAddedHook005.CreateHookInObjectVTable(originalInterface, 0, &DetourTrackedDeviceAdded005);
			IHook::Register(&TrackedDeviceAddedHook005);
		}
	}
	else if (iface == "IVRServerDriverHost_006")
	{
		if (!IHook::Exists(TrackedDevicePoseUpdatedHook006.name))
		{
			TrackedDevicePoseUpdatedHook006.CreateHookInObjectVTable(originalInterface, 1, &DetourTrackedDevicePoseUpdated006);
			IHook::Register(&TrackedDevicePoseUpdatedHook006);
		}

		if (!IHook::Exists(TrackedDeviceAddedHook006.name))
		{
			TrackedDeviceAddedHook006.CreateHookInObjectVTable(originalInterface, 0, &DetourTrackedDeviceAdded006);
			IHook::Register(&TrackedDeviceAddedHook006);
		}
	}

	return originalInterface;
}

void InjectHooks(vr::IVRDriverContext *pDriverContext)
{
	auto err = MH_Initialize();
	if (err == MH_OK)
	{
		GetGenericInterfaceHook.CreateHookInObjectVTable(pDriverContext, 0, &DetourGetGenericInterface);
		IHook::Register(&GetGenericInterfaceHook);
	}
	else
	{
		LOG("MH_Initialize error: %s", MH_StatusToString(err));
	}
}

void DisableHooks()
{
	IHook::DestroyAll();
	MH_Uninitialize();
}
