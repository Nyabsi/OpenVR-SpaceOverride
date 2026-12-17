// SPDX-License-Identifier: AGPL-3.0-only

#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

#include <stdio.h>
#include <stdlib.h>

#include <format>
#include <memory>
#include <string>

#include <imgui.h>
#include <backends/imgui_impl_sdl3.h>
#include <backends/imgui_impl_vulkan.h>

#include <SDL3/SDL.h>

#include <openvr.h>

#include <config.hpp>

#include <renderer/VulkanRenderer.h>
#include <helper/VulkanHelper.h>
#include <helper/ErrorHelper.h>

#include <core/crash/CrashHandler.hpp>
#include <core/Calibration.h>
#include <core/Configuration.h>

#include <overlay/DesktopWindow.h>

#include <extension/ImGui/backends/imgui_impl_openvr.h>
#include <extension/OpenVR/VrOverlay.h>
#include <extension/OpenVR/VrUtils.h>

#ifdef _WIN32
extern "C" {
    __declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
    __declspec(dllexport) unsigned long AmdPowerXpressRequestHighPerformance = 0x00000001;
}
#endif

#define WIN_WIDTH       1200
#define WIN_HEIGHT      800

#define COMMAND_FAILED  -2

#ifdef _WIN32
#define PATH_SEPARATOR  "\\"
#else
#define PATH_SEPARATOR  "/"
#endif

std::unique_ptr<CrashHandler> g_crashHandler;
std::unique_ptr<VulkanRenderer> g_vulkanRenderer;
std::unique_ptr<DesktopWindow> g_desktopWindow;
std::unique_ptr<VrOverlay> g_overlay;

static uint64_t g_last_frame_time = SDL_GetTicksNS();
static float g_hmd_refresh_rate = 90.0f;
static bool g_ticking = true;
static bool g_dashboard_was_visible = false;

static auto UpdateApplicationRefreshRate() -> void
{
    try {
        auto hmd_properties = VrTrackedDeviceProperties::FromDeviceIndex(vr::k_unTrackedDeviceIndex_Hmd);
        hmd_properties.CheckConnection();
        g_hmd_refresh_rate = hmd_properties.GetFloat(vr::Prop_DisplayFrequency_Float);
    }
    catch (const std::exception& ex) {
        printf("%s\n\n", ex.what());
    }
}

static auto InstalledFile(const std::string& name) -> std::string
{
    const char* base_path = SDL_GetBasePath();
    if (base_path == nullptr)
        throw std::runtime_error(std::format("Failed to find where the application is installed ({})", SDL_GetError()));

    return base_path + name;
}

static auto EnableSetting(const char* section, const char* key) -> void
{
    vr::EVRSettingsError result = vr::VRSettingsError_None;

    bool enabled = vr::VRSettings()->GetBool(section, key, &result);
    if (result != vr::VRSettingsError_None)
        throw std::runtime_error(std::format("Could not read \"{}\" setting: {}", key, vr::VRSettings()->GetSettingsErrorNameFromEnum(result)));

    if (enabled)
        return;

    vr::VRSettings()->SetBool(section, key, true, &result);
    if (result != vr::VRSettingsError_None)
        throw std::runtime_error(std::format("Could not set \"{}\" setting: {}", key, vr::VRSettings()->GetSettingsErrorNameFromEnum(result)));

    fprintf(stderr, "Enabled \"%s\" setting\n", key);
}

static auto ActivateMultipleDrivers() -> void
{
    EnableSetting(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool);
}

static auto EnableDriverBoundsImport() -> void
{
    EnableSetting(vr::k_pch_CollisionBounds_Section, vr::k_pch_CollisionBounds_EnableDriverImport);
}

static auto PrintRuntimePath() -> void
{
    char runtime_path[1024] = {};
    uint32_t path_len = {};

    if (!vr::VR_GetRuntimePath(runtime_path, sizeof(runtime_path), &path_len))
        throw std::runtime_error("Could not find where the OpenVR runtime is installed");

    printf("%s", runtime_path);
}

static auto InstallManifest() -> void
{
    if (OpenVRManifestInstalled(APP_KEY)) {
        char old_path[1024] = {};
        vr::EVRApplicationError result = vr::VRApplicationError_None;
        vr::VRApplications()->GetApplicationPropertyString(APP_KEY, vr::VRApplicationProperty_WorkingDirectory_String, old_path, sizeof(old_path), &result);

        if (result == vr::VRApplicationError_None) {
            std::string old_manifest = std::string(old_path) + PATH_SEPARATOR + "manifest.vrmanifest";
            vr::VRApplications()->RemoveApplicationManifest(old_manifest.c_str());
        }
    }

    OpenVRManifestInstall(InstalledFile("manifest.vrmanifest"));
    vr::VRApplications()->SetApplicationAutoLaunch(APP_KEY, true);
}

static auto RemoveManifest() -> void
{
    if (OpenVRManifestInstalled(APP_KEY))
        vr::VRApplications()->RemoveApplicationManifest(InstalledFile("manifest.vrmanifest").c_str());
}

static auto HandleCommandLine(const std::string& arg) -> int
{
    void (*command)() = nullptr;

    if (arg == "-openvrpath")
        command = []() { PrintRuntimePath(); };
    else if (arg == "-installmanifest")
        command = []() { InstallManifest(); };
    else if (arg == "-removemanifest")
        command = []() { RemoveManifest(); };
    else if (arg == "-activatemultipledrivers")
        command = []() { ActivateMultipleDrivers(); };
    else if (arg == "-enabledriverboundsimport")
        command = []() { EnableDriverBoundsImport(); };

    if (command == nullptr) {
        fprintf(stderr, "Unknown option: %s\n", arg.c_str());
        return COMMAND_FAILED;
    }

    int exit_code = EXIT_SUCCESS;

    try {
        OpenVRInit(vr::VRApplication_Utility);
        command();
    }
    catch (const std::exception& ex) {
        fprintf(stderr, "%s\n", ex.what());
        exit_code = COMMAND_FAILED;
    }

    vr::VR_Shutdown();

    return exit_code;
}

int main(
    int argc,
    char** argv
) try {
    g_crashHandler = std::make_unique<CrashHandler>();
    g_crashHandler->Initialize();

    if (argc > 1)
        return HandleCommandLine(argv[1]);

#ifdef _WIN32
    ShowWindow(GetConsoleWindow(), SW_HIDE);
#endif

    g_vulkanRenderer = std::make_unique<VulkanRenderer>();
    g_desktopWindow = std::make_unique<DesktopWindow>();
    g_overlay = std::make_unique<VrOverlay>();

    try {
        OpenVRInit(vr::VRApplication_Background);
        ActivateMultipleDrivers();

        UpdateApplicationRefreshRate();

        if (!OpenVRManifestInstalled(APP_KEY))
            OpenVRManifestInstall(InstalledFile("manifest.vrmanifest"));

        g_overlay->Create(vr::VROverlayType_Dashboard, APP_KEY, APP_NAME);
        g_overlay->SetThumbnail(InstalledFile("icon.png"));

        g_overlay->SetInputMethod(vr::VROverlayInputMethod_Mouse);
        g_overlay->SetWidth(3.0f);

        g_overlay->EnableFlag(vr::VROverlayFlags_SendVRDiscreteScrollEvents);
        g_overlay->EnableFlag(vr::VROverlayFlags_EnableClickStabilization);

        if (!SDL_Init(SDL_INIT_VIDEO))
            throw std::runtime_error(SDL_GetError());

        g_vulkanRenderer->Initialize();
        g_desktopWindow->Initialize(g_vulkanRenderer.get(), g_overlay.get(), APP_NAME, WIN_WIDTH, WIN_HEIGHT);
        g_desktopWindow->Show();

        InitCalibrator();
    }
    catch (const std::exception& ex) {
        ErrorHelper::Show(std::format("Failed to initialize.\nReason: {}", ex.what()));
        return EXIT_FAILURE;
    }

    LoadProfile(g_calibration);

    SDL_Event event = {};
    vr::VREvent_t vr_event = {};

    while (g_ticking)
    {
        while (SDL_PollEvent(&event))
        {
            ImGui_ImplSDL3_ProcessEvent(&event);

            if (event.type == SDL_EVENT_WINDOW_MINIMIZED && event.window.windowID == SDL_GetWindowID(g_desktopWindow->Window()))
                g_desktopWindow->SetMinimizedFromEvent(true);
            if (event.type == SDL_EVENT_WINDOW_RESTORED && event.window.windowID == SDL_GetWindowID(g_desktopWindow->Window()))
                g_desktopWindow->SetMinimizedFromEvent(false);
            if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED && event.window.windowID == SDL_GetWindowID(g_desktopWindow->Window()))
                g_desktopWindow->Hide();
            if (event.type == SDL_EVENT_QUIT)
                g_ticking = false;
        }

        while (vr::VROverlay()->PollNextOverlayEvent(g_overlay->Handle(), &vr_event, sizeof(vr_event)))
        {
            ImGui_ImplOpenVR_ProcessOverlayEvent(vr_event);

            switch (vr_event.eventType)
            {
                case vr::VREvent_PropertyChanged:
                {
                    // Some drivers such as lighthouse or vrlink are capable of changing
                    // vr::Prop_DisplayFrequency_Float without restarting SteamVR
                    if (vr_event.data.property.prop == vr::Prop_DisplayFrequency_Float) {
                        UpdateApplicationRefreshRate();
                    }
                    break;
                }
                case vr::VREvent_ProcessQuit:
                    [[fallthrough]];
                case vr::VREvent_QuitAcknowledged:
                    break;
                case vr::VREvent_Quit:
#ifdef _WIN32
                    if (vr_event.data.process.pid != 0 && vr_event.data.process.pid != GetCurrentProcessId())
                        break;
#else
                    if (vr_event.data.process.pid != 0 && vr_event.data.process.pid != static_cast<uint32_t>(getpid()))
                        break;
#endif
                    [[fallthrough]];
                case vr::VREvent_DriverRequestedQuit:
                    [[fallthrough]];
                case vr::VREvent_RestartRequested:
                {
                    vr::VRSystem()->AcknowledgeQuit_Exiting();
                    g_ticking = false;
                    break;
                }
            }
        }

        if (!g_ticking)
            break;

        const bool dashboard_visible = vr::VROverlay()->IsActiveDashboardOverlay(g_overlay->Handle());
        if (dashboard_visible != g_dashboard_was_visible) {
            if (dashboard_visible)
                g_desktopWindow->Hide();
            else
                g_desktopWindow->Show();
            g_dashboard_was_visible = dashboard_visible;
        }

        const double time = static_cast<double>(SDL_GetTicks()) / 1000.0;
        CalibrationTick(time);

        g_desktopWindow->Draw();
        ImDrawData* draw_data = ImGui::GetDrawData();

        g_vulkanRenderer->Render(draw_data);

        if (dashboard_visible)
            g_vulkanRenderer->SubmitOverlay(g_overlay.get());

        const bool is_minimized = g_desktopWindow->Shown() && g_desktopWindow->Minimized();
        g_desktopWindow->WindowData()->is_minimized = is_minimized;

        if (g_desktopWindow->Shown() && !is_minimized) {
            if (g_vulkanRenderer->ShouldRebuildSwapchain()) {
                ImGui_ImplVulkan_SetMinImageCount(g_vulkanRenderer->MinimumConcurrentImageCount());
                g_vulkanRenderer->SetupSwapchain(g_desktopWindow->WindowData(), WIN_WIDTH, WIN_HEIGHT);
            }
            g_vulkanRenderer->BlitToWindow(g_desktopWindow->WindowData());
            g_vulkanRenderer->Present(g_desktopWindow->WindowData());
        }

        const uint64_t now = SDL_GetTicksNS();
        const uint64_t target_time_ns = static_cast<uint64_t>(1'000'000'000.0 / g_hmd_refresh_rate);
        const uint64_t frame_duration_ns = now - g_last_frame_time;

        if (frame_duration_ns < target_time_ns)
        {
            const uint32_t timeout_ms = static_cast<uint32_t>((target_time_ns - frame_duration_ns) / 1'000'000);
            vr::VROverlay()->WaitFrameSync(timeout_ms);

            const uint64_t remaining_ns = target_time_ns - (now - g_last_frame_time);
            if (remaining_ns > 0)
                SDL_DelayPrecise(remaining_ns);
        }

        g_last_frame_time = now;
    }

    if (g_calibration.valid_profile)
        SaveProfile(g_calibration);

    VkResult vk_result = vkDeviceWaitIdle(g_vulkanRenderer->Device());
    VK_VALIDATE_RESULT(vk_result);

    g_vulkanRenderer->DestroyRenderTarget();
    g_vulkanRenderer->DestroyWindow(g_desktopWindow->WindowData());
    g_desktopWindow->Destroy();
    g_vulkanRenderer->Destroy();

    ImGui::DestroyContext();

    g_crashHandler->Destroy();

    SDL_Quit();
    vr::VR_Shutdown();

    return 0;
}
catch (const std::exception& ex) {
    ErrorHelper::Show(std::format("An unexpected error occurred.\nReason: {}", ex.what()));
    return EXIT_FAILURE;
}
catch (...) {
    ErrorHelper::Show("An unexpected error occurred.");
    return EXIT_FAILURE;
}
