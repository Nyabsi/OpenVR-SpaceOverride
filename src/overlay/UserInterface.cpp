// SPDX-License-Identifier: AGPL-3.0-only

#include "UserInterface.h"

#include <float.h>
#include <stdio.h>

#include <algorithm>
#include <format>
#include <string>
#include <vector>

#include <imgui.h>

#include <core/Calibration.h>
#include <core/Configuration.h>
#include <shared/Version.h>

static constexpr ImGuiWindowFlags BareWindowFlags =
    ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;

static auto BlankLine() -> void
{
    ImGui::TextUnformatted("");
}

static auto TextWithWidth(const char* label, const char* text, float width) -> void
{
    ImGui::BeginChild(label, ImVec2(width, ImGui::GetTextLineHeightWithSpacing()));
    ImGui::TextUnformatted(text);
    ImGui::EndChild();
}

static auto ScanDevices() -> VRState
{
    VRState state = {};
    {
        auto& tracking_systems = state.tracking_systems;
        char buffer[vr::k_unMaxPropertyStringSize];

        for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
            vr::ETrackedPropertyError err = vr::TrackedProp_Success;
            auto device_class = vr::VRSystem()->GetTrackedDeviceClass(id);
            if (device_class == vr::TrackedDeviceClass_Invalid)
                continue;

            if (device_class != vr::TrackedDeviceClass_TrackingReference) {
                vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize, &err);

                if (err == vr::TrackedProp_Success) {
                    std::string system(buffer);
                    auto existing = std::find(tracking_systems.begin(), tracking_systems.end(), system);
                    if (existing != tracking_systems.end()) {
                        if (device_class == vr::TrackedDeviceClass_HMD) {
                            tracking_systems.erase(existing);
                            tracking_systems.insert(tracking_systems.begin(), system);
                        }
                    }
                    else {
                        tracking_systems.push_back(system);
                    }

                    VRDevice device;
                    device.id = id;
                    device.device_class = device_class;
                    device.tracking_system = system;

                    vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, buffer, vr::k_unMaxPropertyStringSize, &err);
                    device.model = std::string(buffer);

                    vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, buffer, vr::k_unMaxPropertyStringSize, &err);
                    device.serial = std::string(buffer);

                    device.controller_role = static_cast<vr::ETrackedControllerRole>(vr::VRSystem()->GetInt32TrackedDeviceProperty(id, vr::Prop_ControllerRoleHint_Int32, &err));
                    state.devices.push_back(device);
                }
                else {
                    printf("failed to get tracking system name for id %d\n", id);
                }
            }
        }
    }

    return state;
}

static auto RenderStatus(const VRState& state) -> void
{
    const VRDevice* hmd = nullptr;
    const VRDevice* tracker = nullptr;
    for (auto& device : state.devices) {
        if (device.id == vr::k_unTrackedDeviceIndex_Hmd)
            hmd = &device;
        if (!g_calibration.tracker_serial.empty() && device.serial == g_calibration.tracker_serial)
            tracker = &device;
    }

    if (hmd)
        ImGui::Text("HMD: %s (%s)", hmd->serial.c_str(), hmd->tracking_system.c_str());
    else
        ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "No HMD detected");

    if (g_calibration.state == CalibrationState_Sampling)
        ImGui::TextColored(ImColor(0.8f, 0.6f, 0.2f), "Calibrating, override disabled");
    else if (!g_calibration.valid_profile)
        ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "No calibration");
    else if (!tracker)
        ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Headset tracker (%s) not connected, override disabled", g_calibration.tracker_serial.c_str());
    else if (!g_calibration.enabled)
        ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Override disabled (HMD tracking system changed?)");
    else
        ImGui::TextColored(ImColor(0.2f, 0.7f, 0.2f), "Override active: HMD driven by %s (%s)", tracker->serial.c_str(), tracker->tracking_system.c_str());

    BlankLine();
}

static auto RenderMessage(const std::string& message, const ImColor& color) -> void
{
    if (message.empty())
        return;

    ImGui::PushStyleColor(ImGuiCol_Text, color.Value);
    ImGui::TextWrapped("%s", message.c_str());
    ImGui::PopStyleColor();
}

static auto RenderTrackerList(const VRState& state) -> void
{
    const bool sampling = g_calibration.state == CalibrationState_Sampling;

    ImGui::SeparatorText("Headset Tracker");

    bool found = false;

    ImGui::BeginDisabled(sampling);

    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, ImGui::GetTextLineHeight() * 8.0f));
    ImGui::BeginChild("##trackers", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);

    for (auto& device : state.devices) {
        if (device.device_class != vr::TrackedDeviceClass_GenericTracker)
            continue;

        const bool active = g_calibration.valid_profile && device.serial == g_calibration.tracker_serial;
        const bool selected = sampling ? device.id == static_cast<int>(g_calibration.target_id) : active;

        if (!selected && !vr::VRSystem()->IsTrackedDeviceConnected(device.id))
            continue;

        found = true;

        std::string label = std::format("{} ({})", device.model, device.serial);

        ImGui::PushID(device.id);
        if (ImGui::Selectable(label.c_str(), selected, ImGuiSelectableFlags_None, ImVec2(0.0f, ImGui::GetTextLineHeight() * 1.5f)) && !(active && g_calibration.override_active))
            StartCalibration(g_calibration, device.id);
        ImGui::PopID();
    }

    if (!found)
        ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "No trackers found, turn on the one on your headset.");

    ImGui::EndChild();
    ImGui::EndDisabled();

    if (found && !sampling && !g_calibration.valid_profile)
        ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "Select the tracker that is on your headset.");
}

static auto RenderSampling() -> void
{
    const auto& hmd_pose = g_calibration.device_poses[vr::k_unTrackedDeviceIndex_Hmd];
    const auto& tracker_pose = g_calibration.device_poses[g_calibration.target_id];

    if (!hmd_pose.bPoseIsValid)
        RenderMessage("Waiting for the headset to be tracked.", ImColor(0.8f, 0.6f, 0.2f));
    else if (!tracker_pose.bPoseIsValid || tracker_pose.eTrackingResult != vr::TrackingResult_Running_OK)
        RenderMessage("Waiting for the tracker to be tracked.", ImColor(0.8f, 0.6f, 0.2f));
    else
        RenderMessage("Slowly look around you, side to side and up and down.", ImColor(0.2f, 0.7f, 0.2f));

    float fraction = static_cast<float>(g_calibration.sample_progress) / static_cast<float>(g_calibration.sample_target);
    ImGui::ProgressBar(fraction, ImVec2(ImGui::GetContentRegionAvail().x, 0.0f));

    if (ImGui::Button("Cancel", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2)))
        CancelCalibration(g_calibration);
}

static auto RenderFloorCalibration() -> void
{
    const auto& fix = g_calibration.floor_fix;

    ImGui::SeparatorText("Initial Floor Calibration");

    if (fix.state == FloorFixState_Measuring) {
        std::string label = std::format("Leave the controller where it is... {}", fix.seconds_left);

        ImGui::BeginDisabled();
        ImGui::Button(label.c_str(), ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2));
        ImGui::EndDisabled();
        return;
    }

    if (fix.state == FloorFixState_Failed)
        RenderMessage(fix.message, ImColor(0.8f, 0.2f, 0.2f));
    else if (fix.state == FloorFixState_Done)
        RenderMessage(fix.message, ImColor(0.2f, 0.7f, 0.2f));

    if (!g_calibration.chaperone.valid)
        RenderMessage("The floor is not calibrated. Put a controller flat on the floor, then stand where the centre of your play space should be and face forward.", ImColor(0.8f, 0.6f, 0.2f));
    else
        RenderMessage("Put a controller flat on the floor to calibrate it.", ImColor(0.5f, 0.5f, 0.5f));

    ImGui::BeginDisabled(!g_calibration.override_active);

    if (ImGui::Button("Calibrate Floor", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2)))
        StartFloorFix(g_calibration);

    ImGui::EndDisabled();

    if (g_calibration.override_active && g_calibration.chaperone.valid) {
        ImGui::AlignTextToFramePadding();
        ImGui::Text("Headset height: %.1f cm", StandingHeight(g_calibration) * 100.0);
        ImGui::SameLine();
        if (ImGui::Button("-1 cm"))
            AdjustHeight(g_calibration, -0.01);
        ImGui::SameLine();
        if (ImGui::Button("+1 cm"))
            AdjustHeight(g_calibration, 0.01);
    }
}

static auto RenderIdleActions() -> void
{
    const ImGuiStyle& style = ImGui::GetStyle();

    ImGui::SeparatorText("Calibration");

    float button_width = (ImGui::GetContentRegionAvail().x - style.ItemSpacing.x * 2.0f) / 3.0f;

    ImGui::BeginDisabled(!g_calibration.override_active);
    if (ImGui::Button("Recalibrate", ImVec2(button_width, ImGui::GetTextLineHeight() * 2)))
        StartCalibration(g_calibration, g_calibration.target_id);
    ImGui::EndDisabled();

    ImGui::SameLine();
    if (ImGui::Button("Edit Calibration", ImVec2(button_width, ImGui::GetTextLineHeight() * 2))) {
        BeginOffsetEditing(g_calibration);
        g_calibration.state = CalibrationState_Editing;
    }

    ImGui::SameLine();
    if (ImGui::Button("Remove Calibration", ImVec2(button_width, ImGui::GetTextLineHeight() * 2)))
        RemoveCalibration(g_calibration);
}

static auto RenderOffsetEditor() -> void
{
    const ImGuiStyle& style = ImGui::GetStyle();

    float width = ImGui::GetContentRegionAvail().x / 3.0f - style.FramePadding.x;
    float width_f = width - style.FramePadding.x;

    TextWithWidth("YawLabel", "Yaw", width);
    ImGui::SameLine();
    TextWithWidth("PitchLabel", "Pitch", width);
    ImGui::SameLine();
    TextWithWidth("RollLabel", "Roll", width);

    // These edit the tracker-to-head offset, which is the only geometry the driver
    // consumes. Changes apply live - the profile is re-sent every tick while editing.
    bool offset_changed = false;

    ImGui::PushItemWidth(width_f);
    offset_changed |= ImGui::InputDouble("##Yaw", &g_calibration.offset_rotation_euler(1), 0.1, 1.0, "%.8f");
    ImGui::SameLine();
    offset_changed |= ImGui::InputDouble("##Pitch", &g_calibration.offset_rotation_euler(2), 0.1, 1.0, "%.8f");
    ImGui::SameLine();
    offset_changed |= ImGui::InputDouble("##Roll", &g_calibration.offset_rotation_euler(0), 0.1, 1.0, "%.8f");

    TextWithWidth("XLabel", "X", width);
    ImGui::SameLine();
    TextWithWidth("YLabel", "Y", width);
    ImGui::SameLine();
    TextWithWidth("ZLabel", "Z", width);

    offset_changed |= ImGui::InputDouble("##X", &g_calibration.offset_translation_cm(0), 0.1, 1.0, "%.8f");
    ImGui::SameLine();
    offset_changed |= ImGui::InputDouble("##Y", &g_calibration.offset_translation_cm(1), 0.1, 1.0, "%.8f");
    ImGui::SameLine();
    offset_changed |= ImGui::InputDouble("##Z", &g_calibration.offset_translation_cm(2), 0.1, 1.0, "%.8f");

    ImGui::PopItemWidth();

    if (offset_changed)
        ApplyOffsetEditing(g_calibration);

    if (ImGui::Button("Save Profile", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2))) {
        SaveProfile(g_calibration);
        g_calibration.state = CalibrationState_None;
    }
}

static auto RenderCalibrationTab() -> void
{
    const VRState state = ScanDevices();

    RenderStatus(state);

    if (g_calibration.state == CalibrationState_Editing) {
        RenderOffsetEditor();
        return;
    }

    RenderTrackerList(state);
    RenderMessage(g_calibration.message, ImColor(0.8f, 0.6f, 0.2f));
    BlankLine();

    if (g_calibration.state == CalibrationState_Sampling) {
        RenderSampling();
        return;
    }

    if (g_calibration.valid_profile) {
        RenderFloorCalibration();
        BlankLine();
        RenderIdleActions();
    }
}

static auto RenderSmoothingTab() -> void
{
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "NOTE: Changes here take effect instantly, no need to re-calibrate.");
    ImGui::Spacing();
    ImGui::TextWrapped("These settings smooth out tracking so your view and devices look steady instead of shaky. "
                       "If something looks shaky, add more smoothing. If it feels laggy or floaty when you move, "
                       "ease off. Not sure? Hover over a slider for tips.");
    ImGui::Spacing();

    const double cutoff_min = 0.1, cutoff_max = 5.0;
    const double beta_min = 0.0, beta_max = 2.0;

    auto param_sliders = [&](const char* id, protocol::OneEuroParams& p) {
        bool c = false;
        ImGui::PushID(id);

        ImGui::Text("minCutoff");
        ImGui::SameLine(170);
        ImGui::SetNextItemWidth(-1);
        c |= ImGui::SliderScalar("##minCutoff", ImGuiDataType_Double, &p.min_cutoff, &cutoff_min, &cutoff_max, "%.3f Hz");
        ImGui::SetItemTooltip("How steady things look when you are not moving.\n"
                              "Drag left to remove shaking for a calmer image; drag right if things start to feel laggy or floaty.");

        ImGui::Text("beta");
        ImGui::SameLine(170);
        ImGui::SetNextItemWidth(-1);
        c |= ImGui::SliderScalar("##beta", ImGuiDataType_Double, &p.beta, &beta_min, &beta_max, "%.3f Hz");
        ImGui::SetItemTooltip("How quickly tracking keeps up when you move fast.\n"
                              "Drag right if fast movements feel delayed or laggy; drag left if they look shaky.");

        ImGui::Text("dCutoff");
        ImGui::SameLine(170);
        ImGui::SetNextItemWidth(-1);
        c |= ImGui::SliderScalar("##dCutoff", ImGuiDataType_Double, &p.d_cutoff, &cutoff_min, &cutoff_max, "%.3f Hz");
        ImGui::SetItemTooltip("Most people can leave this alone.\n"
                              "It fine-tunes how the smoothing reacts as your movement speed changes.");

        ImGui::PopID();
        return c;
    };

    bool changed = false;

    changed |= ImGui::Checkbox("Smooth headset tracker", &g_calibration.head_filter_enabled);
    ImGui::SetItemTooltip("Steadies what you see through the headset to reduce shaking. This can add a tiny bit of delay, so if your view "
                          "feels laggy when you move quickly, adjust the sliders below.");

    ImGui::Spacing();
    ImGui::SeparatorText("Headset Tracker");
    ImGui::BeginDisabled(!g_calibration.head_filter_enabled);
    changed |= param_sliders("head", g_calibration.head_filter_params);
    ImGui::EndDisabled();

    ImGui::Spacing();
    ImGui::SeparatorText("Relative Calibration");
    ImGui::TextWrapped("Keeps your controllers and other tracked devices lined up with your real space, and "
                       "steadies your view if the headset briefly loses tracking. Add more smoothing if they "
                       "look shaky; ease off if they are slow to line up.");
    ImGui::Spacing();
    changed |= param_sliders("drift", g_calibration.drift_filter_params);

    if (changed)
        SendOneEuroParams();
}

static auto RenderSettingsTab() -> void
{
    const ImGuiStyle& style = ImGui::GetStyle();

    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "NOTE: All settings below require re-calibration to be applied");
    ImGui::Spacing();
    ImGui::Text("Tip: hover over the settings to see additional information.");
    ImGui::Spacing();

    float half_width = (ImGui::GetContentRegionAvail().x - style.ItemSpacing.x) * 0.5f;

    ImGui::BeginChild("##left_panel", ImVec2(half_width, 0), true);

    ImGui::Checkbox("Fallback to SLAM", &g_calibration.fallback_to_slam);
    ImGui::SetItemTooltip("Temporarily uses HMD (SLAM) tracking if the headset tracker loses line of sight.");

    ImGui::Checkbox("Hide Head Tracker", &g_calibration.hide_hmd_tracker);
    ImGui::SetItemTooltip("Hides the tracker mounted on your headset from SteamVR and from apps, so it is not\n"
                          "offered as a body tracker. The driver keeps its own copy of the pose, so the headset\n"
                          "still tracks normally.\n"
                          "The tracker becomes visible again while calibrating, since calibration needs to see it.");

    ImGui::Checkbox("Relative Calibration", &g_calibration.continuous_sync);
    ImGui::SetItemTooltip("Continuously re-aligns SLAM-tracked devices (controllers etc.) to the calibrated space\n"
                          "in the background. The headset's raw SLAM pose is compared against the tracker-driven\n"
                          "pose to measure SLAM drift, and the correction is applied gradually and automatically.");

    ImGui::EndChild();

    ImGui::SameLine();

    ImGui::BeginChild("##right_panel", ImVec2(0, 0), true);

    ImGui::Text("Prediction Time");
    ImGui::SameLine();
    ImGui::SliderFloat("##prediction_time", &g_calibration.prediction_time, 0.0f, 10.0f, "%.1f");
    ImGui::SetItemTooltip("How many frames of prediction SteamVR applies to the tracker.\n"
                          "Some wireless solutions may need more prediction to feel smooth.");

    ImGui::Spacing();

    ImGui::Text("Calibration Speed");

    auto speed = g_calibration.calibration_speed;

    if (ImGui::RadioButton("Fast", speed == CalibrationSpeed_Fast))
        g_calibration.calibration_speed = CalibrationSpeed_Fast;

    if (ImGui::RadioButton("Slow", speed == CalibrationSpeed_Slow))
        g_calibration.calibration_speed = CalibrationSpeed_Slow;

    if (ImGui::RadioButton("Very Slow", speed == CalibrationSpeed_VerySlow))
        g_calibration.calibration_speed = CalibrationSpeed_VerySlow;

    ImGui::SetItemTooltip("Controls how long calibration deltas are collected.");

    ImGui::Spacing();

    ImGui::Text("Tracking System Selection");

    {
        std::vector<std::string> systems;
        char sys_buffer[vr::k_unMaxPropertyStringSize];

        for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
            auto device_class = vr::VRSystem()->GetTrackedDeviceClass(id);
            if (device_class == vr::TrackedDeviceClass_Invalid || device_class == vr::TrackedDeviceClass_TrackingReference)
                continue;

            vr::ETrackedPropertyError sys_err = vr::TrackedProp_Success;
            vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, sys_buffer, vr::k_unMaxPropertyStringSize, &sys_err);
            if (sys_err != vr::TrackedProp_Success)
                continue;

            std::string system(sys_buffer);
            if (system.empty() || system == g_calibration.target_tracking_system)
                continue;

            if (std::find(systems.begin(), systems.end(), system) == systems.end())
                systems.push_back(system);
        }

        if (systems.empty())
            ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "Nothing else connected.");

        for (auto& system : systems) {
            bool synced = g_calibration.IsSystemSynced(system);
            if (ImGui::Checkbox(system.c_str(), &synced)) {
                auto& list = g_calibration.synced_systems;
                auto at = std::find(list.begin(), list.end(), system);

                if (synced && at == list.end())
                    list.push_back(system);
                else if (!synced && at != list.end())
                    list.erase(at);

                SaveProfile(g_calibration);
            }
        }
    }

    ImGui::EndChild();
}

static auto RenderAboutTab() -> void
{
    BlankLine();
    ImGui::Text("OpenVR-SpaceOverride v" SPACEOVERRIDE_VERSION_STRING);
    BlankLine();

    ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "by Nyabsi");
    ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "Special thanks to tach/pushrax for the initial idea for space synchronization");
}

auto UserInterface::Render() -> void
{
    const auto& io = ImGui::GetIO();

    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(io.DisplaySize);

    if (!ImGui::Begin("MainWindow", nullptr, BareWindowFlags)) {
        ImGui::End();
        return;
    }

    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImGui::GetStyleColorVec4(ImGuiCol_Button));

    if (ImGui::BeginTabBar("##tabs")) {
        if (ImGui::BeginTabItem("Calibration")) {
            RenderCalibrationTab();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Smoothing")) {
            RenderSmoothingTab();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Settings")) {
            RenderSettingsTab();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("About")) {
            RenderAboutTab();
            ImGui::EndTabItem();
        }

        ImGui::EndTabBar();
    }

    ImGui::PopStyleColor();
    ImGui::End();
}
