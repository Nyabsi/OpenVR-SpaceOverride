// SPDX-License-Identifier: AGPL-3.0-only

#include "UserInterface.h"

#include <stdio.h>

#include <algorithm>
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

    if (!g_calibration.valid_profile)
        ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "No calibration. Press Calibrate, then move your head to identify the headset tracker.");
    else if (!tracker)
        ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Headset tracker (%s) not connected, override disabled", g_calibration.tracker_serial.c_str());
    else if (!g_calibration.enabled)
        ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Override disabled (HMD tracking system changed?)");
    else
        ImGui::TextColored(ImColor(0.2f, 0.7f, 0.2f), "Override active: HMD driven by %s (%s)", tracker->serial.c_str(), tracker->tracking_system.c_str());

    BlankLine();
}

static auto RenderWizard() -> void
{
    const ImGuiStyle& style = ImGui::GetStyle();

    auto& wiz = g_calibration.wizard;
    auto& fix = g_calibration.floor_fix;

    float full = ImGui::GetContentRegionAvail().x;
    float line_h = ImGui::GetTextLineHeight();
    float nav_w = full / 4.0f;
    float nav_h = line_h * 2.0f;

    float body_top = ImGui::GetCursorPosY();
    float nav_y = ImGui::GetWindowContentRegionMax().y - nav_h;

    bool can_back = false, can_next = false;
    const char* next_label = "Next";

    auto centred = [&](const char* text, float scale, ImColor col) {
        ImGui::SetWindowFontScale(scale);
        float w = ImGui::CalcTextSize(text).x;
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);
        ImGui::TextColored(col, "%s", text);
        ImGui::SetWindowFontScale(1.0f);
    };

    auto heading = [&](const char* text) {
        centred(text, 1.5f, ImColor(0.9f, 0.9f, 0.9f));
        BlankLine();
    };

    // Wrapped inside a narrower column and that column centred, rather than each line
    // centred individually - ragged-on-both-sides prose is harder to read than a block
    // that simply sits in the middle.
    auto body = [&](const char* text) {
        float w = full * 0.75f;
        float x = ImGui::GetCursorPosX() + (full - w) * 0.5f;
        ImGui::SetCursorPosX(x);
        ImGui::PushTextWrapPos(x + w);
        ImGui::TextWrapped("%s", text);
        ImGui::PopTextWrapPos();
    };

    int seconds_left = 0;
    const char* caption = "";

    // Anything counting down owns the middle of the page: a big number and one line
    // saying what to do, placed between heading and buttons rather than wherever the
    // preceding text happened to end.
    if (WizardCountdown(g_calibration, seconds_left, caption)) {
        float mid = body_top + (nav_y - body_top) * 0.5f - line_h * 3.0f;
        if (mid > body_top)
            ImGui::SetCursorPosY(mid);

        char number[16];
        snprintf(number, sizeof number, "%d", seconds_left);

        centred(number, 3.0f, ImColor(0.2f, 0.7f, 0.2f));
        BlankLine();
        centred(caption, 1.2f, ImColor(0.9f, 0.9f, 0.9f));
    }
    else {
        switch (wiz.page)
        {
        case WizardPage_Intro:
            heading("Let's Calibrate Your Offset");
            body("This works out where your headset tracker sits relative to your head, so the "
                 "headset can be driven from it.");
            BlankLine();
            body("Mount the tracker on your headset the way you intend to use it, and make sure "
                 "both are switched on and tracking before you continue.");
            can_next = true;
            break;

        case WizardPage_DetectIntro:
            heading("Finding Your Tracker");
            body("First we need to work out which tracker is the one on your head.");
            BlankLine();
            body("When you continue, move your head around for a few seconds - side to side and "
                 "up and down. Whichever tracker moves with you is the one.");

            // Only present after an attempt that stopped early. Without it, landing back
            // here reads as the same page appearing again for no reason.
            if (!wiz.message.empty()) {
                BlankLine();
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(ImColor(0.8f, 0.6f, 0.2f)));
                body(wiz.message.c_str());
                ImGui::PopStyleColor();
            }

            can_back = can_next = true;
            next_label = wiz.message.empty() ? "Start" : "Try again";
            break;

        case WizardPage_Detecting: {
            heading("Finding Your Tracker");

            float mid = body_top + (nav_y - body_top) * 0.5f - line_h * 2.0f;
            if (mid > ImGui::GetCursorPosY())
                ImGui::SetCursorPosY(mid);

            centred("Move your head around.", 1.2f, ImColor(0.2f, 0.7f, 0.2f));
            BlankLine();

            float frac = g_calibration.sample_target > 0 ? static_cast<float>(g_calibration.sample_progress) / static_cast<float>(g_calibration.sample_target) : 0.0f;

            float w = full * 0.5f;
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);
            ImGui::ProgressBar(frac, ImVec2(w, 0));
            break;
        }

        case WizardPage_TrackerFound:
            heading("Is This Your Tracker?");
            body("This is the one that moved with your head:");
            BlankLine();

            centred(wiz.tracker_label.c_str(), 1.4f, ImColor(0.2f, 0.7f, 0.2f));

            BlankLine();
            body("If that isn't the tracker mounted on your headset, go back and try again - "
                 "keep every other tracker still while you move.");

            can_back = can_next = true;
            next_label = "Yes, continue";
            break;

        case WizardPage_PoseIntro:
            heading("Moving Your Head");
            body("Found it. Now the offset itself, which comes from watching how the headset and "
                 "the tracker move together.");
            BlankLine();
            body("You'll be asked for four movements in turn - left, right, back to centre, then "
                 "up. Move slowly and smoothly; how far you turn matters far less than how "
                 "steadily, and turning about different axes matters more than either.");

            if (!wiz.message.empty()) {
                BlankLine();
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(ImColor(0.8f, 0.6f, 0.2f)));
                body(wiz.message.c_str());
                ImGui::PopStyleColor();
            }

            can_back = can_next = true;
            next_label = wiz.message.empty() ? "Start" : "Try again";
            break;

        case WizardPage_Result: {
            heading("Calibrated Pose");

            float w = full * 0.5f;
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

            if (ImGui::BeginTable("##calibrated_pose", 2, ImGuiTableFlags_SizingStretchProp, ImVec2(w, 0))) {
                auto row = [](const char* label, const char* fmt, double v) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "%s", label);
                    ImGui::TableNextColumn();
                    ImGui::Text(fmt, v);
                };

                row("X", "%.2f cm", g_calibration.calibrated_translation(0));
                row("Y", "%.2f cm", g_calibration.calibrated_translation(1));
                row("Z", "%.2f cm", g_calibration.calibrated_translation(2));
                row("Residual (RMS)", "%.1f mm", g_calibration.calibration_rms_error * 1000.0);

                ImGui::EndTable();
            }

            BlankLine();
            if (g_calibration.calibration_rms_error > 0.005)
                centred("Residual is higher than ideal.", 1.0f, ImColor(0.8f, 0.6f, 0.2f));
            else
                centred("That's a good calibration.", 1.0f, ImColor(0.2f, 0.7f, 0.2f));

            can_back = can_next = true;
            break;
        }

        case WizardPage_FloorIntro:
            heading("Set Your Floor");
            body("Put one controller flat on the floor, roughly where you stand, and let go of it.");
            BlankLine();
            body("Either hand is fine - whichever ends up lower is the one that gets used. It'll "
                 "be measured for five seconds once you continue.");
            can_back = can_next = true;
            break;

        case WizardPage_FloorResult:
            if (fix.state == FloorFixState_Done) {
                heading("Your Height");

                char height[32];
                snprintf(height, sizeof height, "%.1f cm", WizardStandingHeight(g_calibration) * 100.0);
                centred(height, 2.4f, ImColor(0.2f, 0.7f, 0.2f));

                BlankLine();
                body("If that doesn't match your height, nudge the floor until it does.");
                BlankLine();

                float w = nav_w * 2.0f + style.ItemSpacing.x;
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

                if (ImGui::Button("-1 cm", ImVec2(nav_w, nav_h)))
                    WizardAdjustHeight(g_calibration, -0.01);
                ImGui::SameLine();
                if (ImGui::Button("+1 cm", ImVec2(nav_w, nav_h)))
                    WizardAdjustHeight(g_calibration, 0.01);

                can_back = can_next = true;
            }
            else {
                heading("Couldn't Measure the Floor");
                body(fix.message.c_str());
                BlankLine();

                float w = nav_w * 2.0f;
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

                if (ImGui::Button("Try again", ImVec2(w, nav_h))) {
                    StartFloorFix(g_calibration);
                    wiz.page = WizardPage_FloorSampling;
                }

                can_back = true;
            }
            break;

        case WizardPage_RecenterIntro:
            heading("Set Your Centre");
            body("Stand where you want the centre of your play space to be, and face your monitor.");
            BlankLine();
            body("You'll have five seconds to hold still once you continue.");
            can_back = can_next = true;
            next_label = "Recentre";
            break;

        case WizardPage_Done:
            heading("All Set");
            body("Your offset, floor and play space centre are calibrated and saved.");
            can_next = true;
            next_label = "Finish";
            break;

        default:
            break;
        }
    }

    // Pinned to the bottom of the page rather than trailing the content, so they sit in
    // the same place on every step regardless of how much is above them.
    ImGui::SetCursorPosY(nav_y);

    if (can_back) {
        if (ImGui::Button("Back", ImVec2(nav_w, nav_h)))
            WizardBack(g_calibration);
    }
    else {
        ImGui::Dummy(ImVec2(nav_w, nav_h));
    }

    ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - nav_w);

    if (can_next) {
        if (ImGui::Button(next_label, ImVec2(nav_w, nav_h)))
            WizardNext(g_calibration);
    }
    else {
        ImGui::Dummy(ImVec2(nav_w, nav_h));
    }

    if (wiz.confirm_poor_result)
        ImGui::OpenPopup("Calibration quality");

    if (ImGui::BeginPopupModal("Calibration quality", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextWrapped("This calibration has a residual of %.1f mm, which is higher than it should be.\n\n"
                           "Redoing it usually helps more than anything further along can.",
            g_calibration.calibration_rms_error * 1000.0);
        BlankLine();

        if (ImGui::Button("Calibrate again", ImVec2(160, 0))) {
            wiz.confirm_poor_result = false;
            ImGui::CloseCurrentPopup();
            StartWizard(g_calibration);
        }

        ImGui::SameLine();
        if (ImGui::Button("Use it anyway", ImVec2(160, 0))) {
            ImGui::CloseCurrentPopup();
            WizardNext(g_calibration);
        }

        ImGui::EndPopup();
    }
}

static auto RenderIdleActions() -> void
{
    const ImGuiStyle& style = ImGui::GetStyle();

    float button_width = ImGui::GetContentRegionAvail().x;
    if (g_calibration.valid_profile)
        button_width = (button_width - style.ItemSpacing.x * 2.0f) / 3.0f;

    if (ImGui::Button("Calibrate", ImVec2(button_width, ImGui::GetTextLineHeight() * 2)))
        StartWizard(g_calibration);

    if (g_calibration.valid_profile) {
        ImGui::SameLine();
        if (ImGui::Button("Edit Calibration", ImVec2(button_width, ImGui::GetTextLineHeight() * 2))) {
            BeginOffsetEditing(g_calibration);
            g_calibration.state = CalibrationState_Editing;
        }

        ImGui::SameLine();
        if (ImGui::Button("Remove Calibration", ImVec2(button_width, ImGui::GetTextLineHeight() * 2))) {
            g_calibration.Clear();
            SaveProfile(g_calibration);
        }
    }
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
    // The wizard owns the whole tab while it is running - status lines and device list
    // included. Leaving them up turns a step-by-step flow into a panel with a wizard
    // stuck to the bottom of it.
    if (g_calibration.wizard.page != WizardPage_None) {
        RenderWizard();
        return;
    }

    RenderStatus(ScanDevices());

    if (g_calibration.state == CalibrationState_None)
        RenderIdleActions();
    else if (g_calibration.state == CalibrationState_Editing)
        RenderOffsetEditor();
    else
        ImGui::Button("Calibration in progress...", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2));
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
