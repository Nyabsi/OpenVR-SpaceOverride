// SPDX-License-Identifier: AGPL-3.0-only

#include "UserInterface.h"
#include "Calibration.h"
#include "Configuration.h"
#include "Version.h"

#include <string>
#include <vector>
#include <algorithm>
#include <imgui.h>

const ImGuiWindowFlags bareWindowFlags =
		ImGuiWindowFlags_NoTitleBar |
		ImGuiWindowFlags_NoResize |
		ImGuiWindowFlags_NoMove |
		ImGuiWindowFlags_NoScrollbar |
		ImGuiWindowFlags_NoScrollWithMouse;

const ImGuiWindowFlags modalWindowFlags =
		ImGuiWindowFlags_NoTitleBar |
		ImGuiWindowFlags_NoResize |
		ImGuiWindowFlags_NoMove;

void UserInterface::Render(bool runningInOverlay)
{
	auto textWithWidth = [](const char *label, const char *text, float width) {
		ImGui::BeginChild(label, ImVec2(width, ImGui::GetTextLineHeightWithSpacing()));
		ImGui::Text(text);
		ImGui::EndChild();
	};

	auto &io = ImGui::GetIO();
	ImGuiStyle &style = ImGui::GetStyle();

	ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
	ImGui::SetNextWindowSize(io.DisplaySize);

	if (!ImGui::Begin("MainWindow", nullptr, bareWindowFlags))
	{
		ImGui::End();
		return;
	}

	ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImGui::GetStyleColorVec4(ImGuiCol_Button));

	if (ImGui::BeginTabBar("##tabs")) {

		if (ImGui::BeginTabItem("Calibration")) {

			VRState state;
			{
				auto &trackingSystems = state.trackingSystems;
				char buffer[vr::k_unMaxPropertyStringSize];

				for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
				{
					vr::ETrackedPropertyError err = vr::TrackedProp_Success;
					auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
					if (deviceClass == vr::TrackedDeviceClass_Invalid)
						continue;

					if (deviceClass != vr::TrackedDeviceClass_TrackingReference)
					{
						vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize, &err);

						if (err == vr::TrackedProp_Success)
						{
							std::string system(buffer);
							auto existing = std::find(trackingSystems.begin(), trackingSystems.end(), system);
							if (existing != trackingSystems.end())
							{
								if (deviceClass == vr::TrackedDeviceClass_HMD)
								{
									trackingSystems.erase(existing);
									trackingSystems.insert(trackingSystems.begin(), system);
								}
							}
							else
							{
								trackingSystems.push_back(system);
							}

							VRDevice device;
							device.id = id;
							device.deviceClass = deviceClass;
							device.trackingSystem = system;

							vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, buffer, vr::k_unMaxPropertyStringSize, &err);
							device.model = std::string(buffer);

							vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, buffer, vr::k_unMaxPropertyStringSize, &err);
							device.serial = std::string(buffer);

							device.controllerRole = (vr::ETrackedControllerRole) vr::VRSystem()->GetInt32TrackedDeviceProperty(id, vr::Prop_ControllerRoleHint_Int32, &err);
							state.devices.push_back(device);
						}
						else
						{
							printf("failed to get tracking system name for id %d\n", id);
						}
					}
				}
			}

			const VRDevice *hmd = nullptr;
			const VRDevice *tracker = nullptr;
			for (auto &device : state.devices)
			{
				if (device.id == vr::k_unTrackedDeviceIndex_Hmd)
					hmd = &device;
				if (!CalCtx.trackerSerial.empty() && device.serial == CalCtx.trackerSerial)
					tracker = &device;
			}

				// The wizard owns the whole tab while it is running - status lines and device list
				// included. Leaving them up turns a step-by-step flow into a panel with a wizard
				// stuck to the bottom of it.
				if (CalCtx.wizard.page == WizardPage::None)
				{
				if (hmd)
					ImGui::Text("HMD: %s (%s)", hmd->serial.c_str(), hmd->trackingSystem.c_str());
				else
					ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "No HMD detected");
	
				if (!CalCtx.validProfile)
					ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "No calibration. Press Calibrate, then move your head to identify the headset tracker.");
				else if (!tracker)
					ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Headset tracker (%s) not connected, override disabled", CalCtx.trackerSerial.c_str());
				else if (!CalCtx.enabled)
					ImGui::TextColored(ImColor(0.8f, 0.2f, 0.2f), "Override disabled (HMD tracking system changed?)");
				else
					ImGui::TextColored(ImColor(0.2f, 0.7f, 0.2f), "Override active: HMD driven by %s (%s)", tracker->serial.c_str(), tracker->trackingSystem.c_str());
	
				ImGui::Text("");
				}

			if (CalCtx.wizard.page != WizardPage::None)
			{
				auto &wiz = CalCtx.wizard;
				auto &fix = CalCtx.floorFix;

				float full = ImGui::GetContentRegionAvail().x;
				float lineH = ImGui::GetTextLineHeight();
				float navW = full / 4.0f;
				float navH = lineH * 2.0f;

				float bodyTop = ImGui::GetCursorPosY();
				float navY = ImGui::GetWindowContentRegionMax().y - navH;

				bool canBack = false, canNext = false;
				const char *nextLabel = "Next";

				auto centred = [&](const char *text, float scale, ImColor col) {
					ImGui::SetWindowFontScale(scale);
					float w = ImGui::CalcTextSize(text).x;
					ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);
					ImGui::TextColored(col, "%s", text);
					ImGui::SetWindowFontScale(1.0f);
				};

				auto heading = [&](const char *text) {
					centred(text, 1.5f, ImColor(0.9f, 0.9f, 0.9f));
					ImGui::Text("");
				};

				// Wrapped inside a narrower column and that column centred, rather than each line
				// centred individually - ragged-on-both-sides prose is harder to read than a block
				// that simply sits in the middle.
				auto body = [&](const char *text) {
					float w = full * 0.75f;
					float x = ImGui::GetCursorPosX() + (full - w) * 0.5f;
					ImGui::SetCursorPosX(x);
					ImGui::PushTextWrapPos(x + w);
					ImGui::TextWrapped("%s", text);
					ImGui::PopTextWrapPos();
				};

				int secondsLeft = 0;
				const char *caption = "";

				// Anything counting down owns the middle of the page: a big number and one line
				// saying what to do, placed between heading and buttons rather than wherever the
				// preceding text happened to end.
				if (WizardCountdown(CalCtx, secondsLeft, caption))
				{
					float mid = bodyTop + (navY - bodyTop) * 0.5f - lineH * 3.0f;
					if (mid > bodyTop)
						ImGui::SetCursorPosY(mid);

					char number[16];
					snprintf(number, sizeof number, "%d", secondsLeft);

					centred(number, 3.0f, ImColor(0.2f, 0.7f, 0.2f));
					ImGui::Text("");
					centred(caption, 1.2f, ImColor(0.9f, 0.9f, 0.9f));
				}
				else
				{
					switch (wiz.page)
					{
					case WizardPage::Intro:
						heading("Let's Calibrate Your Offset");
						body("This works out where your headset tracker sits relative to your head, so the "
							"headset can be driven from it.");
						ImGui::Text("");
						body("Mount the tracker on your headset the way you intend to use it, and make sure "
							"both are switched on and tracking before you continue.");
						canNext = true;
						break;

					case WizardPage::DetectIntro:
						heading("Finding Your Tracker");
						body("First we need to work out which tracker is the one on your head.");
						ImGui::Text("");
						body("When you continue, move your head around for a few seconds - side to side and "
							"up and down. Whichever tracker moves with you is the one.");

						// Only present after an attempt that stopped early. Without it, landing back
						// here reads as the same page appearing again for no reason.
						if (!wiz.message.empty())
						{
							ImGui::Text("");
							ImGui::PushStyleColor(ImGuiCol_Text, (ImVec4)ImColor(0.8f, 0.6f, 0.2f));
							body(wiz.message.c_str());
							ImGui::PopStyleColor();
						}

						canBack = canNext = true;
						nextLabel = wiz.message.empty() ? "Start" : "Try again";
						break;

					case WizardPage::Detecting:
					{
						heading("Finding Your Tracker");

						float mid = bodyTop + (navY - bodyTop) * 0.5f - lineH * 2.0f;
						if (mid > ImGui::GetCursorPosY())
							ImGui::SetCursorPosY(mid);

						centred("Move your head around.", 1.2f, ImColor(0.2f, 0.7f, 0.2f));
						ImGui::Text("");

						float frac = CalCtx.sampleTarget > 0
							? (float)CalCtx.sampleProgress / (float)CalCtx.sampleTarget : 0.0f;

						float w = full * 0.5f;
						ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);
						ImGui::ProgressBar(frac, ImVec2(w, 0));
						break;
					}

					case WizardPage::TrackerFound:
						heading("Is This Your Tracker?");
						body("This is the one that moved with your head:");
						ImGui::Text("");

						centred(wiz.trackerLabel.c_str(), 1.4f, ImColor(0.2f, 0.7f, 0.2f));

						ImGui::Text("");
						body("If that isn't the tracker mounted on your headset, go back and try again - "
							"keep every other tracker still while you move.");

						canBack = canNext = true;
						nextLabel = "Yes, continue";
						break;

					case WizardPage::PoseIntro:
						heading("Moving Your Head");
						body("Found it. Now the offset itself, which comes from watching how the headset and "
							"the tracker move together.");
						ImGui::Text("");
						body("You'll be asked for four movements in turn - left, right, back to centre, then "
							"up. Move slowly and smoothly; how far you turn matters far less than how "
							"steadily, and turning about different axes matters more than either.");

						if (!wiz.message.empty())
						{
							ImGui::Text("");
							ImGui::PushStyleColor(ImGuiCol_Text, (ImVec4)ImColor(0.8f, 0.6f, 0.2f));
							body(wiz.message.c_str());
							ImGui::PopStyleColor();
						}

						canBack = canNext = true;
						nextLabel = wiz.message.empty() ? "Start" : "Try again";
						break;

					case WizardPage::Result:
					{
						heading("Calibrated Pose");

						float w = full * 0.5f;
						ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

						if (ImGui::BeginTable("##calibrated_pose", 2, ImGuiTableFlags_SizingStretchProp, ImVec2(w, 0)))
						{
							auto row = [](const char *label, const char *fmt, double v) {
								ImGui::TableNextRow();
								ImGui::TableNextColumn();
								ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "%s", label);
								ImGui::TableNextColumn();
								ImGui::Text(fmt, v);
							};

							row("X", "%.2f cm", CalCtx.calibratedTranslation(0));
							row("Y", "%.2f cm", CalCtx.calibratedTranslation(1));
							row("Z", "%.2f cm", CalCtx.calibratedTranslation(2));
							row("Residual (RMS)", "%.1f mm", CalCtx.calibrationRmsError * 1000.0);

							ImGui::EndTable();
						}

						ImGui::Text("");
						if (CalCtx.calibrationRmsError > 0.005)
							centred("Residual is higher than ideal.", 1.0f, ImColor(0.8f, 0.6f, 0.2f));
						else
							centred("That's a good calibration.", 1.0f, ImColor(0.2f, 0.7f, 0.2f));

						canBack = canNext = true;
						break;
					}

					case WizardPage::FloorIntro:
						heading("Set Your Floor");
						body("Put one controller flat on the floor, roughly where you stand, and let go of it.");
						ImGui::Text("");
						body("Either hand is fine - whichever ends up lower is the one that gets used. It'll "
							"be measured for five seconds once you continue.");
						canBack = canNext = true;
						break;

					case WizardPage::FloorResult:
						if (fix.state == FloorFixState::Done)
						{
							heading("Your Height");

							char height[32];
							snprintf(height, sizeof height, "%.1f cm", WizardStandingHeight(CalCtx) * 100.0);
							centred(height, 2.4f, ImColor(0.2f, 0.7f, 0.2f));

							ImGui::Text("");
							body("If that doesn't match your height, nudge the floor until it does.");
							ImGui::Text("");

							float w = navW * 2.0f + style.ItemSpacing.x;
							ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

							if (ImGui::Button("-1 cm", ImVec2(navW, navH)))
								WizardAdjustHeight(CalCtx, -0.01);
							ImGui::SameLine();
							if (ImGui::Button("+1 cm", ImVec2(navW, navH)))
								WizardAdjustHeight(CalCtx, 0.01);

							canBack = canNext = true;
						}
						else
						{
							heading("Couldn't Measure the Floor");
							body(fix.message.c_str());
							ImGui::Text("");

							float w = navW * 2.0f;
							ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (full - w) * 0.5f);

							if (ImGui::Button("Try again", ImVec2(w, navH)))
							{
								StartFloorFix(CalCtx);
								wiz.page = WizardPage::FloorSampling;
							}

							canBack = true;
						}
						break;

					case WizardPage::RecenterIntro:
						heading("Set Your Centre");
						body("Stand where you want the centre of your play space to be, and face your monitor.");
						ImGui::Text("");
						body("You'll have five seconds to hold still once you continue.");
						canBack = canNext = true;
						nextLabel = "Recentre";
						break;

					case WizardPage::Done:
						heading("All Set");
						body("Your offset, floor and play space centre are calibrated and saved.");
						canNext = true;
						nextLabel = "Finish";
						break;

					default:
						break;
					}
				}

				// Pinned to the bottom of the page rather than trailing the content, so they sit in
				// the same place on every step regardless of how much is above them.
				ImGui::SetCursorPosY(navY);

				if (canBack)
				{
					if (ImGui::Button("Back", ImVec2(navW, navH)))
						WizardBack(CalCtx);
				}
				else
				{
					ImGui::Dummy(ImVec2(navW, navH));
				}

				ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - navW);

				if (canNext)
				{
					if (ImGui::Button(nextLabel, ImVec2(navW, navH)))
						WizardNext(CalCtx);
				}
				else
				{
					ImGui::Dummy(ImVec2(navW, navH));
				}

				if (wiz.confirmPoorResult)
					ImGui::OpenPopup("Calibration quality");

				if (ImGui::BeginPopupModal("Calibration quality", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
				{
					ImGui::TextWrapped(
						"This calibration has a residual of %.1f mm, which is higher than it should be.\n\n"
						"Redoing it usually helps more than anything further along can.",
						CalCtx.calibrationRmsError * 1000.0);
					ImGui::Text("");

					if (ImGui::Button("Calibrate again", ImVec2(160, 0)))
					{
						wiz.confirmPoorResult = false;
						ImGui::CloseCurrentPopup();
						StartWizard(CalCtx);
					}

					ImGui::SameLine();
					if (ImGui::Button("Use it anyway", ImVec2(160, 0)))
					{
						ImGui::CloseCurrentPopup();
						WizardNext(CalCtx);
					}

					ImGui::EndPopup();
				}
			}
			else if (CalCtx.state == CalibrationState::None)
			{
				float buttonWidth = ImGui::GetContentRegionAvail().x;
				if (CalCtx.validProfile)
					buttonWidth = (buttonWidth - style.ItemSpacing.x * 2.0f) / 3.0f;

				if (ImGui::Button("Calibrate", ImVec2(buttonWidth, ImGui::GetTextLineHeight() * 2)))
				{
					StartWizard(CalCtx);
				}

				if (CalCtx.validProfile)
				{
					ImGui::SameLine();
					if (ImGui::Button("Edit Calibration", ImVec2(buttonWidth, ImGui::GetTextLineHeight() * 2)))
					{
						BeginOffsetEditing(CalCtx);
						CalCtx.state = CalibrationState::Editing;
					}

					ImGui::SameLine();
					if (ImGui::Button("Remove Calibration", ImVec2(buttonWidth, ImGui::GetTextLineHeight() * 2)))
					{
						CalCtx.Clear();
						SaveProfile(CalCtx);
					}
				}

				/*
				float chapWidth = ImGui::GetContentRegionAvail().x;
				if (CalCtx.chaperone.valid)
					chapWidth = (chapWidth - style.ItemSpacing.x) / 2.0f;

				ImGui::Text("");
				if (ImGui::Button("Copy Chaperone Bounds to profile", ImVec2(chapWidth, ImGui::GetTextLineHeight() * 2)))
				{
					LoadChaperoneBounds();
					SaveProfile(CalCtx);
				}

				if (CalCtx.chaperone.valid)
				{
					ImGui::SameLine();
					if (ImGui::Button("Paste Chaperone Bounds", ImVec2(chapWidth, ImGui::GetTextLineHeight() * 2)))
					{
						ApplyChaperoneBounds();
					}

					if (ImGui::Checkbox(" Paste Chaperone Bounds automatically when geometry resets", &CalCtx.chaperone.autoApply))
					{
						SaveProfile(CalCtx);
					}
				}

				ImGui::Text("");
				*/
			}
			else if (CalCtx.state == CalibrationState::Editing)
			{
				float width = ImGui::GetContentRegionAvail().x / 3.0f - style.FramePadding.x;
				float widthF = width - style.FramePadding.x;

				textWithWidth("YawLabel", "Yaw", width);
				ImGui::SameLine();
				textWithWidth("PitchLabel", "Pitch", width);
				ImGui::SameLine();
				textWithWidth("RollLabel", "Roll", width);

				// These edit the tracker-to-head offset, which is the only geometry the driver
				// consumes. Changes apply live - the profile is re-sent every tick while editing.
				bool offsetChanged = false;

				ImGui::PushItemWidth(widthF);
				offsetChanged |= ImGui::InputDouble("##Yaw", &CalCtx.offsetRotationEuler(1), 0.1, 1.0, "%.8f");
				ImGui::SameLine();
				offsetChanged |= ImGui::InputDouble("##Pitch", &CalCtx.offsetRotationEuler(2), 0.1, 1.0, "%.8f");
				ImGui::SameLine();
				offsetChanged |= ImGui::InputDouble("##Roll", &CalCtx.offsetRotationEuler(0), 0.1, 1.0, "%.8f");

				textWithWidth("XLabel", "X", width);
				ImGui::SameLine();
				textWithWidth("YLabel", "Y", width);
				ImGui::SameLine();
				textWithWidth("ZLabel", "Z", width);

				offsetChanged |= ImGui::InputDouble("##X", &CalCtx.offsetTranslationCm(0), 0.1, 1.0, "%.8f");
				ImGui::SameLine();
				offsetChanged |= ImGui::InputDouble("##Y", &CalCtx.offsetTranslationCm(1), 0.1, 1.0, "%.8f");
				ImGui::SameLine();
				offsetChanged |= ImGui::InputDouble("##Z", &CalCtx.offsetTranslationCm(2), 0.1, 1.0, "%.8f");

				ImGui::PopItemWidth();

				if (offsetChanged)
					ApplyOffsetEditing(CalCtx);

				if (ImGui::Button("Save Profile", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2)))
				{
					SaveProfile(CalCtx);
					CalCtx.state = CalibrationState::None;
				}
			}
			else
			{
				ImGui::Button("Calibration in progress...", ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2));
			}


			ImGui::EndTabItem();
		}

		if (ImGui::BeginTabItem("Smoothing"))
		{
			ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "NOTE: Changes here take effect instantly, no need to re-calibrate.");
			ImGui::Spacing();
			ImGui::TextWrapped(
				"These settings smooth out tracking so your view and devices look steady instead of shaky. "
				"If something looks shaky, add more smoothing. If it feels laggy or floaty when you move, "
				"ease off. Not sure? Hover over a slider for tips.");
			ImGui::Spacing();

			const double cutoffMin = 0.1, cutoffMax = 5.0;
			const double betaMin = 0.0, betaMax = 2.0;

			auto paramSliders = [&](const char* id, protocol::OneEuroParams& p) {
				bool c = false;
				ImGui::PushID(id);

				ImGui::Text("minCutoff");
				ImGui::SameLine(170);
				ImGui::SetNextItemWidth(-1);
				c |= ImGui::SliderScalar("##minCutoff", ImGuiDataType_Double, &p.min_cutoff, &cutoffMin, &cutoffMax, "%.3f Hz");
				ImGui::SetItemTooltip(
					"How steady things look when you are not moving.\n"
					"Drag left to remove shaking for a calmer image; drag right if things start to feel laggy or floaty."
				);

				ImGui::Text("beta");
				ImGui::SameLine(170);
				ImGui::SetNextItemWidth(-1);
				c |= ImGui::SliderScalar("##beta", ImGuiDataType_Double, &p.beta, &betaMin, &betaMax, "%.3f Hz");
				ImGui::SetItemTooltip(
					"How quickly tracking keeps up when you move fast.\n"
					"Drag right if fast movements feel delayed or laggy; drag left if they look shaky."
				);

				ImGui::Text("dCutoff");
				ImGui::SameLine(170);
				ImGui::SetNextItemWidth(-1);
				c |= ImGui::SliderScalar("##dCutoff", ImGuiDataType_Double, &p.d_cutoff, &cutoffMin, &cutoffMax, "%.3f Hz");
				ImGui::SetItemTooltip(
					"Most people can leave this alone.\n"
					"It fine-tunes how the smoothing reacts as your movement speed changes."
				);

				ImGui::PopID();
				return c;
			};

			bool changed = false;

			changed |= ImGui::Checkbox("Smooth headset tracker", &CalCtx.headFilterEnabled);
			ImGui::SetItemTooltip("Steadies what you see through the headset to reduce shaking. This can add a tiny bit of delay, so if your view feels laggy when you move quickly, adjust the sliders below.");

			ImGui::Spacing();
			ImGui::SeparatorText("Headset Tracker");
			ImGui::BeginDisabled(!CalCtx.headFilterEnabled);
			changed |= paramSliders("head", CalCtx.headFilterParams);
			ImGui::EndDisabled();

			ImGui::Spacing();
			ImGui::SeparatorText("Relative Calibration");
			ImGui::TextWrapped(
				"Keeps your controllers and other tracked devices lined up with your real space, and "
				"steadies your view if the headset briefly loses tracking. Add more smoothing if they "
				"look shaky; ease off if they are slow to line up.");
			ImGui::Spacing();
			changed |= paramSliders("drift", CalCtx.driftFilterParams);

			if (changed)
				SendOneEuroParams();

			ImGui::EndTabItem();
		}

		if (ImGui::BeginTabItem("Settings"))
		{
			ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "NOTE: All settings below require re-calibration to be applied");
			ImGui::Spacing();
			ImGui::Text("Tip: hover over the settings to see additional information.");
			ImGui::Spacing();

			float halfWidth = (ImGui::GetContentRegionAvail().x - style.ItemSpacing.x) * 0.5f;

			ImGui::BeginChild("##left_panel", ImVec2(halfWidth, 0), true);

			ImGui::Checkbox("Fallback to SLAM", &CalCtx.fallbackToSlam);
			ImGui::SetItemTooltip(
				"Temporarily uses HMD (SLAM) tracking if the headset tracker loses line of sight.");

			ImGui::Checkbox("Hide Head Tracker", &CalCtx.hideHmdTracker);
			ImGui::SetItemTooltip(
				"Hides the tracker mounted on your headset from SteamVR and from apps, so it is not\n"
				"offered as a body tracker. The driver keeps its own copy of the pose, so the headset\n"
				"still tracks normally.\n"
				"The tracker becomes visible again while calibrating, since calibration needs to see it.");

			ImGui::Checkbox("Relative Calibration", &CalCtx.continuousSync);
			ImGui::SetItemTooltip(
				"Continuously re-aligns SLAM-tracked devices (controllers etc.) to the calibrated space\n"
				"in the background. The headset's raw SLAM pose is compared against the tracker-driven\n"
				"pose to measure SLAM drift, and the correction is applied gradually and automatically.");

			ImGui::EndChild();

			ImGui::SameLine();

			ImGui::BeginChild("##right_panel", ImVec2(0, 0), true);

			ImGui::Text("Prediction Time");
			ImGui::SameLine();
			ImGui::SliderFloat("##prediction_time", &CalCtx.predictionTime, 0.0f, 10.0f, "%.1f");
			ImGui::SetItemTooltip(
				"How many frames of prediction SteamVR applies to the tracker.\n"
				"Some wireless solutions may need more prediction to feel smooth.");

			ImGui::Spacing();

			ImGui::Text("Calibration Speed");

			auto speed = CalCtx.calibrationSpeed;

			if (ImGui::RadioButton("Fast", speed == CalibrationContext::FAST))
				CalCtx.calibrationSpeed = CalibrationContext::FAST;

			if (ImGui::RadioButton("Slow", speed == CalibrationContext::SLOW))
				CalCtx.calibrationSpeed = CalibrationContext::SLOW;

			if (ImGui::RadioButton("Very Slow", speed == CalibrationContext::VERY_SLOW))
				CalCtx.calibrationSpeed = CalibrationContext::VERY_SLOW;

			ImGui::SetItemTooltip("Controls how long calibration deltas are collected.");

			ImGui::Spacing();

			ImGui::Text("Tracking System Selection");

			{
				std::vector<std::string> systems;
				char sysBuffer[vr::k_unMaxPropertyStringSize];

				for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
				{
					auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
					if (deviceClass == vr::TrackedDeviceClass_Invalid || deviceClass == vr::TrackedDeviceClass_TrackingReference)
						continue;

					vr::ETrackedPropertyError sysErr = vr::TrackedProp_Success;
					vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, sysBuffer, vr::k_unMaxPropertyStringSize, &sysErr);
					if (sysErr != vr::TrackedProp_Success)
						continue;

					std::string system(sysBuffer);
					if (system.empty() || system == CalCtx.targetTrackingSystem)
						continue;

					if (std::find(systems.begin(), systems.end(), system) == systems.end())
						systems.push_back(system);
				}

				if (systems.empty())
				{
					ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "Nothing else connected.");
				}

				for (auto &system : systems)
				{
					bool synced = CalCtx.IsSystemSynced(system);
					if (ImGui::Checkbox(system.c_str(), &synced))
					{
						auto &list = CalCtx.syncedSystems;
						auto at = std::find(list.begin(), list.end(), system);

						if (synced && at == list.end())
							list.push_back(system);
						else if (!synced && at != list.end())
							list.erase(at);

						SaveProfile(CalCtx);
					}
				}
			}

			ImGui::EndChild();

			ImGui::EndTabItem();
		}

		if (ImGui::BeginTabItem("About"))
		{
			ImGui::Text("");
			ImGui::Text("OpenVR-SpaceOverride v" SPACEOVERRIDE_VERSION_STRING);
			ImGui::Text("");

			ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "by Nyabsi");
			ImGui::TextColored(ImColor(0.5f, 0.5f, 0.5f), "Special thanks to tach/pushrax for the initial idea for space synchronization");

			ImGui::EndTabItem();
		}

		ImGui::EndTabBar();
	}

	ImGui::PopStyleColor();
	ImGui::End();
}
