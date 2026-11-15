// SPDX-License-Identifier: AGPL-3.0-only

#include "Configuration.h"

#include <stdio.h>
#include <string.h>

#include <format>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include <core/ProfileStore.h>
#include <helper/ErrorHelper.h>

static constexpr size_t FloatsPerQuad = sizeof(vr::HmdQuad_t) / sizeof(float);

static auto EncodeFloatArray(std::span<const float> values) -> nlohmann::json
{
    nlohmann::json array = nlohmann::json::array();
    for (float value : values)
        array.push_back(static_cast<double>(value));

    return array;
}

static auto DecodeFloatArray(const nlohmann::json& array, std::span<float> values) -> void
{
    if (!array.is_array())
        throw std::runtime_error(std::format("expected array, got {}", array.dump()));

    if (array.size() != values.size())
        throw std::runtime_error("wrong buffer size");

    for (size_t i = 0; i < values.size(); ++i)
        values[i] = array[i].get<float>();
}

static auto ReadNumber(const nlohmann::json& j, const char* key, double fallback) -> double
{
    return j.contains(key) && j[key].is_number() ? j[key].get<double>() : fallback;
}

static auto ReadBool(const nlohmann::json& j, const char* key, bool fallback) -> bool
{
    return j.contains(key) && j[key].is_boolean() ? j[key].get<bool>() : fallback;
}

static auto ReadString(const nlohmann::json& j, const char* key, const std::string& fallback) -> std::string
{
    return j.contains(key) && j[key].is_string() ? j[key].get<std::string>() : fallback;
}

static auto EncodeOneEuro(const protocol::OneEuroParams& params) -> nlohmann::json
{
    nlohmann::json j;
    j["minCutoff"] = params.min_cutoff;
    j["beta"] = params.beta;
    j["dCutoff"] = params.d_cutoff;
    return j;
}

static auto DecodeOneEuro(const nlohmann::json& j, const char* key, const protocol::OneEuroParams& fallback) -> protocol::OneEuroParams
{
    protocol::OneEuroParams params = fallback;

    if (j.contains(key) && j[key].is_object()) {
        params.min_cutoff = ReadNumber(j[key], "minCutoff", fallback.min_cutoff);
        params.beta = ReadNumber(j[key], "beta", fallback.beta);
        params.d_cutoff = ReadNumber(j[key], "dCutoff", fallback.d_cutoff);
    }

    return params;
}

static auto EncodeChaperone(const CalibrationContext::Chaperone& chaperone) -> nlohmann::json
{
    std::vector<float> geometry(chaperone.geometry.size() * FloatsPerQuad);
    if (!geometry.empty())
        memcpy(geometry.data(), chaperone.geometry.data(), geometry.size() * sizeof(float));

    nlohmann::json j;
    j["auto_apply"] = chaperone.auto_apply;
    j["play_space_size"] = EncodeFloatArray(chaperone.play_space_size.v);
    j["standing_center"] = EncodeFloatArray(std::span(&chaperone.standing_center.m[0][0], 12));
    j["geometry"] = EncodeFloatArray(geometry);
    return j;
}

static auto DecodeChaperone(const nlohmann::json& j, CalibrationContext::Chaperone& chaperone) -> void
{
    chaperone.auto_apply = j.at("auto_apply").get<bool>();

    DecodeFloatArray(j.at("play_space_size"), chaperone.play_space_size.v);
    DecodeFloatArray(j.at("standing_center"), std::span(&chaperone.standing_center.m[0][0], 12));

    std::vector<float> geometry(j.at("geometry").size());
    DecodeFloatArray(j.at("geometry"), geometry);

    if (geometry.size() % FloatsPerQuad != 0)
        throw std::runtime_error("chaperone geometry is incomplete");

    chaperone.geometry.resize(geometry.size() / FloatsPerQuad);
    if (!geometry.empty())
        memcpy(chaperone.geometry.data(), geometry.data(), geometry.size() * sizeof(float));

    // Having a boundary and having walls are different things. A record with no quads is the
    // normal one here - it is what makes the universe calibrated without inventing walls - and
    // it still carries the standing pose, which is where the floor lives. Tying validity to the
    // quad count would load that pose and then never apply it.
    chaperone.valid = true;
}

static auto ParseProfile(CalibrationContext& ctx, const std::string& text) -> void
{
    const nlohmann::json profiles = nlohmann::json::parse(text);
    if (!profiles.is_array() || profiles.empty())
        throw std::runtime_error("no profiles in file");

    const nlohmann::json& j = profiles.at(0);

    ctx.target_tracking_system = j.at("target_tracking_system").get<std::string>();
    ctx.hmd_serial = ReadString(j, "hmd_serial", ctx.hmd_serial);
    ctx.tracker_serial = ReadString(j, "tracker_serial", ctx.tracker_serial);

    ctx.calibrated_rotation(0) = j.at("roll").get<double>();
    ctx.calibrated_rotation(1) = j.at("yaw").get<double>();
    ctx.calibrated_rotation(2) = j.at("pitch").get<double>();
    ctx.calibrated_translation(0) = j.at("x").get<double>();
    ctx.calibrated_translation(1) = j.at("y").get<double>();
    ctx.calibrated_translation(2) = j.at("z").get<double>();
    ctx.calibrated_scale = ReadNumber(j, "scale", 1.0);
    ctx.target_model_scale = ReadNumber(j, "targetModelScale", ctx.calibrated_scale);

    if (ctx.target_model_scale <= 0.0)
        ctx.target_model_scale = 1.0;

    ctx.fallback_to_slam = j.at("fallbackSlam").get<bool>();
    ctx.hide_hmd_tracker = ReadBool(j, "hideTracker", false);
    ctx.continuous_sync = ReadBool(j, "continuousSync", true);
    ctx.prediction_time = static_cast<float>(ReadNumber(j, "predictionTime", 1.0));

    ctx.head_filter_enabled = ReadBool(j, "headFilterEnabled", true);
    ctx.head_filter_params = DecodeOneEuro(j, "headFilter", { 2.0, 0.5, 1.0 });
    ctx.drift_filter_params = DecodeOneEuro(j, "driftFilter", { 1.0, 0.4, 0.85 });

    ctx.valid_relative_offset = j.contains("rel_qw") && j["rel_qw"].is_number();
    if (ctx.valid_relative_offset) {
        ctx.relative_rotation.w = j.at("rel_qw").get<double>();
        ctx.relative_rotation.x = j.at("rel_qx").get<double>();
        ctx.relative_rotation.y = j.at("rel_qy").get<double>();
        ctx.relative_rotation.z = j.at("rel_qz").get<double>();
        ctx.relative_translation.v[0] = j.at("rel_tx").get<double>();
        ctx.relative_translation.v[1] = j.at("rel_ty").get<double>();
        ctx.relative_translation.v[2] = j.at("rel_tz").get<double>();
    }

    ctx.calibration_speed = static_cast<CalibrationSpeed>(static_cast<int>(ReadNumber(j, "calibration_speed", ctx.calibration_speed)));

    // Absent on an older profile, which is not the same as an empty list - leaving it empty lets the
    // headset's own system be seeded in, whereas a saved empty list means the user cleared it.
    if (j.contains("synced_systems") && j["synced_systems"].is_array()) {
        ctx.synced_systems.clear();

        for (const auto& system : j["synced_systems"]) {
            if (system.is_string())
                ctx.synced_systems.push_back(system.get<std::string>());
        }
    }

    if (j.contains("chaperone") && j["chaperone"].is_object()) {
        DecodeChaperone(j["chaperone"], ctx.chaperone);
        ctx.chaperone.tracking_system = ctx.target_tracking_system;
    }

    ctx.valid_profile = true;
}

static auto SerializeProfile(const CalibrationContext& ctx) -> std::string
{
    if (!ctx.valid_profile)
        return "";

    nlohmann::json j;
    j["target_tracking_system"] = ctx.target_tracking_system;
    j["hmd_serial"] = ctx.hmd_serial;
    j["tracker_serial"] = ctx.tracker_serial;
    j["roll"] = ctx.calibrated_rotation(0);
    j["yaw"] = ctx.calibrated_rotation(1);
    j["pitch"] = ctx.calibrated_rotation(2);
    j["x"] = ctx.calibrated_translation(0);
    j["y"] = ctx.calibrated_translation(1);
    j["z"] = ctx.calibrated_translation(2);
    j["scale"] = ctx.calibrated_scale;
    j["targetModelScale"] = ctx.target_model_scale;
    j["fallbackSlam"] = ctx.fallback_to_slam;
    j["hideTracker"] = ctx.hide_hmd_tracker;
    j["continuousSync"] = ctx.continuous_sync;
    j["predictionTime"] = ctx.prediction_time;
    j["headFilterEnabled"] = ctx.head_filter_enabled;
    j["headFilter"] = EncodeOneEuro(ctx.head_filter_params);
    j["driftFilter"] = EncodeOneEuro(ctx.drift_filter_params);
    j["calibration_speed"] = static_cast<int>(ctx.calibration_speed);
    j["synced_systems"] = ctx.synced_systems;

    if (ctx.valid_relative_offset) {
        j["rel_qw"] = ctx.relative_rotation.w;
        j["rel_qx"] = ctx.relative_rotation.x;
        j["rel_qy"] = ctx.relative_rotation.y;
        j["rel_qz"] = ctx.relative_rotation.z;
        j["rel_tx"] = ctx.relative_translation.v[0];
        j["rel_ty"] = ctx.relative_translation.v[1];
        j["rel_tz"] = ctx.relative_translation.v[2];
    }

    if (ctx.chaperone.valid)
        j["chaperone"] = EncodeChaperone(ctx.chaperone);

    nlohmann::json profiles = nlohmann::json::array();
    profiles.push_back(j);

    return profiles.dump(4);
}

auto LoadProfile(CalibrationContext& ctx) -> void
{
    ctx.valid_profile = false;

    try {
        const std::string text = ProfileStore::Read();
        if (text.empty()) {
            printf("Profile is empty\n");
            ctx.Clear();
            return;
        }

        ParseProfile(ctx, text);
        printf("Loaded profile\n");
    }
    catch (const std::exception& ex) {
        ErrorHelper::Show(std::format("Failed to read the calibration, you need to calibrate again.\nReason: {}", ex.what()));
        ctx.Clear();
    }
}

auto SaveProfile(const CalibrationContext& ctx) -> void
{
    try {
        ProfileStore::Write(SerializeProfile(ctx));
        printf("Saved profile\n");
    }
    catch (const std::exception& ex) {
        static bool reported = false;
        if (!reported) {
            reported = true;
            ErrorHelper::Show(std::format("Failed to save the calibration, it will be lost when the application closes.\nReason: {}", ex.what()));
        }
    }
}
