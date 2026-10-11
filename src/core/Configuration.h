// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <core/Calibration.h>

auto LoadProfile(CalibrationContext& ctx) -> void;
auto SaveProfile(const CalibrationContext& ctx) -> void;
