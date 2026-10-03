// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <math.h>

#include <numbers>

#include "VrMaths.h"

namespace oneeuro {
    struct Params {
        double min_cutoff = 1.0;
        double beta = 0.0;
        double d_cutoff = 1.0;
    };

    inline auto Alpha(double cutoff, double dt) -> double
    {
        double tau = 1.0 / (2.0 * std::numbers::pi * cutoff);
        return 1.0 / (1.0 + tau / dt);
    }

    class Vec3 {
    public:
        Params params;

        auto Reset() -> void { initialized_ = false; }

        auto Filter(const VrVec3& x, double dt) -> VrVec3 {
            if (!initialized_) {
                value_ = x;
                derivative_ = VrVec3::Zero;
                initialized_ = true;
                return value_;
            }

            double alpha_derivative = Alpha(params.d_cutoff, dt);
            for (int i = 0; i < 3; i++) {
                double raw_derivative = (x[i] - value_[i]) / dt;
                derivative_[i] = alpha_derivative * raw_derivative + (1.0 - alpha_derivative) * derivative_[i];
            }

            double alpha_value = Alpha(params.min_cutoff + params.beta * derivative_.Length(), dt);
            for (int i = 0; i < 3; i++)
                value_[i] = alpha_value * x[i] + (1.0 - alpha_value) * value_[i];

            return value_;
        }
    private:
        bool initialized_ = false;
        VrVec3 value_;
        VrVec3 derivative_;
    };

    class Quat {
    public:
        Params params;

        auto Reset() -> void { initialized_ = false; }

        auto Filter(VrQuat x, double dt) -> VrQuat {
            x = x.Normalized();
            if (!initialized_) {
                value_ = x;
                speed_ = 0.0;
                initialized_ = true;
                return value_;
            }

            double dot = VrQuat::Dot(value_, x);
            if (dot < 0.0) {
                dot = -dot;
                x = -x;
            }
            if (dot > 1.0)
                dot = 1.0;

            double raw_speed = (2.0 * acos(dot)) / dt;
            double alpha_derivative = Alpha(params.d_cutoff, dt);
            speed_ = alpha_derivative * raw_speed + (1.0 - alpha_derivative) * speed_;

            double alpha_value = Alpha(params.min_cutoff + params.beta * speed_, dt);
            value_ = VrQuat::Slerp(value_, x, alpha_value);
            return value_;
        }
    private:
        bool initialized_ = false;
        VrQuat value_;
        double speed_ = 0.0;
    };
}
