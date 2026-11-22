// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <math.h>

#include <openvr_driver.h>

struct VrMat3 {
    double m[3][3];
};

class VrVec3 {
public:
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr VrVec3() = default;
    constexpr VrVec3(double x, double y, double z) : x(x), y(y), z(z) {}
    constexpr VrVec3(const vr::HmdVector3d_t& v) : x(v.v[0]), y(v.v[1]), z(v.v[2]) {}
    constexpr VrVec3(const vr::HmdVector3_t& v) : x(v.v[0]), y(v.v[1]), z(v.v[2]) {}
    constexpr VrVec3(const double (&v)[3]) : x(v[0]), y(v[1]), z(v[2]) {}

    constexpr operator vr::HmdVector3d_t() const { return { x, y, z }; }

    [[nodiscard]] constexpr auto operator+(const VrVec3& v) const -> VrVec3 { return { x + v.x, y + v.y, z + v.z }; }
    [[nodiscard]] constexpr auto operator-(const VrVec3& v) const -> VrVec3 { return { x - v.x, y - v.y, z - v.z }; }
    [[nodiscard]] constexpr auto operator*(double scale) const -> VrVec3 { return { x * scale, y * scale, z * scale }; }
    [[nodiscard]] constexpr auto operator/(double scale) const -> VrVec3 { return { x / scale, y / scale, z / scale }; }

    [[nodiscard]] constexpr auto operator[](int index) const -> double { return index == 0 ? x : index == 1 ? y : z; }
    [[nodiscard]] constexpr auto operator[](int index) -> double& { return index == 0 ? x : index == 1 ? y : z; }

    [[nodiscard]] constexpr auto LengthSquared() const -> double { return x * x + y * y + z * z; }
    [[nodiscard]] auto Length() const -> double { return sqrt(LengthSquared()); }

    constexpr auto CopyToArray(double destination[3]) const -> void {
        destination[0] = x;
        destination[1] = y;
        destination[2] = z;
    }

    [[nodiscard]] static constexpr auto FromMatrix(const vr::HmdMatrix34_t& matrix) -> VrVec3 { return { matrix.m[0][3], matrix.m[1][3], matrix.m[2][3] }; }

    static const VrVec3 Zero;
};

inline constexpr VrVec3 VrVec3::Zero = { 0.0, 0.0, 0.0 };

class VrQuat {
public:
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr VrQuat() = default;
    constexpr VrQuat(double w, double x, double y, double z) : w(w), x(x), y(y), z(z) {}
    constexpr VrQuat(const vr::HmdQuaternion_t& q) : w(q.w), x(q.x), y(q.y), z(q.z) {}

    constexpr operator vr::HmdQuaternion_t() const { return { w, x, y, z }; }

    [[nodiscard]] constexpr auto operator-() const -> VrQuat { return { -w, -x, -y, -z }; }
    [[nodiscard]] constexpr auto operator*(const VrQuat& q) const -> VrQuat {
        return {
            (w * q.w) - (x * q.x) - (y * q.y) - (z * q.z),
            (w * q.x) + (x * q.w) + (y * q.z) - (z * q.y),
            (w * q.y) + (y * q.w) + (z * q.x) - (x * q.z),
            (w * q.z) + (z * q.w) + (x * q.y) - (y * q.x),
        };
    }

    [[nodiscard]] constexpr auto operator*(const VrVec3& v) const -> VrVec3 {
        VrQuat rotated = *this * VrQuat(0.0, v.x, v.y, v.z) * Conjugate();
        return { rotated.x, rotated.y, rotated.z };
    }

    [[nodiscard]] constexpr auto Conjugate() const -> VrQuat { return { w, -x, -y, -z }; }
    [[nodiscard]] auto Length() const -> double { return sqrt(Dot(*this, *this)); }

    [[nodiscard]] auto Normalized() const -> VrQuat {
        double length = Length();
        return length > 0.0 ? VrQuat(w / length, x / length, y / length, z / length) : *this;
    }

    [[nodiscard]] auto ProjectYaw() const -> VrQuat {
        double length = sqrt(w * w + y * y);
        return length < 1e-9 ? Identity : VrQuat(w / length, 0.0, y / length, 0.0);
    }

    [[nodiscard]] constexpr auto ToMatrix() const -> VrMat3 {
        double xx = x * x, yy = y * y, zz = z * z;
        double xy = x * y, xz = x * z, yz = y * z;
        double wx = w * x, wy = w * y, wz = w * z;

        return { {
            { 1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy) },
            { 2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx) },
            { 2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy) },
        } };
    }

    [[nodiscard]] static constexpr auto Dot(const VrQuat& a, const VrQuat& b) -> double { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
    [[nodiscard]] static auto Angle(const VrQuat& a, const VrQuat& b) -> double { return 2.0 * acos(fmin(1.0, fabs(Dot(a, b)))); }

    static auto Slerp(const VrQuat& a, VrQuat b, double alpha) -> VrQuat {
        double dot = Dot(a, b);
        if (dot < 0.0) {
            dot = -dot;
            b = -b;
        }

        double weight_a = 1.0 - alpha;
        double weight_b = alpha;
        if (dot <= 0.9995) {
            double theta = acos(dot);
            double sin_theta = sin(theta);
            weight_a = sin((1.0 - alpha) * theta) / sin_theta;
            weight_b = sin(alpha * theta) / sin_theta;
        }

        VrQuat result = {
            weight_a * a.w + weight_b * b.w,
            weight_a * a.x + weight_b * b.x,
            weight_a * a.y + weight_b * b.y,
            weight_a * a.z + weight_b * b.z
        };

        return result.Normalized();
    }

    template <typename MatrixType>
    static auto FromMatrix(const MatrixType& matrix) -> VrQuat {
        const auto& m = matrix.m;

        VrQuat q = {
            sqrt(fmax(0, 1 + m[0][0] + m[1][1] + m[2][2])) / 2,
            sqrt(fmax(0, 1 + m[0][0] - m[1][1] - m[2][2])) / 2,
            sqrt(fmax(0, 1 - m[0][0] + m[1][1] - m[2][2])) / 2,
            sqrt(fmax(0, 1 - m[0][0] - m[1][1] + m[2][2])) / 2,
        };

        q.x = copysign(q.x, m[2][1] - m[1][2]);
        q.y = copysign(q.y, m[0][2] - m[2][0]);
        q.z = copysign(q.z, m[1][0] - m[0][1]);

        return q;
    }

    static const VrQuat Identity;
};

inline constexpr VrQuat VrQuat::Identity = { 1.0, 0.0, 0.0, 0.0 };
