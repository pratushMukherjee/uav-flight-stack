// quat.hpp — unit quaternion utilities. Hamilton convention: q = w + x i + y j + z k.
// q_nb rotates a body-frame vector into the NED frame.
#pragma once

#include "fcs/util/vec3.hpp"

#include <array>
#include <cmath>

namespace fcs {

struct Quat {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static constexpr Quat identity() { return Quat{1.0, 0.0, 0.0, 0.0}; }

    // Quaternion from an axis-angle rotation vector (rad).
    static Quat from_rotvec(const Vec3& r) {
        const double a = r.norm();
        if (a < 1.0e-12) {
            // First-order small-angle: q = [1, r/2]
            return Quat{1.0, r.x * 0.5, r.y * 0.5, r.z * 0.5}.normalized();
        }
        const double ha = 0.5 * a;
        const double s = std::sin(ha) / a;
        return Quat{std::cos(ha), r.x * s, r.y * s, r.z * s};
    }

    // From Euler RPY (radians): roll(x) -> pitch(y) -> yaw(z), ZYX convention
    static Quat from_euler(double roll, double pitch, double yaw) {
        const double cr = std::cos(roll * 0.5);
        const double sr = std::sin(roll * 0.5);
        const double cp = std::cos(pitch * 0.5);
        const double sp = std::sin(pitch * 0.5);
        const double cy = std::cos(yaw * 0.5);
        const double sy = std::sin(yaw * 0.5);
        return Quat{
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        }.normalized();
    }

    // Hamilton product: this * r
    Quat operator*(const Quat& r) const {
        return Quat{
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w
        };
    }

    Quat conjugate() const { return Quat{w, -x, -y, -z}; }
    double norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }
    Quat normalized() const {
        const double n = norm();
        if (n < 1.0e-12) return identity();
        return Quat{w / n, x / n, y / n, z / n};
    }

    // Rotate body-frame vector into the NED frame (treats q as q_nb).
    Vec3 rotate(const Vec3& v) const {
        // q * (0, v) * q_conj, algebraically reduced
        const double tx = 2.0 * (y * v.z - z * v.y);
        const double ty = 2.0 * (z * v.x - x * v.z);
        const double tz = 2.0 * (x * v.y - y * v.x);
        return Vec3{
            v.x + w * tx + (y * tz - z * ty),
            v.y + w * ty + (z * tx - x * tz),
            v.z + w * tz + (x * ty - y * tx)
        };
    }

    // Inverse rotation: NED into body frame.
    Vec3 rotate_inv(const Vec3& v) const { return conjugate().rotate(v); }

    // ZYX Euler extraction. Returns {roll, pitch, yaw} in radians.
    std::array<double, 3> to_euler() const {
        const double sinr_cosp = 2.0 * (w * x + y * z);
        const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        const double roll = std::atan2(sinr_cosp, cosr_cosp);

        const double sinp = 2.0 * (w * y - z * x);
        double pitch;
        if (std::fabs(sinp) >= 1.0) {
            pitch = std::copysign(3.141592653589793 / 2.0, sinp);
        } else {
            pitch = std::asin(sinp);
        }

        const double siny_cosp = 2.0 * (w * z + x * y);
        const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        const double yaw = std::atan2(siny_cosp, cosy_cosp);

        return {roll, pitch, yaw};
    }

    // Integrate angular velocity (body frame, rad/s) over dt (s). First-order small-step form.
    Quat integrate(const Vec3& omega_body, double dt) const {
        const Quat dq = Quat::from_rotvec(omega_body * dt);
        return (*this * dq).normalized();
    }

    // SLERP between unit quaternions. t in [0,1].
    static Quat slerp(const Quat& a, const Quat& b, double t) {
        double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
        Quat bb = b;
        if (dot < 0.0) {
            bb = Quat{-b.w, -b.x, -b.y, -b.z};
            dot = -dot;
        }
        if (dot > 0.9995) {
            // Linear fallback
            Quat r{a.w + t * (bb.w - a.w),
                   a.x + t * (bb.x - a.x),
                   a.y + t * (bb.y - a.y),
                   a.z + t * (bb.z - a.z)};
            return r.normalized();
        }
        const double theta_0 = std::acos(dot);
        const double theta = theta_0 * t;
        const double sin_theta = std::sin(theta);
        const double sin_theta_0 = std::sin(theta_0);
        const double s0 = std::cos(theta) - dot * sin_theta / sin_theta_0;
        const double s1 = sin_theta / sin_theta_0;
        return Quat{
            s0 * a.w + s1 * bb.w,
            s0 * a.x + s1 * bb.x,
            s0 * a.y + s1 * bb.y,
            s0 * a.z + s1 * bb.z
        }.normalized();
    }
};

} // namespace fcs
