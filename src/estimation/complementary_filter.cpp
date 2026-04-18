#include "fcs/estimation/complementary_filter.hpp"

#include <cmath>

namespace fcs {

ComplementaryFilter::ComplementaryFilter() = default;

ComplementaryFilter::ComplementaryFilter(const CompFilterParams& p) : p_(p) {}

void ComplementaryFilter::reset(const Quat& q0) { q_ = q0.normalized(); }

namespace {

// Build attitude quaternion from accel (pitch/roll only). Assume specific force ~ +g in body-up
// direction when at rest -> accel_body points opposite gravity. Body-up in body frame is -z.
// Given accel_body a_b, infer gravity direction: g_dir_body = -a_b / |a_b|.
// Roll and pitch:
//   roll  = atan2(-a_y, -a_z)     (if +x is forward, +y is right, +z is down in body)
//   pitch = atan2( a_x, sqrt(a_y^2 + a_z^2))
Quat attitude_from_accel(const Vec3& a_body, double yaw_current) {
    const double ax = a_body.x;
    const double ay = a_body.y;
    const double az = a_body.z;
    const double roll = std::atan2(-ay, -az);
    const double pitch = std::atan2(ax, std::sqrt(ay * ay + az * az));
    return Quat::from_euler(roll, pitch, yaw_current);
}

// Extract yaw angle from a body-frame magnetometer reading + current attitude.
// Rotate mag_body into NED via current attitude, then yaw = atan2(m_e, m_n).
double yaw_from_mag(const Quat& q, const Vec3& mag_body) {
    const Vec3 mag_ned = q.rotate(mag_body);
    // NED: north = x, east = y. Horizontal projection:
    const double mn = mag_ned.x;
    const double me = mag_ned.y;
    return std::atan2(me, mn);
}

} // namespace

void ComplementaryFilter::step(const Vec3& gyro_body, const Vec3& accel_body, const Vec3& mag_body,
                               double dt) {
    if (dt <= 0.0) return;

    // (1) Propagate gyro.
    q_ = q_.integrate(gyro_body, dt);

    // (2) Accel fusion, only if near 1g (otherwise we're accelerating, skip).
    const double a_norm = accel_body.norm();
    if (a_norm > 0.5 * p_.gravity_mps2 && a_norm < 1.5 * p_.gravity_mps2) {
        const auto euler = q_.to_euler();
        const Quat q_acc = attitude_from_accel(accel_body, euler[2]);
        q_ = Quat::slerp(q_, q_acc, p_.alpha_accel);
    }

    // (3) Mag fusion on yaw only.
    if (mag_body.norm() > 1.0e-6) {
        const auto euler = q_.to_euler();
        const double yaw_meas = yaw_from_mag(q_, mag_body);
        const Quat q_mag = Quat::from_euler(euler[0], euler[1], yaw_meas);
        q_ = Quat::slerp(q_, q_mag, p_.alpha_mag);
    }

    q_ = q_.normalized();
}

} // namespace fcs
