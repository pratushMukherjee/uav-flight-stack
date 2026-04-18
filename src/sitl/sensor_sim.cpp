#include "fcs/sitl/sensor_sim.hpp"

namespace fcs {

SensorSim::SensorSim() = default;

SensorSim::SensorSim(const SensorParams& p, std::uint64_t seed) : p_(p), rng_(seed) {}

ImuSample SensorSim::imu(const DynamicsState& s, const Vec3& accel_ned_nongrav) {
    // IMU measures specific force:  f = (F_non_grav) / m, which equals
    //     f_body = a_total_body - g_body
    // where a_total_ned = a_nongrav_ned + g_ned (NED, z-down).
    // At rest: a_total_ned = g_ned = (0,0,+g); a_total_body = (0,0,+g); g_body=(0,0,+g).
    //   Specific force = 0 - g_body? No — specific force at rest = +g upward in body (reads (0,0,-g)).
    //
    // Correct definition: specific force = a_total_body + ( -g_body ) where convention
    //   a_total_body = body-frame total acceleration (including gravity component from
    //   non-gravitational forces sum).
    //
    // We already have a_nongrav_ned (non-grav acc in NED). a_total_ned = a_nongrav_ned + g_ned.
    // Specific force body = R^T * a_total_ned  -  g_body  = R^T*(a_nongrav_ned + g_ned) - R^T*g_ned
    //                     = R^T * a_nongrav_ned.
    //
    // Simpler still: specific_force_body = a_nongrav_body. At rest (hovering), thrust cancels gravity
    // -> a_nongrav_ned = -g_ned = (0,0,-g) -> rotated into body (level) = (0,0,-g). ✓
    // In free fall, a_nongrav_ned = 0 -> specific_force_body = 0. ✓
    const Vec3 specific_force_body = s.q.rotate_inv(accel_ned_nongrav);

    ImuSample out;
    out.accel_body = specific_force_body + p_.imu_accel_bias + rng_.normal3_iso(p_.imu_accel_sigma);
    out.gyro_body = s.w + p_.imu_gyro_bias + rng_.normal3_iso(p_.imu_gyro_sigma);
    return out;
}

GpsSample SensorSim::gps(const DynamicsState& s) {
    GpsSample g;
    g.p_ned = s.p + Vec3{rng_.normal(p_.gps_pos_xy_sigma),
                         rng_.normal(p_.gps_pos_xy_sigma),
                         rng_.normal(p_.gps_pos_z_sigma)};
    g.v_ned = s.v + rng_.normal3_iso(p_.gps_vel_sigma);
    return g;
}

double SensorSim::baro(const DynamicsState& s) {
    const double alt = -s.p.z;
    return alt + p_.baro_bias + rng_.normal(p_.baro_sigma);
}

Vec3 SensorSim::mag(const DynamicsState& s) {
    // Rotate reference NED mag field into body frame and add unit noise.
    Vec3 m_body = s.q.rotate_inv(p_.mag_ned);
    m_body = m_body + rng_.normal3_iso(p_.mag_sigma);
    return m_body;
}

} // namespace fcs
