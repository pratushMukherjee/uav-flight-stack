#include "fcs/control/position_controller.hpp"

#include <algorithm>
#include <cmath>

namespace fcs {

PositionController::PositionController() = default;

PositionController::PositionController(const PositionGains& g) : g_(g) {}

void PositionController::set_gains(const PositionGains& g) { g_ = g; }

void PositionController::reset() {
    i_vel_ = Vec3::zero();
}

PositionCommand PositionController::step(const Vec3& pos_sp, const Vec3& vel_sp_ff, double yaw_sp,
                                         const Vec3& pos, const Vec3& vel, double dt) {
    if (dt <= 0.0) dt = 1.0e-3;

    // Position loop -> velocity setpoint.
    Vec3 vel_sp;
    vel_sp.x = g_.kp_pos_xy * (pos_sp.x - pos.x) + vel_sp_ff.x;
    vel_sp.y = g_.kp_pos_xy * (pos_sp.y - pos.y) + vel_sp_ff.y;
    vel_sp.z = g_.kp_pos_z  * (pos_sp.z - pos.z) + vel_sp_ff.z;

    // Clamp velocity setpoint.
    vel_sp.x = std::clamp(vel_sp.x, -g_.max_vel_xy, g_.max_vel_xy);
    vel_sp.y = std::clamp(vel_sp.y, -g_.max_vel_xy, g_.max_vel_xy);
    vel_sp.z = std::clamp(vel_sp.z, -g_.max_vel_z,  g_.max_vel_z);

    // Velocity loop -> desired NED acceleration (excluding gravity).
    const Vec3 vel_err = vel_sp - vel;

    Vec3 a_cmd_ned;
    a_cmd_ned.x = g_.kp_vel_xy * vel_err.x + g_.ki_vel_xy * i_vel_.x;
    a_cmd_ned.y = g_.kp_vel_xy * vel_err.y + g_.ki_vel_xy * i_vel_.y;
    a_cmd_ned.z = g_.kp_vel_z  * vel_err.z + g_.ki_vel_z  * i_vel_.z;

    // Update integrator (simple clamp; will refine via back-calc when saturated).
    const Vec3 i_next = i_vel_ + vel_err * dt;

    // Desired body-z direction in NED:
    // Vehicle must produce thrust along body -z (i.e., body-up). To counter gravity
    // and achieve commanded accel, required force per unit mass in NED is
    //   a_required = a_cmd_ned - g_ned     (subtract gravity because we need net a_cmd)
    // Wait — Newton: m*a_total_ned = F_thrust_ned + m*g_ned, and we want a_total = a_cmd.
    // So F_thrust_ned = m*(a_cmd - g_ned). Thrust body-frame is (0,0,-|T|), so in NED it's
    //   F_thrust_ned = -|T| * (q * e3) = -|T| * z_body_in_ned.
    // Solving for z_body_in_ned direction: points opposite to F_thrust_ned,
    //   z_body_in_ned ∝ -(a_cmd - g_ned) = g_ned - a_cmd.
    // |T| = m * ||a_cmd - g_ned||.
    Vec3 force_per_m = Vec3{a_cmd_ned.x, a_cmd_ned.y, a_cmd_ned.z - g_.g_mps2};
    double thrust_mag_accel = force_per_m.norm();
    if (thrust_mag_accel < 1.0e-6) {
        force_per_m = Vec3{0.0, 0.0, -g_.g_mps2};
        thrust_mag_accel = g_.g_mps2;
    }
    // z_b_des is the direction opposite to force_per_m, i.e. body "down" direction in NED.
    Vec3 z_b_des = (force_per_m * -1.0) * (1.0 / thrust_mag_accel);
    // Upright hover: force_per_m = (0,0,-g); z_b_des = (0,0,+1) = NED +down = body-z points down.
    // cos_tilt = z_b_des.z (positive = upright; 1 = perfectly upright).
    const double cos_tilt = z_b_des.z;
    const double cos_min = std::cos(g_.max_tilt_rad);
    if (cos_tilt < cos_min) {
        const double horiz = std::hypot(z_b_des.x, z_b_des.y);
        if (horiz > 1.0e-9) {
            const double sin_max = std::sin(g_.max_tilt_rad);
            const double scale = sin_max / horiz;
            z_b_des.x *= scale;
            z_b_des.y *= scale;
            z_b_des.z = cos_min;
            z_b_des = z_b_des.normalized();
        }
    }

    // Scalar thrust (N): mass * |a_cmd - g*e3|.
    double thrust_n = g_.mass_kg * thrust_mag_accel;
    const bool saturated = (thrust_n < g_.min_thrust_n) || (thrust_n > g_.max_thrust_n);
    thrust_n = std::clamp(thrust_n, g_.min_thrust_n, g_.max_thrust_n);

    // Apply simple anti-windup on velocity integrator: don't integrate when we hit
    // tilt or thrust saturation. (Back-calculation-lite.)
    if (!saturated) {
        i_vel_ = i_next;
    } else {
        // Relaxation toward zero to avoid runaway.
        i_vel_ = i_vel_ * 0.995;
    }
    // Hard integrator clamp.
    const double IMAX = 5.0;
    i_vel_.x = std::clamp(i_vel_.x, -IMAX, IMAX);
    i_vel_.y = std::clamp(i_vel_.y, -IMAX, IMAX);
    i_vel_.z = std::clamp(i_vel_.z, -IMAX, IMAX);

    // Build attitude from z_b_des and yaw_sp.
    // x_c = [cos(yaw), sin(yaw), 0] (NED x/y-plane heading). In NED, yaw is about +z (down),
    // which means positive yaw rotates clockwise when viewed from above. We use:
    //   x_c = [cos(yaw), sin(yaw), 0]
    const Vec3 x_c{std::cos(yaw_sp), std::sin(yaw_sp), 0.0};

    // y_b = z_b x x_c normalized, x_b = y_b x z_b.
    Vec3 y_b = z_b_des.cross(x_c);
    double y_n = y_b.norm();
    if (y_n < 1.0e-6) {
        // Degenerate alignment, fall back to world y-axis
        y_b = Vec3{0.0, 1.0, 0.0};
    } else {
        y_b = y_b * (1.0 / y_n);
    }
    Vec3 x_b = y_b.cross(z_b_des).normalized();

    // Build rotation matrix columns = [x_b | y_b | z_b] (body axes expressed in NED), then
    // convert to quaternion.
    const double r00 = x_b.x, r01 = y_b.x, r02 = z_b_des.x;
    const double r10 = x_b.y, r11 = y_b.y, r12 = z_b_des.y;
    const double r20 = x_b.z, r21 = y_b.z, r22 = z_b_des.z;

    const double trace = r00 + r11 + r22;
    Quat q_nb;
    if (trace > 0.0) {
        const double s = 0.5 / std::sqrt(trace + 1.0);
        q_nb.w = 0.25 / s;
        q_nb.x = (r21 - r12) * s;
        q_nb.y = (r02 - r20) * s;
        q_nb.z = (r10 - r01) * s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
        q_nb.w = (r21 - r12) / s;
        q_nb.x = 0.25 * s;
        q_nb.y = (r01 + r10) / s;
        q_nb.z = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
        q_nb.w = (r02 - r20) / s;
        q_nb.x = (r01 + r10) / s;
        q_nb.y = 0.25 * s;
        q_nb.z = (r12 + r21) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
        q_nb.w = (r10 - r01) / s;
        q_nb.x = (r02 + r20) / s;
        q_nb.y = (r12 + r21) / s;
        q_nb.z = 0.25 * s;
    }
    q_nb = q_nb.normalized();

    PositionCommand cmd;
    cmd.attitude_setpoint = q_nb;
    cmd.thrust_n = thrust_n;
    cmd.velocity_setpoint = vel_sp;
    cmd.accel_setpoint = a_cmd_ned;
    return cmd;
}

} // namespace fcs
