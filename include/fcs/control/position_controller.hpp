// position_controller.hpp — outermost loops: NED position -> velocity setpoint,
// velocity -> body thrust + attitude setpoint.
//
// Algorithm (standard geometric/acceleration mapping):
//   v_sp = kp_pos * (p_sp - p) + v_sp_ff                   (velocity loop input)
//   a_sp = kp_vel * (v_sp - v) + ki * integrator  - g * e3  (desired NED accel, incl gravity)
//   thrust_body = ||a_sp|| * m                              (scalar along body -z_body)
//   attitude_sp : align body -z with normalized -a_sp, preserving yaw_sp
#pragma once

#include "fcs/control/pid.hpp"
#include "fcs/util/quat.hpp"
#include "fcs/util/vec3.hpp"

namespace fcs {

struct PositionGains {
    double kp_pos_xy{0.5};
    double kp_pos_z{1.0};

    double kp_vel_xy{1.2};
    double ki_vel_xy{0.1};
    double kp_vel_z{2.0};
    double ki_vel_z{0.4};

    double max_tilt_rad{0.3}; // ~17 deg
    double max_vel_xy{3.0};
    double max_vel_z{2.0};

    double min_thrust_n{0.5};
    double max_thrust_n{40.0};
    double mass_kg{1.5};
    double g_mps2{9.80665};
};

struct PositionCommand {
    Quat attitude_setpoint{Quat::identity()};
    double thrust_n{0.0};
    Vec3 velocity_setpoint{Vec3::zero()};
    Vec3 accel_setpoint{Vec3::zero()};
};

class PositionController {
public:
    PositionController();
    explicit PositionController(const PositionGains& g);

    void set_gains(const PositionGains& g);
    void reset();

    // Outer-loop (position -> velocity) + mid-loop (velocity -> thrust + tilt).
    //   pos_sp       : desired NED position (m)
    //   vel_sp_ff    : feedforward NED velocity (m/s)
    //   yaw_sp       : desired yaw (rad)
    //   pos          : current NED position
    //   vel          : current NED velocity
    //   dt           : step (s)
    PositionCommand step(const Vec3& pos_sp, const Vec3& vel_sp_ff, double yaw_sp,
                         const Vec3& pos, const Vec3& vel, double dt);

private:
    PositionGains g_;
    Vec3 i_vel_{Vec3::zero()}; // integral state on velocity loop
};

} // namespace fcs
