#include "fcs/control/rate_controller.hpp"

namespace fcs {

namespace {
PidGains default_rate_axis() {
    PidGains g;
    g.kp = 0.08;
    g.ki = 0.02;
    g.kd = 0.002;
    g.ka = 0.3;
    g.u_min = -1.0;
    g.u_max = 1.0;
    g.i_min = -0.3;
    g.i_max = 0.3;
    g.d_lpf_tau = 0.005; // ~30 Hz cutoff
    return g;
}

RateGains default_rate_gains() {
    RateGains r;
    r.roll_rate = default_rate_axis();
    r.pitch_rate = default_rate_axis();
    r.yaw_rate = default_rate_axis();
    r.yaw_rate.kp = 0.15;
    r.yaw_rate.ki = 0.03;
    r.yaw_rate.kd = 0.0; // low-noise sufficient
    return r;
}
} // namespace

RateController::RateController() { set_gains(default_rate_gains()); }

RateController::RateController(const RateGains& g) { set_gains(g); }

void RateController::set_gains(const RateGains& g) {
    pid_p_.set_gains(g.roll_rate);
    pid_q_.set_gains(g.pitch_rate);
    pid_r_.set_gains(g.yaw_rate);
}

void RateController::reset() {
    pid_p_.reset();
    pid_q_.reset();
    pid_r_.reset();
}

Vec3 RateController::step(const Vec3& rate_sp, const Vec3& gyro, double dt) {
    Vec3 mom;
    mom.x = pid_p_.step(rate_sp.x, gyro.x, dt);
    mom.y = pid_q_.step(rate_sp.y, gyro.y, dt);
    mom.z = pid_r_.step(rate_sp.z, gyro.z, dt);
    return mom;
}

} // namespace fcs
