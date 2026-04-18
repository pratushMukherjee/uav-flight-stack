#include "fcs/control/pid.hpp"

namespace fcs {

Pid::Pid() = default;

Pid::Pid(const PidGains& g) : g_(g) {}

void Pid::set_gains(const PidGains& g) { g_ = g; }

void Pid::reset() {
    i_term_ = 0.0;
    prev_meas_ = 0.0;
    prev_d_out_ = 0.0;
    initialized_ = false;
}

double Pid::step(double setpoint, double measurement, double dt) {
    if (dt <= 0.0) {
        // Hold previous output if dt nonsensical
        const double p = g_.kp * (setpoint - measurement);
        const double raw = p + i_term_;
        return std::clamp(raw, g_.u_min, g_.u_max);
    }

    const double error = setpoint - measurement;

    // Derivative on measurement (negative sign because d(error)/dt = -d(meas)/dt for constant sp).
    double d_term_raw = 0.0;
    if (initialized_) {
        d_term_raw = -g_.kd * (measurement - prev_meas_) / dt;
    }

    // Optional first-order low-pass on the derivative.
    double d_term = d_term_raw;
    if (g_.d_lpf_tau > 0.0 && initialized_) {
        const double alpha = dt / (g_.d_lpf_tau + dt);
        d_term = prev_d_out_ + alpha * (d_term_raw - prev_d_out_);
    }

    // P + I + D, then saturate. Integrator is updated with back-calculation after saturation.
    const double p_term = g_.kp * error;
    const double u_unsat = p_term + i_term_ + d_term;
    const double u_sat = std::clamp(u_unsat, g_.u_min, g_.u_max);

    // Integrator update: base trapezoidal + back-calculation correction from saturation.
    const double i_base = g_.ki * error * dt;
    const double i_backcalc = g_.ka * (u_sat - u_unsat) * dt;
    i_term_ += i_base + i_backcalc;
    // Hard clamp on integrator as a safety net in addition to back-calc.
    i_term_ = std::clamp(i_term_, g_.i_min, g_.i_max);

    prev_meas_ = measurement;
    prev_d_out_ = d_term;
    initialized_ = true;

    return u_sat;
}

} // namespace fcs
