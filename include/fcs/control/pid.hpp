// pid.hpp — generic PID with anti-windup (back-calculation) and
// derivative-on-measurement (not on error).
#pragma once

#include <algorithm>
#include <cmath>

namespace fcs {

struct PidGains {
    double kp{0.0};
    double ki{0.0};
    double kd{0.0};
    double ka{0.0};          // back-calculation anti-windup coefficient
    double u_min{-1.0e30};   // output saturation min
    double u_max{ 1.0e30};   // output saturation max
    double i_min{-1.0e30};   // integrator clamp (coarse guard in addition to back-calc)
    double i_max{ 1.0e30};
    double d_lpf_tau{0.0};   // optional first-order LPF on derivative (s), 0 disables
};

class Pid {
public:
    Pid();
    explicit Pid(const PidGains& g);

    void set_gains(const PidGains& g);
    const PidGains& gains() const { return g_; }

    // Initialize / reset. Called after gain change or state reset.
    void reset();

    // Step the controller.
    //   setpoint     : target value (rad, m, etc.)
    //   measurement  : current value
    //   dt           : sampling period (s)
    // Returns the saturated actuator command.
    double step(double setpoint, double measurement, double dt);

    // Expose integrator state for logging.
    double integrator() const { return i_term_; }

private:
    PidGains g_;
    double i_term_{0.0};
    double prev_meas_{0.0};
    double prev_d_out_{0.0};
    bool initialized_{false};
};

} // namespace fcs
