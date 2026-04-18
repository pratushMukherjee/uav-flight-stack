// motor_model.hpp — first-order thrust lag per motor.
// Input: commanded thrust (N). Output: instantaneous thrust with
// dT/dt = (T_cmd - T) / tau.
#pragma once

#include <array>

namespace fcs {

struct MotorParams {
    double tau_s{0.03};   // first-order time constant
    double f_min{0.0};
    double f_max{15.0};
};

class MotorModel {
public:
    MotorModel();
    explicit MotorModel(const MotorParams& p);

    void set_params(const MotorParams& p);
    void reset(double f0 = 0.0);

    // Step integration. dt (s).
    std::array<double, 4> step(const std::array<double, 4>& cmd_n, double dt);

    const std::array<double, 4>& thrusts() const { return f_; }

private:
    MotorParams p_;
    std::array<double, 4> f_{};
};

} // namespace fcs
