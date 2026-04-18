#include "fcs/sitl/motor_model.hpp"

#include <algorithm>

namespace fcs {

MotorModel::MotorModel() { f_.fill(0.0); }

MotorModel::MotorModel(const MotorParams& p) : p_(p) { f_.fill(0.0); }

void MotorModel::set_params(const MotorParams& p) { p_ = p; }

void MotorModel::reset(double f0) {
    for (auto& fi : f_) fi = std::clamp(f0, p_.f_min, p_.f_max);
}

std::array<double, 4> MotorModel::step(const std::array<double, 4>& cmd_n, double dt) {
    if (dt <= 0.0) return f_;
    const double tau = (p_.tau_s > 0.0) ? p_.tau_s : 1.0e-6;
    const double alpha = dt / (tau + dt); // implicit-Euler-ish weighting
    for (std::size_t i = 0; i < 4; ++i) {
        const double cmd = std::clamp(cmd_n[i], p_.f_min, p_.f_max);
        f_[i] = f_[i] + alpha * (cmd - f_[i]);
        f_[i] = std::clamp(f_[i], p_.f_min, p_.f_max);
    }
    return f_;
}

} // namespace fcs
