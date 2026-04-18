#include "fcs/mixer/quad_x_mixer.hpp"

#include <algorithm>
#include <cmath>

namespace fcs {

QuadXMixer::QuadXMixer() = default;

QuadXMixer::QuadXMixer(const MixerParams& p) : p_(p) {}

void QuadXMixer::set_params(const MixerParams& p) { p_ = p; }

namespace {

// Allocation rows (motor -> coefficients [T_coeff, Mx_coeff, My_coeff, Mz_coeff])
// with l = arm_length, k = k_torque.
// For quad-X we use l_eff = l * sqrt(2)/2 so that moment arm in both body-x and body-y is l_eff.
//
// Using f_i thrust contribution:
//   T = sum(f_i)
//   Mx = l_eff * (f1 - f2 + f4 - f3)   -- roll (+Mx rolls right)
//   My = l_eff * (f1 - f2 - f4 + f3)   -- pitch (wait, with our sign convention)
//
// Cleaner: pre-compute each motor's (sx, sy, sz) with sx in {+1,-1} for +x arm,
// sy in {+1,-1} for +y arm, sz in {+1,-1} for CCW/CW.
//
//   m1 FR: sx=+1, sy=+1, sz=+1 (CCW)
//   m2 RL: sx=-1, sy=-1, sz=+1 (CCW)
//   m3 FL: sx=+1, sy=-1, sz=-1 (CW)
//   m4 RR: sx=-1, sy=+1, sz=-1 (CW)
//
// Contributions:
//   T  contribution: +1 for each motor
//   Mx contribution: +sy (rotor at +y arm pushes roll to +x = positive roll)
//   My contribution: -sx (rotor at +x arm gives pitch-down when thrust; define +pitch as nose-up)
//   Mz contribution: sz * k (CCW rotor -> reaction torque in +z body)
struct MotorGeom { double sx, sy, sz; };
constexpr MotorGeom k_motors[4] = {
    { +1.0, +1.0, +1.0 }, // m1 FR CCW
    { -1.0, -1.0, +1.0 }, // m2 RL CCW
    { +1.0, -1.0, -1.0 }, // m3 FL CW
    { -1.0, +1.0, -1.0 }, // m4 RR CW
};

// Build one row of the 4x4 mixer matrix M s.t.  M * f = [T, Mx, My, Mz]^T.
// Then f = M^-1 * [T, Mx, My, Mz]. For this symmetric configuration M^-1 has a nice closed form.
//
// Each motor i:
//   row T:  1
//   row Mx: l_eff * sy_i
//   row My: -l_eff * sx_i   (so +My = nose up = front motors lower)
//   row Mz: k * sz_i
//
// The inverse maps each output demand to 1/4 of the total divided by per-motor lever arm.
//   f_i = 0.25*T + (0.25/l_eff) * sy_i * Mx + (0.25/l_eff) * (-sx_i) * My + (0.25/k) * sz_i * Mz
//
// We use that form directly.

std::array<double, 4> allocate_raw(const Wrench& w, double l_eff, double k) {
    std::array<double, 4> f{};
    const double T = w.thrust_n;
    const double Mx = w.moment_x_nm;
    const double My = w.moment_y_nm;
    const double Mz = w.moment_z_nm;
    for (int i = 0; i < 4; ++i) {
        const MotorGeom& g = k_motors[i];
        f[static_cast<std::size_t>(i)] =
            0.25 * T
          + 0.25 * g.sy * (Mx / l_eff)
          + 0.25 * (-g.sx) * (My / l_eff)
          + 0.25 * g.sz * (Mz / k);
    }
    return f;
}

} // namespace

std::array<double, 4> QuadXMixer::allocate(const Wrench& w_in) const {
    const double l_eff = p_.arm_length_m; // treat arm as effective moment arm along x and y
    const double k = (p_.k_torque > 1.0e-9) ? p_.k_torque : 1.0e-9;

    // First attempt.
    Wrench w = w_in;
    auto f = allocate_raw(w, l_eff, k);

    // If any motor is outside [f_min, f_max], scale moments (preserve total thrust).
    auto compute_excess = [&](const std::array<double, 4>& fcur) {
        double max_over = 0.0;
        double max_under = 0.0;
        for (double fi : fcur) {
            max_over = std::max(max_over, fi - p_.f_max);
            max_under = std::max(max_under, p_.f_min - fi);
        }
        return std::max(max_over, max_under);
    };

    // Iterative moment scaling: shrink Mx, My, Mz until constraints satisfied (bounded iterations).
    double scale = 1.0;
    for (int iter = 0; iter < 16 && compute_excess(f) > 1.0e-9; ++iter) {
        scale *= 0.75;
        w.moment_x_nm = w_in.moment_x_nm * scale;
        w.moment_y_nm = w_in.moment_y_nm * scale;
        w.moment_z_nm = w_in.moment_z_nm * scale;
        f = allocate_raw(w, l_eff, k);
    }

    // Final hard clamp (should only affect negligible residuals).
    for (double& fi : f) {
        fi = std::clamp(fi, p_.f_min, p_.f_max);
    }
    return f;
}

std::array<double, 4> QuadXMixer::to_pwm(const std::array<double, 4>& f) const {
    std::array<double, 4> pwm{};
    const double span = std::max(p_.f_max - p_.f_min, 1.0e-9);
    for (std::size_t i = 0; i < 4; ++i) {
        pwm[i] = std::clamp((f[i] - p_.f_min) / span, 0.0, 1.0);
    }
    return pwm;
}

} // namespace fcs
