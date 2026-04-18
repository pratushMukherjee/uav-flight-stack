// quad_x_mixer.hpp — allocate body wrench [T, Mx, My, Mz] -> 4 motor thrusts, in quad-X layout.
//
// Motor layout (viewed top-down, X frame, +x forward):
//   m1: front-right  (+x,+y), CCW
//   m2: rear-left    (-x,-y), CCW
//   m3: front-left   (+x,-y), CW
//   m4: rear-right   (-x,+y), CW
//
// With arm length l and torque-to-thrust ratio k, each motor at thrust f_i produces:
//   Fz_body = -f_i  (rotors push upward -> body -z)
//   Mx = l * sign_y_i * f_i
//   My = l * -sign_x_i * f_i   (pitch positive: nose up -> thrust bias to rear; see impl)
//   Mz = +/- k * f_i           (CCW motors add +z torque, CW motors add -z torque)
//
// When any motor saturates, we *first* reduce the moment components (preserve total thrust
// so the craft keeps flying) and retry allocation. This is the "thrust-prioritising" policy.
#pragma once

#include <array>

namespace fcs {

struct MixerParams {
    double arm_length_m{0.25};
    double k_torque{0.016};     // yaw torque per unit thrust (Nm per N)
    double f_min{0.0};          // per-motor min thrust (N)
    double f_max{15.0};         // per-motor max thrust (N)
};

struct Wrench {
    double thrust_n{0.0};       // total body +z-down: |thrust_n| applied along body -z
    double moment_x_nm{0.0};
    double moment_y_nm{0.0};
    double moment_z_nm{0.0};
};

class QuadXMixer {
public:
    QuadXMixer();
    explicit QuadXMixer(const MixerParams& p);

    void set_params(const MixerParams& p);
    const MixerParams& params() const { return p_; }

    // Returns 4 motor thrusts in Newtons. {m1, m2, m3, m4}.
    std::array<double, 4> allocate(const Wrench& w) const;

    // Convert motor thrust (N) to normalized PWM [0,1].
    std::array<double, 4> to_pwm(const std::array<double, 4>& f) const;

private:
    MixerParams p_;
};

} // namespace fcs
