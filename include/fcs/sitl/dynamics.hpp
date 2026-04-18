// dynamics.hpp — 6-DOF quadrotor rigid-body dynamics, integrated via RK4.
// State:
//   p_n (3)  : NED position (m)
//   v_n (3)  : NED velocity (m/s)
//   q_nb (4) : attitude (body->NED)
//   w_b (3)  : body angular velocity (rad/s)
#pragma once

#include "fcs/mixer/quad_x_mixer.hpp"
#include "fcs/sitl/aero.hpp"
#include "fcs/util/quat.hpp"
#include "fcs/util/vec3.hpp"

#include <array>

namespace fcs {

struct DynamicsParams {
    double mass_kg{1.5};
    double g_mps2{9.80665};
    // Diagonal inertia (kg m^2).
    double Ixx{0.012};
    double Iyy{0.012};
    double Izz{0.022};
    // Rate damping coefficient (linear, Nm per rad/s).
    double c_rate_damp{0.003};
    MixerParams mixer; // copy; used for geometry-based moment computation
};

struct DynamicsState {
    Vec3 p{Vec3::zero()};
    Vec3 v{Vec3::zero()};
    Quat q{Quat::identity()};
    Vec3 w{Vec3::zero()};
};

// External wind in NED (m/s) and/or body-frame additional force/moment.
struct ExternalDisturbance {
    Vec3 wind_ned{Vec3::zero()};
    Vec3 force_body{Vec3::zero()};
    Vec3 moment_body{Vec3::zero()};
};

class Dynamics {
public:
    Dynamics();
    explicit Dynamics(const DynamicsParams& p);

    void set_params(const DynamicsParams& p) { p_ = p; }
    const DynamicsParams& params() const { return p_; }

    void set_state(const DynamicsState& s) { s_ = s; }
    const DynamicsState& state() const { return s_; }

    // Step 6-DOF with RK4 at dt. Motor thrusts in Newtons.
    // `aero` supplies drag/ground-effect.
    void step_rk4(const std::array<double, 4>& motor_thrusts_n, const Aero& aero,
                  const ExternalDisturbance& dist, double dt);

private:
    DynamicsParams p_;
    DynamicsState s_;

    // State derivative.
    DynamicsState derivative(const DynamicsState& s,
                             const std::array<double, 4>& motor_thrusts_n,
                             const Aero& aero,
                             const ExternalDisturbance& dist) const;

    // Helper: body force/moment from motor thrusts.
    void forces_and_moments(const DynamicsState& s,
                            const std::array<double, 4>& motor_thrusts_n,
                            const Aero& aero,
                            const ExternalDisturbance& dist,
                            Vec3& F_body_out, Vec3& M_body_out) const;
};

} // namespace fcs
