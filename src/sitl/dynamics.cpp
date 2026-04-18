#include "fcs/sitl/dynamics.hpp"

#include <cmath>

namespace fcs {

namespace {

constexpr double k_motors_sx[4] = { +1.0, -1.0, +1.0, -1.0 };
constexpr double k_motors_sy[4] = { +1.0, -1.0, -1.0, +1.0 };
constexpr double k_motors_sz[4] = { +1.0, +1.0, -1.0, -1.0 };

// Sum motor contributions into body force and moment.
void motors_to_body_wrench(const std::array<double, 4>& f_n, const MixerParams& mp,
                           Vec3& F_body, Vec3& M_body) {
    double total_thrust = 0.0;
    double Mx = 0.0, My = 0.0, Mz = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double fi = f_n[static_cast<std::size_t>(i)];
        total_thrust += fi;
        // Geometry: same layout as mixer (m1 FR CCW, m2 RL CCW, m3 FL CW, m4 RR CW)
        // Moment arms: +y lever contributes +Mx, +x lever contributes -My (nose-up = +My).
        Mx += mp.arm_length_m * k_motors_sy[i] * fi;
        My += mp.arm_length_m * (-k_motors_sx[i]) * fi;
        Mz += mp.k_torque * k_motors_sz[i] * fi;
    }
    // Rotor thrust pushes the vehicle along body -z.
    F_body = Vec3{0.0, 0.0, -total_thrust};
    M_body = Vec3{Mx, My, Mz};
}

} // namespace

Dynamics::Dynamics() = default;

Dynamics::Dynamics(const DynamicsParams& p) : p_(p) {}

void Dynamics::forces_and_moments(const DynamicsState& s,
                                  const std::array<double, 4>& f_n,
                                  const Aero& aero,
                                  const ExternalDisturbance& dist,
                                  Vec3& F_body_out, Vec3& M_body_out) const {
    Vec3 F_body, M_body;
    motors_to_body_wrench(f_n, p_.mixer, F_body, M_body);

    // Ground-effect thrust boost — amplifies the -z body force magnitude at low altitude.
    const double alt = -s.p.z; // NED -> altitude above ground plane
    const double ge = aero.ground_effect_multiplier(alt);
    F_body.z *= ge;

    // Airflow relative to vehicle (in body frame): wind in NED rotated into body.
    const Vec3 v_rel_ned = s.v - dist.wind_ned;
    const Vec3 v_rel_body = s.q.rotate_inv(v_rel_ned);
    const Vec3 drag_body = aero.drag_force_body(v_rel_body);
    F_body = F_body + drag_body + dist.force_body;

    // Rate damping moment.
    const Vec3 damp{-p_.c_rate_damp * s.w.x,
                    -p_.c_rate_damp * s.w.y,
                    -p_.c_rate_damp * s.w.z};
    M_body = M_body + damp + dist.moment_body;

    F_body_out = F_body;
    M_body_out = M_body;
}

DynamicsState Dynamics::derivative(const DynamicsState& s,
                                   const std::array<double, 4>& f_n,
                                   const Aero& aero,
                                   const ExternalDisturbance& dist) const {
    Vec3 F_body, M_body;
    forces_and_moments(s, f_n, aero, dist, F_body, M_body);

    // Translational: F_ned = q * F_body; a_ned = F_ned / m + g_ned
    const Vec3 F_ned = s.q.rotate(F_body);
    const Vec3 g_ned{0.0, 0.0, p_.g_mps2};
    const Vec3 a_ned = F_ned * (1.0 / p_.mass_kg) + g_ned;

    // Rotational: I w_dot = M - w x (I w)
    const Vec3 Iw{p_.Ixx * s.w.x, p_.Iyy * s.w.y, p_.Izz * s.w.z};
    const Vec3 gyroTerm = s.w.cross(Iw);
    const Vec3 w_dot{
        (M_body.x - gyroTerm.x) / p_.Ixx,
        (M_body.y - gyroTerm.y) / p_.Iyy,
        (M_body.z - gyroTerm.z) / p_.Izz
    };

    // q_dot = 0.5 * q * [0, w]. We'll not represent dq symbolically; instead RK4 will
    // integrate orientation via exponential of the average angular velocity at the outer step.
    // For the derivative, store angular velocity directly in s_.w contribution.
    DynamicsState d;
    d.p = s.v;
    d.v = a_ned;
    d.q = Quat{0.0, 0.5 * s.w.x, 0.5 * s.w.y, 0.5 * s.w.z}; // used as q_dot = 0.5 * omega_quat * q
    d.w = w_dot;
    return d;
}

static Quat apply_quat_derivative(const Quat& q, const Quat& qdot_omega, double h) {
    // Here qdot_omega = (0, 0.5*w). q_dot = qdot_omega * q (left product with omega-quat).
    // Euler step: q' = q + h * q_dot.
    Quat q_dot{
        qdot_omega.w * q.w - qdot_omega.x * q.x - qdot_omega.y * q.y - qdot_omega.z * q.z,
        qdot_omega.w * q.x + qdot_omega.x * q.w + qdot_omega.y * q.z - qdot_omega.z * q.y,
        qdot_omega.w * q.y - qdot_omega.x * q.z + qdot_omega.y * q.w + qdot_omega.z * q.x,
        qdot_omega.w * q.z + qdot_omega.x * q.y - qdot_omega.y * q.x + qdot_omega.z * q.w
    };
    return Quat{q.w + h * q_dot.w, q.x + h * q_dot.x, q.y + h * q_dot.y, q.z + h * q_dot.z};
}

static DynamicsState state_plus(const DynamicsState& s, const DynamicsState& k, double h) {
    DynamicsState out;
    out.p = s.p + k.p * h;
    out.v = s.v + k.v * h;
    out.q = apply_quat_derivative(s.q, k.q, h);
    out.w = s.w + k.w * h;
    return out;
}

void Dynamics::step_rk4(const std::array<double, 4>& f_n, const Aero& aero,
                        const ExternalDisturbance& dist, double dt) {
    if (dt <= 0.0) return;

    const DynamicsState k1 = derivative(s_, f_n, aero, dist);
    const DynamicsState s2 = state_plus(s_, k1, 0.5 * dt);
    const DynamicsState k2 = derivative(s2, f_n, aero, dist);
    const DynamicsState s3 = state_plus(s_, k2, 0.5 * dt);
    const DynamicsState k3 = derivative(s3, f_n, aero, dist);
    const DynamicsState s4 = state_plus(s_, k3, dt);
    const DynamicsState k4 = derivative(s4, f_n, aero, dist);

    // p, v, w are simple vector RK4 combination.
    s_.p = s_.p + (k1.p + k2.p * 2.0 + k3.p * 2.0 + k4.p) * (dt / 6.0);
    s_.v = s_.v + (k1.v + k2.v * 2.0 + k3.v * 2.0 + k4.v) * (dt / 6.0);
    s_.w = s_.w + (k1.w + k2.w * 2.0 + k3.w * 2.0 + k4.w) * (dt / 6.0);

    // For q, use averaged angular velocity -> exponential map.
    const Vec3 w_avg = (Vec3{k1.q.x, k1.q.y, k1.q.z} * 2.0
                       + Vec3{k2.q.x, k2.q.y, k2.q.z} * 4.0
                       + Vec3{k3.q.x, k3.q.y, k3.q.z} * 4.0
                       + Vec3{k4.q.x, k4.q.y, k4.q.z} * 2.0) * (1.0 / 6.0);
    // The derivative stores 0.5*omega, so avg omega = 2 * w_avg.
    const Vec3 omega_avg = w_avg * 2.0;
    s_.q = s_.q.integrate(omega_avg, dt);
    s_.q = s_.q.normalized();

    // Hard ground constraint: don't penetrate below z = 0 NED.
    if (s_.p.z > 0.0) {
        s_.p.z = 0.0;
        if (s_.v.z > 0.0) s_.v.z = 0.0;
    }
}

} // namespace fcs
