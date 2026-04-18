#include "fcs/sitl/aero.hpp"
#include "fcs/sitl/dynamics.hpp"

#include <gtest/gtest.h>
#include <array>
#include <cmath>

using fcs::Aero;
using fcs::Dynamics;
using fcs::DynamicsParams;
using fcs::DynamicsState;
using fcs::ExternalDisturbance;

TEST(Dynamics, FreeFallAccelIsG) {
    DynamicsParams p;
    p.mass_kg = 1.5;
    Dynamics d(p);
    DynamicsState s; s.p = fcs::Vec3{0, 0, -100.0};
    d.set_state(s);
    Aero aero;
    std::array<double, 4> zero_thrust{0, 0, 0, 0};
    for (int i = 0; i < 10; ++i) d.step_rk4(zero_thrust, aero, {}, 0.01);
    // After 0.1 s free fall, velocity should be about 0.98 m/s downward (NED +z).
    EXPECT_NEAR(d.state().v.z, 9.80665 * 0.1, 0.02);
}

TEST(Dynamics, HoverWithCompensatingThrust) {
    DynamicsParams p;
    p.mass_kg = 1.5;
    Dynamics d(p);
    DynamicsState s; s.p = fcs::Vec3{0, 0, -10.0};
    d.set_state(s);
    Aero aero;
    const double hover_total = p.mass_kg * 9.80665;
    std::array<double, 4> f = {hover_total / 4, hover_total / 4,
                                hover_total / 4, hover_total / 4};
    for (int i = 0; i < 200; ++i) d.step_rk4(f, aero, {}, 0.005);
    EXPECT_NEAR(-d.state().p.z, 10.0, 0.1);
    EXPECT_NEAR(d.state().v.z, 0.0, 0.1);
}

TEST(Dynamics, PureRollMomentProducesRollRate) {
    DynamicsParams p;
    Dynamics d(p);
    DynamicsState s; s.p = fcs::Vec3{0, 0, -10.0};
    d.set_state(s);
    Aero aero;
    // Unequal thrusts: more on +y side => roll right (+Mx)
    std::array<double, 4> f{4.0, 3.0, 3.0, 4.0};
    for (int i = 0; i < 20; ++i) d.step_rk4(f, aero, {}, 0.002);
    EXPECT_GT(d.state().w.x, 0.0);
}

TEST(Dynamics, GroundConstraintStopsDescent) {
    DynamicsParams p;
    Dynamics d(p);
    DynamicsState s; s.p = fcs::Vec3{0, 0, -0.05};
    s.v = fcs::Vec3{0, 0, 5.0}; // descending fast
    d.set_state(s);
    Aero aero;
    std::array<double, 4> f{0, 0, 0, 0};
    d.step_rk4(f, aero, {}, 0.02);
    EXPECT_LE(d.state().p.z, 0.0 + 1e-9);
    EXPECT_GE(d.state().v.z, 0.0 - 1e-9);
}

TEST(Dynamics, DragDissipatesVelocity) {
    DynamicsParams p;
    p.mass_kg = 1.5;
    Dynamics d(p);
    DynamicsState s;
    s.p = fcs::Vec3{0, 0, -10};
    s.v = fcs::Vec3{5.0, 0.0, 0.0}; // flying in +x
    d.set_state(s);
    Aero aero; // default drag coeff
    const double hover = p.mass_kg * 9.80665 / 4.0;
    std::array<double, 4> f{hover, hover, hover, hover};
    for (int i = 0; i < 500; ++i) d.step_rk4(f, aero, {}, 0.005);
    EXPECT_LT(d.state().v.x, 5.0);
}

TEST(Dynamics, QuatStaysUnit) {
    DynamicsParams p;
    Dynamics d(p);
    DynamicsState s; s.p = fcs::Vec3{0, 0, -5}; s.w = fcs::Vec3{2.0, -1.5, 0.5};
    d.set_state(s);
    Aero aero;
    std::array<double, 4> f{3, 3, 3, 3};
    for (int i = 0; i < 300; ++i) d.step_rk4(f, aero, {}, 0.005);
    const auto q = d.state().q;
    const double n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    EXPECT_NEAR(n, 1.0, 1e-6);
}
