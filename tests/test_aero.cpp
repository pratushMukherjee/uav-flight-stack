// test_aero.cpp — drag + ground-effect unit tests.
#include "fcs/sitl/aero.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::Aero;
using fcs::AeroParams;
using fcs::Vec3;

TEST(Aero, DragOpposesVelocity) {
    Aero a;
    const Vec3 f = a.drag_force_body(Vec3{5.0, -2.0, 1.0});
    EXPECT_LT(f.x, 0.0);
    EXPECT_GT(f.y, 0.0);
    EXPECT_LT(f.z, 0.0);
}

TEST(Aero, ZeroVelocityZeroDrag) {
    Aero a;
    const Vec3 f = a.drag_force_body(Vec3::zero());
    EXPECT_DOUBLE_EQ(f.x, 0.0);
    EXPECT_DOUBLE_EQ(f.y, 0.0);
    EXPECT_DOUBLE_EQ(f.z, 0.0);
}

TEST(Aero, GroundEffectAtGround) {
    Aero a;
    const double mul = a.ground_effect_multiplier(0.0);
    EXPECT_GT(mul, 1.0);
}

TEST(Aero, GroundEffectFarAway) {
    Aero a;
    const double mul = a.ground_effect_multiplier(10.0);
    EXPECT_DOUBLE_EQ(mul, 1.0);
}

TEST(Aero, GroundEffectHalfHeight) {
    AeroParams p; p.ground_effect_h = 1.0; p.ground_effect_k = 0.2;
    Aero a(p);
    const double mul = a.ground_effect_multiplier(0.5);
    EXPECT_NEAR(mul, 1.1, 1e-9);
}
