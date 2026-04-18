// test_cascaded.cpp — tests for rate, attitude, and position controllers.
#include "fcs/control/attitude_controller.hpp"
#include "fcs/control/position_controller.hpp"
#include "fcs/control/rate_controller.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::AttitudeController;
using fcs::AttitudeGains;
using fcs::PositionCommand;
using fcs::PositionController;
using fcs::PositionGains;
using fcs::Quat;
using fcs::RateController;
using fcs::Vec3;

TEST(RateController, ZeroErrorZeroOutput) {
    RateController rc;
    const auto m = rc.step(Vec3{0, 0, 0}, Vec3{0, 0, 0}, 0.002);
    EXPECT_NEAR(m.x, 0.0, 1e-9);
    EXPECT_NEAR(m.y, 0.0, 1e-9);
    EXPECT_NEAR(m.z, 0.0, 1e-9);
}

TEST(RateController, RollRateError) {
    RateController rc;
    const auto m = rc.step(Vec3{1.0, 0, 0}, Vec3{0, 0, 0}, 0.002);
    EXPECT_GT(m.x, 0.0);
    EXPECT_NEAR(m.y, 0.0, 1e-3);
}

TEST(RateController, YawRateError) {
    RateController rc;
    const auto m = rc.step(Vec3{0, 0, 1.0}, Vec3{0, 0, 0}, 0.002);
    EXPECT_GT(m.z, 0.0);
}

TEST(RateController, ResetClears) {
    RateController rc;
    for (int i = 0; i < 100; ++i) rc.step(Vec3{2, 0, 0}, Vec3::zero(), 0.002);
    rc.reset();
    const auto m = rc.step(Vec3{0, 0, 0}, Vec3{0, 0, 0}, 0.002);
    EXPECT_NEAR(m.x, 0.0, 1e-9);
}

TEST(AttitudeController, ZeroErrorZeroRate) {
    AttitudeController ac;
    Quat q = Quat::from_euler(0.1, -0.1, 0.2);
    const Vec3 rsp = ac.compute_rate_setpoint(q, q);
    EXPECT_NEAR(rsp.x, 0.0, 1e-9);
    EXPECT_NEAR(rsp.y, 0.0, 1e-9);
    EXPECT_NEAR(rsp.z, 0.0, 1e-9);
}

TEST(AttitudeController, RollError) {
    AttitudeController ac;
    Quat q = Quat::identity();
    Quat q_sp = Quat::from_euler(0.1, 0, 0);
    const Vec3 rsp = ac.compute_rate_setpoint(q_sp, q);
    EXPECT_GT(rsp.x, 0.0);
}

TEST(AttitudeController, MaxRateClamp) {
    AttitudeGains g;
    g.max_rate_roll = 0.5;
    AttitudeController ac(g);
    Quat q = Quat::identity();
    Quat q_sp = Quat::from_euler(3.0, 0, 0); // huge
    const Vec3 rsp = ac.compute_rate_setpoint(q_sp, q);
    EXPECT_LE(std::fabs(rsp.x), 0.5 + 1e-9);
}

TEST(PositionController, HoverZeroError) {
    PositionController pc;
    const PositionCommand cmd = pc.step(Vec3{0, 0, -3}, Vec3::zero(), 0.0,
                                        Vec3{0, 0, -3}, Vec3::zero(), 0.02);
    EXPECT_NEAR(cmd.thrust_n, 1.5 * 9.80665, 0.01);
}

TEST(PositionController, DescendingPosError) {
    PositionController pc;
    // Vehicle is below its target altitude (pos.z = -2, sp.z = -3, so alt below setpoint).
    const PositionCommand cmd = pc.step(Vec3{0, 0, -3}, Vec3::zero(), 0.0,
                                        Vec3{0, 0, -2}, Vec3::zero(), 0.02);
    EXPECT_GT(cmd.thrust_n, 1.5 * 9.80665); // command more thrust to climb
}

TEST(PositionController, TiltsForXOffset) {
    PositionController pc;
    const PositionCommand cmd = pc.step(Vec3{0, 0, -3}, Vec3::zero(), 0.0,
                                        Vec3{1.0, 0, -3}, Vec3::zero(), 0.02);
    // Error: pos_sp.x - pos.x = -1, so vehicle must accelerate in -x to correct.
    // That requires body -z axis to tilt toward -x -> roll/pitch non-trivial.
    const auto e = cmd.attitude_setpoint.to_euler();
    EXPECT_GT(std::fabs(e[0]) + std::fabs(e[1]), 0.0);
}

TEST(PositionController, ResetClearsIntegrator) {
    PositionController pc;
    for (int i = 0; i < 100; ++i) {
        pc.step(Vec3{0, 0, -5}, Vec3::zero(), 0.0, Vec3{0, 0, -3}, Vec3::zero(), 0.02);
    }
    pc.reset();
    const PositionCommand cmd = pc.step(Vec3{0, 0, -3}, Vec3::zero(), 0.0,
                                        Vec3{0, 0, -3}, Vec3::zero(), 0.02);
    EXPECT_NEAR(cmd.thrust_n, 1.5 * 9.80665, 0.1);
}
