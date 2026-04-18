// test_motor_model.cpp — first-order thrust lag.
#include "fcs/sitl/motor_model.hpp"

#include <gtest/gtest.h>
#include <array>

using fcs::MotorModel;
using fcs::MotorParams;

TEST(MotorModel, ResetAtZero) {
    MotorModel m;
    m.reset(0.0);
    for (const auto f : m.thrusts()) EXPECT_DOUBLE_EQ(f, 0.0);
}

TEST(MotorModel, TracksCommandEventually) {
    MotorParams p; p.tau_s = 0.05;
    MotorModel m(p);
    std::array<double, 4> cmd{5.0, 5.0, 5.0, 5.0};
    for (int i = 0; i < 1000; ++i) m.step(cmd, 0.002);
    for (const auto f : m.thrusts()) EXPECT_NEAR(f, 5.0, 0.01);
}

TEST(MotorModel, Saturates) {
    MotorParams p; p.f_max = 10.0;
    MotorModel m(p);
    std::array<double, 4> cmd{100.0, 100.0, 100.0, 100.0};
    for (int i = 0; i < 1000; ++i) m.step(cmd, 0.002);
    for (const auto f : m.thrusts()) EXPECT_NEAR(f, 10.0, 1e-6);
}

TEST(MotorModel, Monotonic) {
    MotorModel m;
    m.reset(0.0);
    std::array<double, 4> cmd{3.0, 3.0, 3.0, 3.0};
    double prev = 0.0;
    for (int i = 0; i < 50; ++i) {
        m.step(cmd, 0.002);
        EXPECT_GE(m.thrusts()[0], prev - 1e-9);
        prev = m.thrusts()[0];
    }
}
