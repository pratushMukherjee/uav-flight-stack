#include "fcs/control/pid.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using fcs::Pid;
using fcs::PidGains;

TEST(Pid, ZeroErrorZeroOutput) {
    PidGains g;
    g.kp = 1.0; g.ki = 1.0; g.kd = 1.0;
    g.u_min = -10.0; g.u_max = 10.0;
    Pid pid(g);
    // Stationary at 1.0 with setpoint 1.0 -> expect ~0 output after a few steps.
    double u = 0.0;
    for (int i = 0; i < 100; ++i) {
        u = pid.step(1.0, 1.0, 0.01);
    }
    EXPECT_NEAR(u, 0.0, 1e-9);
    EXPECT_NEAR(pid.integrator(), 0.0, 1e-9);
}

TEST(Pid, PurePStepsToSaturation) {
    PidGains g;
    g.kp = 10.0; g.u_min = -1.0; g.u_max = 1.0;
    Pid pid(g);
    const double u = pid.step(1.0, 0.0, 0.01);
    EXPECT_DOUBLE_EQ(u, 1.0);
}

TEST(Pid, IntegratorBackCalcPreventsWindup) {
    PidGains g;
    g.kp = 0.0; g.ki = 10.0; g.ka = 5.0;
    g.u_min = -1.0; g.u_max = 1.0; g.i_max = 100.0; g.i_min = -100.0;
    Pid pid(g);
    // Drive far above saturation for a long time.
    for (int i = 0; i < 10000; ++i) {
        pid.step(1.0, 0.0, 0.01);
    }
    // Back-calc should keep integrator bounded (it won't grow unbounded).
    EXPECT_LT(pid.integrator(), 5.0);
    EXPECT_GT(pid.integrator(), 0.0);
}

TEST(Pid, DerivativeOnMeasurement) {
    PidGains g;
    g.kp = 0.0; g.ki = 0.0; g.kd = 1.0; g.d_lpf_tau = 0.0;
    g.u_min = -1.0e9; g.u_max = 1.0e9;
    Pid pid(g);
    // Constant setpoint change (step): derivative-on-error would kick,
    // derivative-on-measurement should stay ~0 because measurement didn't move.
    pid.step(0.0, 0.0, 0.01);
    const double u_step = pid.step(5.0, 0.0, 0.01);
    EXPECT_NEAR(u_step, 5.0 * 0.0, 1e-6); // P=0, D only; D sees no meas change so ~0
    // Now move measurement.
    const double u_meas_move = pid.step(5.0, 1.0, 0.01);
    // Derivative = -kd * (1.0 - 0.0)/0.01 = -100. With P=0, ki=0: u = -100.
    EXPECT_NEAR(u_meas_move, -100.0, 1e-6);
}

TEST(Pid, ResetClearsState) {
    PidGains g; g.kp = 1.0; g.ki = 1.0; g.kd = 1.0; g.u_min = -10; g.u_max = 10;
    Pid pid(g);
    for (int i = 0; i < 100; ++i) pid.step(1.0, 0.0, 0.01);
    pid.reset();
    EXPECT_DOUBLE_EQ(pid.integrator(), 0.0);
    const double u = pid.step(0.0, 0.0, 0.01);
    EXPECT_DOUBLE_EQ(u, 0.0);
}

TEST(Pid, DtZeroDoesNotCrash) {
    PidGains g; g.kp = 1.0; g.ki = 1.0; g.kd = 1.0;
    g.u_min = -10; g.u_max = 10;
    Pid pid(g);
    const double u = pid.step(1.0, 0.5, 0.0);
    EXPECT_LE(u, 10.0);
    EXPECT_GE(u, -10.0);
}

TEST(Pid, ConvergesFirstOrderPlant) {
    // Simple 1st-order plant: x_dot = -x + u
    PidGains g; g.kp = 2.0; g.ki = 0.5; g.kd = 0.1; g.ka = 1.0;
    g.u_min = -5.0; g.u_max = 5.0;
    Pid pid(g);
    double x = 0.0;
    const double dt = 0.01;
    for (int i = 0; i < 2000; ++i) {
        const double u = pid.step(1.0, x, dt);
        x = x + dt * (-x + u);
    }
    EXPECT_NEAR(x, 1.0, 0.05);
}

TEST(Pid, IntegratorClamp) {
    PidGains g; g.kp = 0.0; g.ki = 1e6; g.ka = 0.0;
    g.u_min = -1e30; g.u_max = 1e30;
    g.i_min = -10.0; g.i_max = 10.0;
    Pid pid(g);
    for (int i = 0; i < 1000; ++i) pid.step(1.0, 0.0, 0.01);
    EXPECT_LE(pid.integrator(), 10.0 + 1e-6);
    EXPECT_GE(pid.integrator(), -10.0 - 1e-6);
}

TEST(Pid, LPFSmoothsDerivative) {
    PidGains g; g.kp = 0.0; g.ki = 0.0; g.kd = 1.0; g.d_lpf_tau = 0.1;
    g.u_min = -1e9; g.u_max = 1e9;
    Pid pid(g);
    pid.step(0.0, 0.0, 0.01);
    const double u1 = pid.step(0.0, 1.0, 0.01); // impulse in measurement
    const double u2 = pid.step(0.0, 1.0, 0.01);
    // |u2| should be less than |u1| due to LPF decay.
    EXPECT_LT(std::fabs(u2), std::fabs(u1));
}
