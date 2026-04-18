#include "fcs/mixer/quad_x_mixer.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::MixerParams;
using fcs::QuadXMixer;
using fcs::Wrench;

TEST(Mixer, HoverAllocatesEqualThrust) {
    MixerParams p; p.arm_length_m = 0.25; p.k_torque = 0.016;
    p.f_min = 0.0; p.f_max = 15.0;
    QuadXMixer m(p);
    Wrench w;
    w.thrust_n = 15.0; // 4 * 3.75
    const auto f = m.allocate(w);
    for (double fi : f) EXPECT_NEAR(fi, 3.75, 1e-6);
}

TEST(Mixer, PureRollAsymmetry) {
    MixerParams p; p.arm_length_m = 0.25; p.k_torque = 0.016;
    p.f_min = 0.0; p.f_max = 15.0;
    QuadXMixer m(p);
    Wrench w; w.thrust_n = 15.0; w.moment_x_nm = 0.2;
    const auto f = m.allocate(w);
    // +Mx = roll right; motors on +y side (m1 FR sy=+1 and m4 RR sy=+1) should increase thrust;
    // motors on -y (m2 RL sy=-1, m3 FL sy=-1) should decrease.
    const double avg_py = 0.5 * (f[0] + f[3]);
    const double avg_ny = 0.5 * (f[1] + f[2]);
    EXPECT_GT(avg_py, avg_ny);
    double sum = 0.0; for (double fi : f) sum += fi;
    EXPECT_NEAR(sum, 15.0, 1e-6);
}

TEST(Mixer, PurePitchAsymmetry) {
    MixerParams p; p.arm_length_m = 0.25; p.k_torque = 0.016;
    QuadXMixer m(p);
    Wrench w; w.thrust_n = 15.0; w.moment_y_nm = 0.2;
    const auto f = m.allocate(w);
    // +My = nose up: front (sx=+1: m1, m3) should have less thrust.
    const double front = 0.5 * (f[0] + f[2]);
    const double rear  = 0.5 * (f[1] + f[3]);
    EXPECT_LT(front, rear);
}

TEST(Mixer, YawTorqueSigns) {
    MixerParams p; p.arm_length_m = 0.25; p.k_torque = 0.016;
    QuadXMixer m(p);
    Wrench w; w.thrust_n = 15.0; w.moment_z_nm = 0.1;
    const auto f = m.allocate(w);
    // +Mz = CCW reaction means CCW rotors spin FASTER (m1, m2 sz=+1).
    const double ccw = 0.5 * (f[0] + f[1]);
    const double cw  = 0.5 * (f[2] + f[3]);
    EXPECT_GT(ccw, cw);
}

TEST(Mixer, SaturationPreservesTotalThrust) {
    MixerParams p; p.arm_length_m = 0.25; p.k_torque = 0.016;
    p.f_min = 0.0; p.f_max = 10.0;
    QuadXMixer m(p);
    Wrench w; w.thrust_n = 20.0; w.moment_x_nm = 5.0; // demand extreme roll
    const auto f = m.allocate(w);
    // After clamping, total should still approximate 20 N (moments scaled down first).
    double sum = 0.0; for (double fi : f) sum += fi;
    EXPECT_NEAR(sum, 20.0, 1.0);
    for (double fi : f) {
        EXPECT_GE(fi, 0.0);
        EXPECT_LE(fi, 10.0 + 1e-6);
    }
}

TEST(Mixer, PwmMapping) {
    MixerParams p; p.f_min = 0.0; p.f_max = 10.0;
    QuadXMixer m(p);
    std::array<double, 4> f{0.0, 5.0, 10.0, 2.5};
    const auto pwm = m.to_pwm(f);
    EXPECT_NEAR(pwm[0], 0.0, 1e-9);
    EXPECT_NEAR(pwm[1], 0.5, 1e-9);
    EXPECT_NEAR(pwm[2], 1.0, 1e-9);
    EXPECT_NEAR(pwm[3], 0.25, 1e-9);
}
