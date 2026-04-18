// test_util_math.cpp — tests for Vec3 and Quat utilities.
#include "fcs/util/clock.hpp"
#include "fcs/util/logger.hpp"
#include "fcs/util/quat.hpp"
#include "fcs/util/rng.hpp"
#include "fcs/util/vec3.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::Quat;
using fcs::Rng;
using fcs::Vec3;

TEST(Vec3, ConstructAndIndex) {
    Vec3 v{1.0, 2.0, 3.0};
    EXPECT_DOUBLE_EQ(v[0], 1.0);
    EXPECT_DOUBLE_EQ(v[1], 2.0);
    EXPECT_DOUBLE_EQ(v[2], 3.0);
    v[1] = 5.0;
    EXPECT_DOUBLE_EQ(v.y, 5.0);
}

TEST(Vec3, Arithmetic) {
    Vec3 a{1, 2, 3};
    Vec3 b{4, -1, 2};
    const Vec3 s = a + b;
    EXPECT_DOUBLE_EQ(s.x, 5.0);
    EXPECT_DOUBLE_EQ(s.y, 1.0);
    EXPECT_DOUBLE_EQ(s.z, 5.0);
    const Vec3 d = a - b;
    EXPECT_DOUBLE_EQ(d.x, -3.0);
    const Vec3 n = -a;
    EXPECT_DOUBLE_EQ(n.z, -3.0);
    const Vec3 k = a * 2.0;
    EXPECT_DOUBLE_EQ(k.y, 4.0);
    a += b;
    EXPECT_DOUBLE_EQ(a.x, 5.0);
}

TEST(Vec3, DotCross) {
    Vec3 a{1, 0, 0};
    Vec3 b{0, 1, 0};
    EXPECT_DOUBLE_EQ(a.dot(b), 0.0);
    const Vec3 c = a.cross(b);
    EXPECT_DOUBLE_EQ(c.x, 0.0);
    EXPECT_DOUBLE_EQ(c.y, 0.0);
    EXPECT_DOUBLE_EQ(c.z, 1.0);
}

TEST(Vec3, NormAndNormalize) {
    Vec3 v{3, 4, 0};
    EXPECT_DOUBLE_EQ(v.norm(), 5.0);
    const Vec3 n = v.normalized();
    EXPECT_NEAR(n.norm(), 1.0, 1e-9);
    Vec3 z{0, 0, 0};
    const Vec3 nz = z.normalized();
    EXPECT_DOUBLE_EQ(nz.norm(), 0.0);
}

TEST(Quat, IdentityRotation) {
    Quat q = Quat::identity();
    Vec3 v{1, 2, 3};
    const Vec3 r = q.rotate(v);
    EXPECT_DOUBLE_EQ(r.x, 1.0);
    EXPECT_DOUBLE_EQ(r.y, 2.0);
    EXPECT_DOUBLE_EQ(r.z, 3.0);
}

TEST(Quat, EulerRoundtrip) {
    const double roll = 0.1, pitch = -0.2, yaw = 0.3;
    Quat q = Quat::from_euler(roll, pitch, yaw);
    const auto e = q.to_euler();
    EXPECT_NEAR(e[0], roll, 1e-6);
    EXPECT_NEAR(e[1], pitch, 1e-6);
    EXPECT_NEAR(e[2], yaw, 1e-6);
}

TEST(Quat, HamiltonProduct) {
    Quat q1 = Quat::from_euler(0.1, 0, 0);
    Quat q2 = Quat::from_euler(0, 0.2, 0);
    Quat q = q1 * q2;
    const double n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    EXPECT_NEAR(n, 1.0, 1e-9);
}

TEST(Quat, RotateAndInvertIdentity) {
    Quat q = Quat::from_euler(0.3, -0.2, 0.4);
    Vec3 v{1, 2, 3};
    const Vec3 r = q.rotate(v);
    const Vec3 back = q.rotate_inv(r);
    EXPECT_NEAR(back.x, v.x, 1e-9);
    EXPECT_NEAR(back.y, v.y, 1e-9);
    EXPECT_NEAR(back.z, v.z, 1e-9);
}

TEST(Quat, IntegrateGyro) {
    Quat q = Quat::identity();
    // 1 rad/s about x for 1 s -> 1 rad rotation.
    for (int i = 0; i < 1000; ++i) q = q.integrate(Vec3{1.0, 0, 0}, 0.001);
    const auto e = q.to_euler();
    EXPECT_NEAR(e[0], 1.0, 1e-3);
}

TEST(Quat, FromRotvec) {
    Vec3 r{0.5, 0.0, 0.0};
    Quat q = Quat::from_rotvec(r);
    const auto e = q.to_euler();
    EXPECT_NEAR(e[0], 0.5, 1e-9);
}

TEST(Quat, SlerpEndpoints) {
    Quat a = Quat::from_euler(0, 0, 0);
    Quat b = Quat::from_euler(0, 0, 1.0);
    Quat s0 = Quat::slerp(a, b, 0.0);
    Quat s1 = Quat::slerp(a, b, 1.0);
    EXPECT_NEAR(s0.w, a.w, 1e-9);
    EXPECT_NEAR(s1.w, b.w, 1e-9);
}

TEST(Quat, SlerpMidpoint) {
    Quat a = Quat::from_euler(0, 0, 0);
    Quat b = Quat::from_euler(0, 0, 1.0);
    Quat mid = Quat::slerp(a, b, 0.5);
    const auto e = mid.to_euler();
    EXPECT_NEAR(e[2], 0.5, 1e-9);
}

TEST(Rng, UniformInRange) {
    Rng rng(0xCAFE);
    for (int i = 0; i < 100; ++i) {
        const double x = rng.uniform(-1.0, 1.0);
        EXPECT_GE(x, -1.0);
        EXPECT_LE(x, 1.0);
    }
}

TEST(Rng, NormalStatistics) {
    Rng rng(0xFEED);
    double sum = 0.0, sum2 = 0.0;
    const int N = 10000;
    for (int i = 0; i < N; ++i) {
        const double x = rng.normal(1.0);
        sum += x;
        sum2 += x * x;
    }
    const double mean = sum / N;
    const double var = sum2 / N - mean * mean;
    EXPECT_NEAR(mean, 0.0, 0.05);
    EXPECT_NEAR(std::sqrt(var), 1.0, 0.05);
}

TEST(Rng, Deterministic) {
    Rng a(0xB00B);
    Rng b(0xB00B);
    for (int i = 0; i < 50; ++i) EXPECT_DOUBLE_EQ(a.normal(1.0), b.normal(1.0));
}

TEST(Clock, SteadyClockNonNegative) {
    fcs::SteadyClock c;
    const double t0 = c.now_s();
    EXPECT_GE(t0, 0.0);
}

TEST(Clock, FakeClockAdvances) {
    fcs::FakeClock c(0.0);
    EXPECT_DOUBLE_EQ(c.now_s(), 0.0);
    c.advance(0.5);
    EXPECT_DOUBLE_EQ(c.now_s(), 0.5);
    c.advance(1.0);
    EXPECT_DOUBLE_EQ(c.now_s(), 1.5);
    c.set(100.0);
    EXPECT_DOUBLE_EQ(c.now_s(), 100.0);
}

TEST(Logger, LevelGating) {
    auto& L = fcs::Logger::instance();
    L.set_level(fcs::LogLevel::Warn);
    EXPECT_EQ(L.level(), fcs::LogLevel::Warn);
    L.set_level(fcs::LogLevel::Info);
    EXPECT_EQ(L.level(), fcs::LogLevel::Info);
}
