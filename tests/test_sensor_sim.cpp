#include "fcs/sitl/sensor_sim.hpp"
#include "fcs/util/rng.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::DynamicsState;
using fcs::Quat;
using fcs::SensorSim;
using fcs::Vec3;

TEST(SensorSim, StationaryImuReadsGravity) {
    fcs::SensorParams sp;
    sp.imu_accel_sigma = 0.0; sp.imu_gyro_sigma = 0.0;
    SensorSim sim(sp, 1);
    DynamicsState s;
    s.q = Quat::identity();
    // Stationary on the ground: non-grav acc in NED = (0, 0, -g) (normal force cancels gravity).
    // Expected accel reading (specific force) in body frame = (0, 0, -g).
    const auto im = sim.imu(s, fcs::Vec3{0.0, 0.0, -9.80665});
    EXPECT_NEAR(im.accel_body.x, 0.0, 1e-6);
    EXPECT_NEAR(im.accel_body.y, 0.0, 1e-6);
    EXPECT_NEAR(im.accel_body.z, -9.80665, 1e-6);
}

TEST(SensorSim, GpsDeterministicWithSeed) {
    fcs::SensorParams sp;
    SensorSim a(sp, 42);
    SensorSim b(sp, 42);
    DynamicsState s;
    s.p = Vec3{1, 2, -3}; s.v = Vec3{0.5, 0, 0};
    auto g1 = a.gps(s);
    auto g2 = b.gps(s);
    EXPECT_DOUBLE_EQ(g1.p_ned.x, g2.p_ned.x);
    EXPECT_DOUBLE_EQ(g1.v_ned.y, g2.v_ned.y);
}

TEST(SensorSim, BaroFollowsAltitude) {
    fcs::SensorParams sp; sp.baro_sigma = 0.0; sp.baro_bias = 0.0;
    SensorSim sim(sp, 7);
    DynamicsState s; s.p = Vec3{0, 0, -12.5};
    const double alt = sim.baro(s);
    EXPECT_NEAR(alt, 12.5, 1e-6);
}

TEST(SensorSim, MagBodyUnderIdentityAttitudeEqualsNED) {
    fcs::SensorParams sp; sp.mag_sigma = 0.0;
    sp.mag_ned = Vec3{0.6, 0.0, 0.8};
    SensorSim sim(sp, 99);
    DynamicsState s; s.q = Quat::identity();
    const Vec3 mb = sim.mag(s);
    EXPECT_NEAR(mb.x, 0.6, 1e-6);
    EXPECT_NEAR(mb.y, 0.0, 1e-6);
    EXPECT_NEAR(mb.z, 0.8, 1e-6);
}

TEST(SensorSim, GyroAdditiveNoise) {
    fcs::SensorParams sp;
    sp.imu_gyro_sigma = 0.05;
    SensorSim sim(sp, 55);
    DynamicsState s; s.q = Quat::identity();
    double mean = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const auto im = sim.imu(s, Vec3::zero());
        mean += im.gyro_body.x;
    }
    mean /= 2000.0;
    EXPECT_LT(std::fabs(mean), 0.02);
}
