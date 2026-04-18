#include "fcs/estimation/ekf.hpp"
#include "fcs/util/rng.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::Ekf;
using fcs::Quat;
using fcs::Rng;
using fcs::Vec3;

TEST(Ekf, InitialStateMatchesReset) {
    Ekf ekf;
    ekf.reset(Vec3{1, 2, -3}, Vec3{0.1, 0.0, 0.0}, Quat::identity());
    EXPECT_DOUBLE_EQ(ekf.position().x, 1.0);
    EXPECT_DOUBLE_EQ(ekf.position().y, 2.0);
    EXPECT_DOUBLE_EQ(ekf.position().z, -3.0);
    EXPECT_DOUBLE_EQ(ekf.velocity().x, 0.1);
}

TEST(Ekf, PredictStationaryKeepsPositionStable) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    // Stationary IMU: accel = -g in body-z (specific force = -g_body)
    // With our accel convention specific force = a_true - g_body. At rest, a_true=0,
    // g_body ~ (0,0,g). So specific force = -(0,0,g) = (0,0,-g).
    const Vec3 a_meas{0.0, 0.0, -9.80665};
    const Vec3 w_meas{0.0, 0.0, 0.0};
    for (int i = 0; i < 1000; ++i) ekf.predict(a_meas, w_meas, 0.01);
    // In our EKF prediction, we do v_new = v + (R*(a_meas) + g)*dt, so with a_meas = -g,
    // a_ned = (0,0,-g) + (0,0,g) = 0 -> stationary. Good.
    EXPECT_NEAR(ekf.velocity().norm(), 0.0, 1e-6);
    EXPECT_NEAR(ekf.position().norm(), 0.0, 1e-6);
}

TEST(Ekf, GpsUpdatePullsTowardMeasurement) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    // Run a few predict steps to inflate covariance.
    const Vec3 a{0, 0, -9.80665};
    const Vec3 w{0, 0, 0};
    for (int i = 0; i < 100; ++i) ekf.predict(a, w, 0.01);
    // Update with GPS at (1, 0, 0).
    EXPECT_TRUE(ekf.update_gps(Vec3{1, 0, 0}, Vec3::zero()));
    EXPECT_GT(ekf.position().x, 0.0);
    EXPECT_LT(ekf.position().x, 1.0 + 1e-6);
}

TEST(Ekf, BaroUpdatePullsAltitude) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    for (int i = 0; i < 50; ++i) {
        ekf.predict(Vec3{0, 0, -9.80665}, Vec3::zero(), 0.01);
    }
    // Small altitude step so the innovation gate passes (initial P_zz ~1 m^2).
    EXPECT_TRUE(ekf.update_baro(1.0));
    // NED z should move toward -1.
    EXPECT_LT(ekf.position().z, 0.0);
}

TEST(Ekf, InnovationGateRejectsOutlier) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    // Shrink covariance so measurement looks like a clear outlier.
    // We only have reset; run a short predict to keep P small.
    ekf.predict(Vec3{0, 0, -9.80665}, Vec3::zero(), 0.01);
    // Huge GPS value -> should be rejected by gating.
    const bool ok = ekf.update_gps(Vec3{1000, 1000, 1000}, Vec3::zero());
    EXPECT_FALSE(ok);
    EXPECT_GE(ekf.updates_rejected(), 1u);
}

TEST(Ekf, CovarianceStaysSymmetric) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    Rng rng(7);
    for (int i = 0; i < 1000; ++i) {
        const Vec3 a{rng.normal(0.2), rng.normal(0.2), -9.80665 + rng.normal(0.2)};
        const Vec3 w{rng.normal(0.01), rng.normal(0.01), rng.normal(0.01)};
        ekf.predict(a, w, 0.01);
        if (i % 10 == 0) {
            ekf.update_gps(Vec3{rng.normal(1.0), rng.normal(1.0), rng.normal(3.0)},
                           Vec3{rng.normal(0.3), rng.normal(0.3), rng.normal(0.3)});
        }
    }
    const auto& P = ekf.covariance();
    for (int i = 0; i < 15; ++i) {
        for (int j = i + 1; j < 15; ++j) {
            EXPECT_NEAR(P[i][j], P[j][i], 1.0e-10)
                << "asymmetry at (" << i << "," << j << ")";
        }
    }
    // Diagonal non-negative.
    for (int i = 0; i < 15; ++i) EXPECT_GE(P[i][i], -1.0e-9);
}

TEST(Ekf, HoverCsvRegression) {
    // Synthesize a simple hover: position (0,0,-2), zero velocity.
    Ekf ekf;
    // Disable gating for this stress test (noise magnitudes exceed the nominal 3σ gate).
    fcs::EkfParams par = ekf.params();
    par.gate_updates = false;
    ekf.set_params(par);
    ekf.reset(Vec3{0, 0, -2}, Vec3::zero(), Quat::identity());
    Rng rng(42);
    for (int i = 0; i < 3000; ++i) {
        const Vec3 a_meas{rng.normal(0.2), rng.normal(0.2), -9.80665 + rng.normal(0.2)};
        const Vec3 w_meas{rng.normal(0.01), rng.normal(0.01), rng.normal(0.01)};
        ekf.predict(a_meas, w_meas, 0.01);
        if (i % 10 == 0) {
            ekf.update_gps(Vec3{rng.normal(1.0), rng.normal(1.0), -2.0 + rng.normal(3.0)},
                           Vec3{rng.normal(0.3), rng.normal(0.3), rng.normal(0.3)});
        }
        if (i % 5 == 0) ekf.update_baro(2.0 + rng.normal(0.5));
        if (i % 5 == 0) ekf.update_mag_yaw(rng.normal(0.08));
    }
    // RMS position error after filter has absorbed measurements.
    const auto& p = ekf.position();
    const double err = std::sqrt(p.x*p.x + p.y*p.y + (p.z + 2.0)*(p.z + 2.0));
    EXPECT_LT(err, 4.0);
}
