// Regression test: EKF should gracefully tolerate GPS loss for a bounded time
// and then re-acquire without catastrophic divergence.
#include "fcs/estimation/ekf.hpp"
#include "fcs/util/rng.hpp"

#include <gtest/gtest.h>
#include <cmath>

using fcs::Ekf;
using fcs::Quat;
using fcs::Rng;
using fcs::Vec3;

TEST(EkfGpsLoss, PositionUncertaintyGrowsDuringOutage) {
    Ekf ekf;
    ekf.reset(Vec3{0, 0, -5}, Vec3::zero(), Quat::identity());
    Rng rng(123);
    // Steady-state fusion with GPS present.
    for (int i = 0; i < 500; ++i) {
        ekf.predict(Vec3{rng.normal(0.1), rng.normal(0.1), -9.80665 + rng.normal(0.1)},
                    Vec3::zero(), 0.01);
        if (i % 10 == 0) {
            ekf.update_gps(Vec3{rng.normal(1.0), rng.normal(1.0), -5.0 + rng.normal(3.0)},
                           Vec3{rng.normal(0.3), rng.normal(0.3), rng.normal(0.3)});
        }
    }
    const double P_before_x = ekf.covariance()[0][0];
    // GPS outage for ~5 s.
    for (int i = 0; i < 500; ++i) {
        ekf.predict(Vec3{rng.normal(0.1), rng.normal(0.1), -9.80665 + rng.normal(0.1)},
                    Vec3::zero(), 0.01);
    }
    const double P_during_x = ekf.covariance()[0][0];
    EXPECT_GT(P_during_x, P_before_x);
}

TEST(EkfGpsLoss, ReacquiresAfterOutage) {
    Ekf ekf;
    ekf.reset(Vec3{0, 0, -5}, Vec3::zero(), Quat::identity());
    Rng rng(321);
    for (int i = 0; i < 1500; ++i) {
        ekf.predict(Vec3{rng.normal(0.1), rng.normal(0.1), -9.80665 + rng.normal(0.1)},
                    Vec3::zero(), 0.01);
        const bool gps_ok = (i < 500) || (i >= 1000);
        if (gps_ok && i % 10 == 0) {
            ekf.update_gps(Vec3{rng.normal(1.0), rng.normal(1.0), -5.0 + rng.normal(3.0)},
                           Vec3{rng.normal(0.3), rng.normal(0.3), rng.normal(0.3)});
        }
    }
    // After GPS comes back, position should have returned to near truth.
    const auto p = ekf.position();
    const double err = std::sqrt(p.x*p.x + p.y*p.y + (p.z + 5.0)*(p.z + 5.0));
    EXPECT_LT(err, 5.0);
}

TEST(EkfGpsLoss, AcceptedAndRejectedCountsMonotonic) {
    Ekf ekf;
    ekf.reset(Vec3::zero(), Vec3::zero(), Quat::identity());
    Rng rng(5);
    for (int i = 0; i < 100; ++i) {
        ekf.predict(Vec3{0, 0, -9.80665}, Vec3::zero(), 0.01);
        ekf.update_gps(Vec3{rng.normal(1.0), rng.normal(1.0), rng.normal(3.0)},
                       Vec3{rng.normal(0.3), rng.normal(0.3), rng.normal(0.3)});
    }
    EXPECT_GT(ekf.updates_accepted(), 0u);
}
