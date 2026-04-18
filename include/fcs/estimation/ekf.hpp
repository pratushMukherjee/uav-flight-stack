// ekf.hpp — 15-state error-state EKF.
//
// Nominal state (stored outside the error covariance):
//   p_n  (3) : NED position (m)
//   v_n  (3) : NED velocity (m/s)
//   q_nb (4) : attitude quaternion body->NED
//   b_a  (3) : accel bias (body)
//   b_g  (3) : gyro bias (body)
//
// Error state (15 dim) uses a 3-vector attitude error delta_theta instead of
// delta_q, so P stays 15x15:
//   dx = [dp (3), dv (3), dtheta (3), db_a (3), db_g (3)]
//
// Prediction uses IMU (accel_body, gyro_body) as the CONTROL input
// (strapdown mechanization).
// Updates:
//   - GPS position + velocity (6-dim)
//   - Baro altitude (1-dim, on -p_n.z = altitude above reference)
//   - Magnetometer yaw (1-dim)
// Each update runs a chi^2 innovation gate (3-sigma); rejects if failing.
// Covariance update is Joseph form + symmetry enforcement.
#pragma once

#include "fcs/util/quat.hpp"
#include "fcs/util/vec3.hpp"

#include <array>

namespace fcs {

constexpr int EKF_N = 15;

struct EkfParams {
    // Process noise (continuous-time PSD, converted via dt inside predict()).
    double sigma_accel{0.5};      // m/s^2 / sqrt(Hz)  (intentionally pessimistic so GPS pulls)
    double sigma_gyro{0.02};      // rad/s / sqrt(Hz)
    double sigma_accel_bias{1.0e-4};
    double sigma_gyro_bias{1.0e-5};

    // Measurement noise.
    double sigma_gps_pos_xy{0.3};     // m
    double sigma_gps_pos_z{0.5};
    double sigma_gps_vel{0.1};
    double sigma_baro{0.1};
    double sigma_mag_yaw{0.05};       // rad

    // Gravity.
    double g_mps2{9.80665};

    // Innovation gating toggle (tests can disable).
    bool gate_updates{true};
};

// Small fixed-size matrix for the 15x15 covariance.
using Matrix15 = std::array<std::array<double, EKF_N>, EKF_N>;

class Ekf {
public:
    Ekf();
    explicit Ekf(const EkfParams& p);

    void set_params(const EkfParams& p);
    const EkfParams& params() const { return params_; }

    // Set nominal state (and reset covariance to sensible diagonal).
    void reset(const Vec3& p_ned, const Vec3& v_ned, const Quat& q_nb,
               const Vec3& ba = Vec3::zero(), const Vec3& bg = Vec3::zero());

    // IMU-driven prediction step.
    void predict(const Vec3& accel_body, const Vec3& gyro_body, double dt);

    // Measurement updates. All return true if accepted (gate passed or disabled).
    bool update_gps(const Vec3& p_meas, const Vec3& v_meas);
    bool update_baro(double alt_m);
    bool update_mag_yaw(double yaw_meas_rad);

    // State accessors.
    const Vec3& position() const { return p_; }
    const Vec3& velocity() const { return v_; }
    const Quat& attitude() const { return q_; }
    const Vec3& accel_bias() const { return ba_; }
    const Vec3& gyro_bias() const { return bg_; }
    const Matrix15& covariance() const { return P_; }

    // Diagnostics counters.
    unsigned updates_accepted() const { return accepted_; }
    unsigned updates_rejected() const { return rejected_; }

private:
    EkfParams params_;

    // Nominal state.
    Vec3 p_{Vec3::zero()};
    Vec3 v_{Vec3::zero()};
    Quat q_{Quat::identity()};
    Vec3 ba_{Vec3::zero()};
    Vec3 bg_{Vec3::zero()};

    // Covariance.
    Matrix15 P_{};

    unsigned accepted_{0};
    unsigned rejected_{0};
};

} // namespace fcs
