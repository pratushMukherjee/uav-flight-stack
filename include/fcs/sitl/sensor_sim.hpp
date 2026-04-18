// sensor_sim.hpp — noisy IMU + GPS + baro + magnetometer from truth state.
#pragma once

#include "fcs/sitl/dynamics.hpp"
#include "fcs/util/quat.hpp"
#include "fcs/util/rng.hpp"
#include "fcs/util/vec3.hpp"

namespace fcs {

struct SensorParams {
    double imu_accel_sigma{0.05};   // m/s^2
    double imu_gyro_sigma{0.005};   // rad/s
    Vec3 imu_accel_bias{Vec3::zero()};
    Vec3 imu_gyro_bias{Vec3::zero()};

    double gps_pos_xy_sigma{0.3};   // m
    double gps_pos_z_sigma{0.5};
    double gps_vel_sigma{0.1};      // m/s

    double baro_sigma{0.1};         // m
    double baro_bias{0.0};

    double mag_sigma{0.01};         // unitless (on normalized field)

    // Reference magnetic field in NED (unit vector or any nonzero). Default N-down-ish.
    Vec3 mag_ned{0.6, 0.0, 0.8};

    double g_mps2{9.80665};
};

struct ImuSample {
    Vec3 accel_body{Vec3::zero()}; // specific force (m/s^2): a_true_body - g_body
    Vec3 gyro_body{Vec3::zero()};
};

struct GpsSample {
    Vec3 p_ned{Vec3::zero()};
    Vec3 v_ned{Vec3::zero()};
};

class SensorSim {
public:
    SensorSim();
    explicit SensorSim(const SensorParams& p, std::uint64_t seed = 0xBEEFULL);

    void set_params(const SensorParams& p) { p_ = p; }
    const SensorParams& params() const { return p_; }

    // Sample sensors from true dynamics state + last accel (NED).
    ImuSample imu(const DynamicsState& s, const Vec3& accel_ned_nongrav);
    GpsSample gps(const DynamicsState& s);
    double baro(const DynamicsState& s);
    Vec3 mag(const DynamicsState& s);

    Rng& rng() { return rng_; }

private:
    SensorParams p_;
    Rng rng_;
};

} // namespace fcs
