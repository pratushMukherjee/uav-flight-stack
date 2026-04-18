// complementary_filter.hpp — quaternion-form complementary filter.
// Integrate gyro first-order, then SLERP toward (accel-derived pitch/roll) and
// (mag-derived yaw) with small alphas.
#pragma once

#include "fcs/util/quat.hpp"
#include "fcs/util/vec3.hpp"

namespace fcs {

struct CompFilterParams {
    double alpha_accel{0.02};
    double alpha_mag{0.01};
    double gravity_mps2{9.80665};
};

class ComplementaryFilter {
public:
    ComplementaryFilter();
    explicit ComplementaryFilter(const CompFilterParams& p);

    void reset(const Quat& q0);

    // Update with a new IMU+mag sample.
    //   gyro_body : rad/s (body)
    //   accel_body: m/s^2 (body, specific force — gravity contributes +g when still)
    //   mag_body  : body-frame magnetic field vector (unnormalized OK)
    //   dt        : step (s)
    void step(const Vec3& gyro_body, const Vec3& accel_body, const Vec3& mag_body, double dt);

    const Quat& attitude() const { return q_; }

private:
    CompFilterParams p_;
    Quat q_{Quat::identity()};
};

} // namespace fcs
