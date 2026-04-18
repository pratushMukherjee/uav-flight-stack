// attitude_controller.hpp — attitude P-controller on quaternion error.
// Outputs a body-frame angular-rate setpoint that feeds into RateController.
#pragma once

#include "fcs/util/quat.hpp"
#include "fcs/util/vec3.hpp"

namespace fcs {

struct AttitudeGains {
    double kp_roll{3.0};
    double kp_pitch{3.0};
    double kp_yaw{1.5};

    // Max commanded body rates (rad/s) — clamp to protect vehicle envelope.
    double max_rate_roll{2.0};
    double max_rate_pitch{2.0};
    double max_rate_yaw{1.0};
};

class AttitudeController {
public:
    AttitudeController();
    explicit AttitudeController(const AttitudeGains& g);

    void set_gains(const AttitudeGains& g);
    const AttitudeGains& gains() const { return g_; }

    // Compute a body-rate setpoint (rad/s).
    //   q_sp : desired attitude q_nb
    //   q    : current attitude q_nb
    Vec3 compute_rate_setpoint(const Quat& q_sp, const Quat& q) const;

private:
    AttitudeGains g_;
};

} // namespace fcs
