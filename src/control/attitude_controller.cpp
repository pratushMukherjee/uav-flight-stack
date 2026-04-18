#include "fcs/control/attitude_controller.hpp"

#include <algorithm>
#include <cmath>

namespace fcs {

AttitudeController::AttitudeController() = default;

AttitudeController::AttitudeController(const AttitudeGains& g) : g_(g) {}

void AttitudeController::set_gains(const AttitudeGains& g) { g_ = g; }

Vec3 AttitudeController::compute_rate_setpoint(const Quat& q_sp, const Quat& q) const {
    // Error quaternion q_err = q_conj * q_sp (body-frame error).
    Quat q_err = q.conjugate() * q_sp;
    // Take shortest path.
    if (q_err.w < 0.0) {
        q_err = Quat{-q_err.w, -q_err.x, -q_err.y, -q_err.z};
    }

    // Small-angle: axis-angle vector ~= 2 * [x, y, z] for small rotations
    // (sign already handled by shortest-path flip above).
    Vec3 rate_sp;
    rate_sp.x = 2.0 * q_err.x * g_.kp_roll;
    rate_sp.y = 2.0 * q_err.y * g_.kp_pitch;
    rate_sp.z = 2.0 * q_err.z * g_.kp_yaw;

    // Clamp per-axis to envelope.
    rate_sp.x = std::clamp(rate_sp.x, -g_.max_rate_roll, g_.max_rate_roll);
    rate_sp.y = std::clamp(rate_sp.y, -g_.max_rate_pitch, g_.max_rate_pitch);
    rate_sp.z = std::clamp(rate_sp.z, -g_.max_rate_yaw, g_.max_rate_yaw);

    return rate_sp;
}

} // namespace fcs
