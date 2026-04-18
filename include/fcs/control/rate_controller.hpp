// rate_controller.hpp — innermost loop: body angular rate -> body-frame moments.
// Runs fastest, typically 500 Hz with the IMU gyro.
#pragma once

#include "fcs/control/pid.hpp"
#include "fcs/util/vec3.hpp"

namespace fcs {

struct RateGains {
    PidGains roll_rate;   // p-axis (body x)
    PidGains pitch_rate;  // q-axis (body y)
    PidGains yaw_rate;    // r-axis (body z)
};

class RateController {
public:
    RateController();
    explicit RateController(const RateGains& g);

    void set_gains(const RateGains& g);
    void reset();

    // Compute body-frame moment command (Nm).
    //   rate_setpoint : desired body angular rate (rad/s)
    //   gyro          : measured body angular rate (rad/s)
    //   dt            : step (s)
    Vec3 step(const Vec3& rate_setpoint, const Vec3& gyro, double dt);

private:
    Pid pid_p_;
    Pid pid_q_;
    Pid pid_r_;
};

} // namespace fcs
