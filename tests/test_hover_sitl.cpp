// test_hover_sitl.cpp — 60-second simulated hover at (0, 0, -3 m).
// Uses FakeClock and seeded RNG so runs deterministically in <2 s wall time.
#include "fcs/control/attitude_controller.hpp"
#include "fcs/control/position_controller.hpp"
#include "fcs/control/rate_controller.hpp"
#include "fcs/estimation/ekf.hpp"
#include "fcs/mixer/quad_x_mixer.hpp"
#include "fcs/sitl/aero.hpp"
#include "fcs/sitl/dynamics.hpp"
#include "fcs/sitl/motor_model.hpp"
#include "fcs/sitl/sensor_sim.hpp"
#include "fcs/util/clock.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

using namespace fcs;

namespace {

struct Sim {
    Dynamics dyn;
    Aero aero;
    MotorModel motors;
    SensorSim sensors;
    Ekf ekf;
    PositionController pc;
    AttitudeController ac;
    RateController rc;
    QuadXMixer mixer;

    Vec3 rate_sp{Vec3::zero()};
    Quat att_sp{Quat::identity()};
    double thrust_n{0.0};

    double next_att = 0.0;
    double next_pos = 0.0;
    double next_gps = 0.0;
    double next_baro = 0.0;
    double next_mag = 0.0;
};

void init(Sim& s, const Vec3& p0) {
    DynamicsState s0; s0.p = p0; s0.q = Quat::identity();
    s.dyn.set_state(s0);
    s.ekf.reset(p0, Vec3::zero(), Quat::identity());
    s.sensors = SensorSim({}, 0xFEED);
    // Pre-load motors at hover thrust to avoid cold-start freefall on first few steps.
    const double hover = 1.5 * 9.80665;
    s.motors.reset(hover / 4.0);
    s.thrust_n = hover;
}

} // namespace

TEST(HoverSitl, AltitudeHoldsWithin0p5m) {
    Sim sim;
    // Start at hover altitude already (skip takeoff transients).
    init(sim, Vec3{0, 0, -3.0});
    const Vec3 pos_sp{0, 0, -3.0};

    const double dt_fast = 1.0 / 500.0;
    const double dt_pos = 1.0 / 50.0;
    const double dt_att = 1.0 / 200.0;
    const double dt_gps = 1.0 / 10.0;
    const double dt_baro = 1.0 / 20.0;
    const double dt_mag = 1.0 / 20.0;

    FakeClock clock;
    const double duration = 60.0;
    double max_alt_err_steady = 0.0;
    double sum_abs = 0.0;
    int steady_samples = 0;

    Vec3 v_prev = sim.dyn.state().v;
    const Vec3 g_ned{0, 0, 9.80665};

    while (clock.now_s() < duration) {
        const double t = clock.now_s();
        const DynamicsState& st = sim.dyn.state();

        const Vec3 a_total_ned = (st.v - v_prev) * (1.0 / std::max(1e-9, dt_fast));
        const Vec3 a_nongrav_ned = a_total_ned - g_ned;
        v_prev = st.v;
        const auto imu = sim.sensors.imu(st, a_nongrav_ned);
        sim.ekf.predict(imu.accel_body, imu.gyro_body, dt_fast);

        if (t + 1e-9 >= sim.next_baro) {
            sim.next_baro += dt_baro;
            sim.ekf.update_baro(sim.sensors.baro(st));
        }
        if (t + 1e-9 >= sim.next_mag) {
            sim.next_mag += dt_mag;
            const Vec3 m = sim.sensors.mag(st);
            // De-tilt with EKF roll/pitch to obtain an independent yaw measurement.
            const auto ee = sim.ekf.attitude().to_euler();
            const double roll = ee[0], pitch = ee[1];
            const double cr = std::cos(roll), sr = std::sin(roll);
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            const double my = cr * m.y - sr * m.z;
            const double mx_h = cp * m.x + sp * (sr * m.y + cr * m.z);
            sim.ekf.update_mag_yaw(std::atan2(-my, mx_h));
        }
        if (t + 1e-9 >= sim.next_gps) {
            sim.next_gps += dt_gps;
            auto g = sim.sensors.gps(st);
            sim.ekf.update_gps(g.p_ned, g.v_ned);
        }
        if (t + 1e-9 >= sim.next_pos) {
            sim.next_pos += dt_pos;
            auto cmd = sim.pc.step(pos_sp, Vec3::zero(), 0.0,
                                   sim.ekf.position(), sim.ekf.velocity(), dt_pos);
            sim.att_sp = cmd.attitude_setpoint;
            sim.thrust_n = cmd.thrust_n;
        }
        if (t + 1e-9 >= sim.next_att) {
            sim.next_att += dt_att;
            sim.rate_sp = sim.ac.compute_rate_setpoint(sim.att_sp, sim.ekf.attitude());
        }

        const Vec3 moment = sim.rc.step(sim.rate_sp, imu.gyro_body, dt_fast);
        Wrench w;
        w.thrust_n = sim.thrust_n;
        w.moment_x_nm = moment.x; w.moment_y_nm = moment.y; w.moment_z_nm = moment.z;
        const auto f_cmd = sim.mixer.allocate(w);
        const auto f = sim.motors.step(f_cmd, dt_fast);
        sim.dyn.step_rk4(f, sim.aero, {}, dt_fast);

        // After initial climb (first 10 s), measure altitude hold quality.
        if (t > 10.0) {
            const double alt_err = std::fabs((-sim.dyn.state().p.z) - 3.0);
            max_alt_err_steady = std::max(max_alt_err_steady, alt_err);
            sum_abs += alt_err;
            steady_samples++;
        }

        clock.advance(dt_fast);
    }

    // Acceptance: during steady hover, altitude within ±0.5 m of setpoint.
    EXPECT_LT(max_alt_err_steady, 0.5)
        << "max alt err in steady hover = " << max_alt_err_steady;
    if (steady_samples > 0) {
        const double mean_err = sum_abs / steady_samples;
        EXPECT_LT(mean_err, 0.2);
    }
}
