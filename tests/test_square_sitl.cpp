// test_square_sitl.cpp — waypoint tracking on a 10 m square with constant wind.
// Acceptance: RMS 2D tracking error < 1.5 m during the square traversal.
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
#include <vector>

using namespace fcs;

namespace {

struct WP { double t; Vec3 p; };

Vec3 plan_at(const std::vector<WP>& wps, double t) {
    if (t <= wps.front().t) return wps.front().p;
    for (std::size_t i = 1; i < wps.size(); ++i) {
        if (t <= wps[i].t) {
            const auto& a = wps[i - 1];
            const auto& b = wps[i];
            const double dt = std::max(1e-6, b.t - a.t);
            const double u = (t - a.t) / dt;
            return a.p + (b.p - a.p) * u;
        }
    }
    return wps.back().p;
}

} // namespace

TEST(SquareSitl, WaypointTrackingRmsUnder1p5m) {
    Dynamics dyn;
    DynamicsState s0; s0.p = Vec3{0, 0, -3.0}; s0.q = Quat::identity();
    dyn.set_state(s0);

    Aero aero;
    MotorModel motors;
    const double hover_init = 1.5 * 9.80665;
    motors.reset(hover_init / 4.0);
    SensorSim sensors({}, 0xDEAD);
    Ekf ekf; ekf.reset(s0.p, Vec3::zero(), Quat::identity());
    PositionController pc;
    AttitudeController ac;
    RateController rc;
    QuadXMixer mixer;

    const std::vector<WP> wps{
        {0.0,  Vec3{0.0,  0.0,  -3.0}},
        {10.0, Vec3{0.0,  0.0,  -3.0}}, // climb+hold
        {25.0, Vec3{10.0, 0.0,  -3.0}},
        {40.0, Vec3{10.0, 10.0, -3.0}},
        {55.0, Vec3{0.0,  10.0, -3.0}},
        {70.0, Vec3{0.0,  0.0,  -3.0}},
        {85.0, Vec3{0.0,  0.0,  -3.0}}
    };

    const double dt_fast = 1.0 / 500.0;
    const double dt_pos = 1.0 / 50.0;
    const double dt_att = 1.0 / 200.0;
    const double dt_gps = 1.0 / 10.0;
    const double dt_baro = 1.0 / 20.0;
    const double dt_mag = 1.0 / 20.0;

    FakeClock clock;
    double next_att = 0, next_pos = 0, next_gps = 0, next_baro = 0, next_mag = 0;
    Vec3 rate_sp = Vec3::zero(); Quat att_sp = Quat::identity(); double thrust_n = hover_init;

    double sse_xy = 0.0;
    int samples = 0;

    Vec3 v_prev = dyn.state().v;
    const Vec3 g_ned{0, 0, 9.80665};

    while (clock.now_s() < 85.0) {
        const double t = clock.now_s();
        const Vec3 pos_sp = plan_at(wps, t);
        const DynamicsState& st = dyn.state();

        const Vec3 a_total_ned = (st.v - v_prev) * (1.0 / std::max(1e-9, dt_fast));
        const Vec3 a_nongrav_ned = a_total_ned - g_ned;
        v_prev = st.v;
        const auto imu = sensors.imu(st, a_nongrav_ned);
        ekf.predict(imu.accel_body, imu.gyro_body, dt_fast);

        if (t + 1e-9 >= next_baro) { next_baro += dt_baro; ekf.update_baro(sensors.baro(st)); }
        if (t + 1e-9 >= next_mag)  {
            next_mag += dt_mag;
            const Vec3 m = sensors.mag(st);
            const auto ee = ekf.attitude().to_euler();
            const double roll = ee[0], pitch = ee[1];
            const double cr = std::cos(roll), sr = std::sin(roll);
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            const double my = cr * m.y - sr * m.z;
            const double mx_h = cp * m.x + sp * (sr * m.y + cr * m.z);
            ekf.update_mag_yaw(std::atan2(-my, mx_h));
        }
        if (t + 1e-9 >= next_gps) {
            next_gps += dt_gps;
            auto g = sensors.gps(st);
            ekf.update_gps(g.p_ned, g.v_ned);
        }
        if (t + 1e-9 >= next_pos) {
            next_pos += dt_pos;
            auto cmd = pc.step(pos_sp, Vec3::zero(), 0.0,
                               ekf.position(), ekf.velocity(), dt_pos);
            att_sp = cmd.attitude_setpoint;
            thrust_n = cmd.thrust_n;
        }
        if (t + 1e-9 >= next_att) {
            next_att += dt_att;
            rate_sp = ac.compute_rate_setpoint(att_sp, ekf.attitude());
        }
        const Vec3 moment = rc.step(rate_sp, imu.gyro_body, dt_fast);
        Wrench w; w.thrust_n = thrust_n;
        w.moment_x_nm = moment.x; w.moment_y_nm = moment.y; w.moment_z_nm = moment.z;
        auto f_cmd = mixer.allocate(w);
        auto f = motors.step(f_cmd, dt_fast);

        ExternalDisturbance dist;
        dist.wind_ned = Vec3{1.5, 0.0, 0.0}; // constant mild wind
        dyn.step_rk4(f, aero, dist, dt_fast);

        if (t > 15.0) {
            const Vec3 p = dyn.state().p;
            const double ex = p.x - pos_sp.x;
            const double ey = p.y - pos_sp.y;
            sse_xy += ex * ex + ey * ey;
            samples++;
        }
        clock.advance(dt_fast);
    }
    const double rms = std::sqrt(sse_xy / std::max(1, samples));
    EXPECT_LT(rms, 1.5) << "RMS 2D = " << rms;
}
