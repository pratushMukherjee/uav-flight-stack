// fcs_sitl.cpp — headless software-in-the-loop driver.
//
// Wires: flight plan loader (tiny JSON subset) + Dynamics + SensorSim + EKF +
//        PositionController + AttitudeController + RateController + Mixer.
//
// Optional UDP MAVLink broadcast on port 14550 for the Tkinter GCS.
//
// Usage:
//   fcs_sitl <flight_plan.json> [--duration SECS] [--no-udp]
//
// The JSON loader is deliberately minimal — plans are tiny, controlled by us.

#include "fcs/control/attitude_controller.hpp"
#include "fcs/control/position_controller.hpp"
#include "fcs/control/rate_controller.hpp"
#include "fcs/estimation/ekf.hpp"
#include "fcs/mavlink/mavlink_v2.hpp"
#include "fcs/mixer/quad_x_mixer.hpp"
#include "fcs/sitl/aero.hpp"
#include "fcs/sitl/dynamics.hpp"
#include "fcs/sitl/motor_model.hpp"
#include "fcs/sitl/sensor_sim.hpp"
#include "fcs/util/clock.hpp"
#include "fcs/util/logger.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
using socket_t = SOCKET;
#else
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <sys/socket.h>
#  include <unistd.h>
using socket_t = int;
#  define INVALID_SOCKET (-1)
#  define closesocket ::close
#endif

namespace {

struct Waypoint {
    double t_s{0.0};
    fcs::Vec3 pos{fcs::Vec3::zero()};
    double yaw{0.0};
};

struct FlightPlan {
    std::string name;
    std::vector<Waypoint> waypoints;
    double wind_speed{0.0};
    double wind_dir_deg{0.0};
    double wind_step_time_s{0.0};
    double wind_step_speed{0.0};
};

// Very small "JSON-ish" reader tailored to the flight plan schema.
// Expects keys we know about; robust to key ordering but not deep nesting.
FlightPlan load_plan(const std::string& path) {
    FlightPlan plan;
    std::ifstream f(path);
    if (!f.good()) {
        throw std::runtime_error("cannot open plan: " + path);
    }
    std::stringstream ss;
    ss << f.rdbuf();
    std::string s = ss.str();

    auto extract_string = [&](const std::string& key) -> std::string {
        auto p = s.find("\"" + key + "\"");
        if (p == std::string::npos) return {};
        p = s.find(':', p);
        p = s.find('"', p);
        auto e = s.find('"', p + 1);
        return s.substr(p + 1, e - p - 1);
    };

    auto extract_number = [&](const std::string& key) -> double {
        auto p = s.find("\"" + key + "\"");
        if (p == std::string::npos) return 0.0;
        p = s.find(':', p);
        ++p;
        while (p < s.size() && (s[p] == ' ' || s[p] == '\t' || s[p] == '\n' || s[p] == '\r')) ++p;
        char* end = nullptr;
        double d = std::strtod(s.c_str() + p, &end);
        (void)end;
        return d;
    };

    plan.name = extract_string("name");
    plan.wind_speed = extract_number("wind_speed");
    plan.wind_dir_deg = extract_number("wind_dir_deg");
    plan.wind_step_time_s = extract_number("wind_step_time_s");
    plan.wind_step_speed = extract_number("wind_step_speed");

    // Parse waypoint array.
    auto wp_arr = s.find("\"waypoints\"");
    if (wp_arr == std::string::npos) {
        return plan;
    }
    auto start = s.find('[', wp_arr);
    auto end = s.find(']', start);
    if (start == std::string::npos || end == std::string::npos) {
        return plan;
    }
    std::string body = s.substr(start + 1, end - start - 1);
    std::size_t pos = 0;
    while (pos < body.size()) {
        auto br_open = body.find('{', pos);
        if (br_open == std::string::npos) break;
        auto br_close = body.find('}', br_open);
        if (br_close == std::string::npos) break;
        std::string obj = body.substr(br_open + 1, br_close - br_open - 1);
        auto num = [&](const std::string& key) -> double {
            auto p = obj.find("\"" + key + "\"");
            if (p == std::string::npos) return 0.0;
            p = obj.find(':', p);
            ++p;
            while (p < obj.size() && (obj[p] == ' ' || obj[p] == '\t')) ++p;
            char* eptr = nullptr;
            return std::strtod(obj.c_str() + p, &eptr);
        };
        Waypoint w;
        w.t_s = num("t_s");
        w.pos.x = num("x");
        w.pos.y = num("y");
        w.pos.z = num("z");
        w.yaw = num("yaw");
        plan.waypoints.push_back(w);
        pos = br_close + 1;
    }
    return plan;
}

// Linear interpolation of waypoints.
Waypoint plan_at(const FlightPlan& plan, double t) {
    if (plan.waypoints.empty()) {
        Waypoint w;
        w.pos = fcs::Vec3{0, 0, -2.0};
        return w;
    }
    if (t <= plan.waypoints.front().t_s) return plan.waypoints.front();
    for (std::size_t i = 1; i < plan.waypoints.size(); ++i) {
        const auto& a = plan.waypoints[i - 1];
        const auto& b = plan.waypoints[i];
        if (t <= b.t_s) {
            const double dt = std::max(1.0e-6, b.t_s - a.t_s);
            const double u = (t - a.t_s) / dt;
            Waypoint w;
            w.t_s = t;
            w.pos = a.pos + (b.pos - a.pos) * u;
            w.yaw = a.yaw + (b.yaw - a.yaw) * u;
            return w;
        }
    }
    return plan.waypoints.back();
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: fcs_sitl <plan.json> [--duration SECS] [--no-udp]\n";
        return 2;
    }
    std::string plan_path = argv[1];
    double duration_s = 30.0;
    bool send_udp = true;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--no-udp") {
            send_udp = false;
        } else if (a == "--duration" && i + 1 < argc) {
            duration_s = std::strtod(argv[++i], nullptr);
        }
    }

    FlightPlan plan;
    try {
        plan = load_plan(plan_path);
    } catch (const std::exception& e) {
        std::cerr << "failed to load plan: " << e.what() << "\n";
        return 2;
    }

    // ------------ Subsystems ------------
    fcs::Dynamics dyn;
    fcs::DynamicsState s0;
    // Start at the first waypoint's altitude (airborne) to avoid takeoff transients
    // that interact with the rigid ground constraint.
    s0.p = plan.waypoints.empty() ? fcs::Vec3{0, 0, -3.0} : plan.waypoints.front().pos;
    s0.v = fcs::Vec3::zero();
    s0.q = fcs::Quat::identity();
    s0.w = fcs::Vec3::zero();
    dyn.set_state(s0);

    fcs::AeroParams aero_p;
    fcs::Aero aero(aero_p);

    fcs::MotorModel motors;

    fcs::SensorSim sensors({}, 0xA11D);

    fcs::Ekf ekf;
    ekf.reset(s0.p, s0.v, s0.q);

    // Initialize motors at hover thrust so first sim steps aren't a free-fall.
    const double mass = 1.5;
    const double hover_total = mass * 9.80665;
    motors.reset(hover_total / 4.0);

    fcs::PositionController pc;
    fcs::AttitudeController ac;
    fcs::RateController rc;
    fcs::QuadXMixer mixer;

    // Optional UDP.
    socket_t sock = INVALID_SOCKET;
    struct sockaddr_in dst {};
#ifdef _WIN32
    WSADATA wsa;
    if (send_udp) {
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { send_udp = false; }
    }
#endif
    if (send_udp) {
        sock = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sock == INVALID_SOCKET) {
            send_udp = false;
        } else {
            dst.sin_family = AF_INET;
            dst.sin_port = htons(14550);
            inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
        }
    }

    fcs::mavlink::Encoder enc(1, 1);

    // ------------ Rates ------------
    const double dt_fast = 1.0 / 500.0;  // dynamics + inner rate loop
    const double dt_att  = 1.0 / 200.0;  // attitude loop
    const double dt_pos  = 1.0 / 50.0;   // outer position loop
    const double dt_gps  = 1.0 / 10.0;
    const double dt_baro = 1.0 / 20.0;
    const double dt_mag  = 1.0 / 20.0;
    const double dt_tm   = 1.0 / 10.0;   // telemetry (heartbeat + attitude)

    fcs::FakeClock clock;
    double next_att = 0.0;
    double next_pos = 0.0;
    double next_gps = 0.0;
    double next_baro = 0.0;
    double next_mag = 0.0;
    double next_tm = 0.0;

    fcs::Vec3 rate_sp{fcs::Vec3::zero()};
    fcs::Quat att_sp{fcs::Quat::identity()};
    double thrust_n = hover_total;

    int step_count = 0;
    int udp_sent = 0;
    double max_alt_err = 0.0;

    fcs::Vec3 v_prev = dyn.state().v;
    const fcs::Vec3 g_ned{0, 0, 9.80665};

    while (clock.now_s() < duration_s) {
        const double t = clock.now_s();

        // Current target waypoint.
        const Waypoint wp = plan_at(plan, t);
        const fcs::Vec3 pos_sp = wp.pos;
        const double yaw_sp = wp.yaw;

        // Sensor simulation — IMU every fast step, GPS/baro/mag at their rates.
        const fcs::DynamicsState& st = dyn.state();

        // Non-grav accel in NED from truth state derivative.
        const fcs::Vec3 a_total_ned = (st.v - v_prev) * (1.0 / std::max(1e-9, dt_fast));
        const fcs::Vec3 a_nongrav_ned = a_total_ned - g_ned;
        v_prev = st.v;

        fcs::ImuSample imu = sensors.imu(st, a_nongrav_ned);
        ekf.predict(imu.accel_body, imu.gyro_body, dt_fast);

        if (t + 1.0e-9 >= next_baro) {
            next_baro += dt_baro;
            const double alt = sensors.baro(st);
            ekf.update_baro(alt);
        }
        if (t + 1.0e-9 >= next_mag) {
            next_mag += dt_mag;
            const fcs::Vec3 m = sensors.mag(st);
            // De-tilt the mag reading using the EKF's current roll/pitch, then read heading.
            // This gives an independent yaw observation (not a tautology) as long as the
            // EKF's roll/pitch are close to truth.
            const auto ee = ekf.attitude().to_euler();
            const double roll = ee[0], pitch = ee[1];
            const double cr = std::cos(roll), sr = std::sin(roll);
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            // Rotate mag body into horizontal frame: X_h = R_y(-pitch)*R_x(-roll)*m_body.
            const double mx = m.x;
            const double my = cr * m.y - sr * m.z;
            // Z discarded; horizontal x:
            const double mx_h = cp * mx + sp * (sr * m.y + cr * m.z);
            const double yaw_meas = std::atan2(-my, mx_h);
            ekf.update_mag_yaw(yaw_meas);
        }
        if (t + 1.0e-9 >= next_gps) {
            next_gps += dt_gps;
            const fcs::GpsSample g = sensors.gps(st);
            ekf.update_gps(g.p_ned, g.v_ned);
        }

        // Outer position loop.
        if (t + 1.0e-9 >= next_pos) {
            next_pos += dt_pos;
            auto cmd = pc.step(pos_sp, fcs::Vec3::zero(), yaw_sp,
                               ekf.position(), ekf.velocity(), dt_pos);
            att_sp = cmd.attitude_setpoint;
            thrust_n = cmd.thrust_n;
        }

        // Attitude loop.
        if (t + 1.0e-9 >= next_att) {
            next_att += dt_att;
            rate_sp = ac.compute_rate_setpoint(att_sp, ekf.attitude());
        }

        // Inner rate loop.
        const fcs::Vec3 moment = rc.step(rate_sp, imu.gyro_body, dt_fast);

        fcs::Wrench w;
        w.thrust_n = thrust_n;
        w.moment_x_nm = moment.x;
        w.moment_y_nm = moment.y;
        w.moment_z_nm = moment.z;
        const auto f_cmd = mixer.allocate(w);
        const auto f_actual = motors.step(f_cmd, dt_fast);

        fcs::ExternalDisturbance dist;
        double wind_speed = plan.wind_speed;
        if (plan.wind_step_time_s > 0.0 && t >= plan.wind_step_time_s) {
            wind_speed = plan.wind_step_speed;
        }
        const double wrad = plan.wind_dir_deg * 3.141592653589793 / 180.0;
        dist.wind_ned = fcs::Vec3{wind_speed * std::cos(wrad),
                                  wind_speed * std::sin(wrad), 0.0};

        dyn.step_rk4(f_actual, aero, dist, dt_fast);

        // Telemetry.
        if (t + 1.0e-9 >= next_tm) {
            next_tm += dt_tm;
            const auto euler = ekf.attitude().to_euler();
            auto f_hb = enc.encode_heartbeat();
            auto f_att = enc.encode_attitude(static_cast<std::uint32_t>(t * 1000.0),
                                             static_cast<float>(euler[0]),
                                             static_cast<float>(euler[1]),
                                             static_cast<float>(euler[2]),
                                             static_cast<float>(imu.gyro_body.x),
                                             static_cast<float>(imu.gyro_body.y),
                                             static_cast<float>(imu.gyro_body.z));
            if (send_udp && sock != INVALID_SOCKET) {
                sendto(sock, reinterpret_cast<const char*>(f_hb.data()),
                       static_cast<int>(f_hb.size()), 0,
                       reinterpret_cast<const struct sockaddr*>(&dst), sizeof(dst));
                sendto(sock, reinterpret_cast<const char*>(f_att.data()),
                       static_cast<int>(f_att.size()), 0,
                       reinterpret_cast<const struct sockaddr*>(&dst), sizeof(dst));
                udp_sent += 2;
            }
        }

        // Track altitude error.
        const double alt = -dyn.state().p.z;
        const double alt_sp = -pos_sp.z;
        const double e = std::fabs(alt - alt_sp);
        if (e > max_alt_err) max_alt_err = e;

        clock.advance(dt_fast);
        step_count++;
    }

    if (send_udp && sock != INVALID_SOCKET) {
        closesocket(sock);
#ifdef _WIN32
        WSACleanup();
#endif
    }

    const auto final_state = dyn.state();
    std::cout << "SITL done. steps=" << step_count
              << " sim_s=" << duration_s
              << " final_alt=" << (-final_state.p.z) << " m"
              << " max_alt_err=" << max_alt_err << " m"
              << " udp_sent=" << udp_sent
              << " ekf_accept=" << ekf.updates_accepted()
              << " reject=" << ekf.updates_rejected()
              << "\n";
    return 0;
}
