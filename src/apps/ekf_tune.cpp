// ekf_tune.cpp — replay a CSV log through the EKF and print RMS errors.
//
// CSV columns (header row required):
//   t,truth_px,truth_py,truth_pz,truth_vx,truth_vy,truth_vz,
//   truth_qw,truth_qx,truth_qy,truth_qz,
//   gyro_x,gyro_y,gyro_z,
//   accel_x,accel_y,accel_z,
//   gps_valid,gps_px,gps_py,gps_pz,gps_vx,gps_vy,gps_vz,
//   baro_valid,baro_alt,
//   mag_valid,mag_yaw
//
// Ex: `ekf_tune data/golden_logs/hover_reference.csv`

#include "fcs/estimation/ekf.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

struct Row {
    double t;
    double truth_p[3];
    double truth_v[3];
    double truth_q[4];
    double gyro[3];
    double accel[3];
    int gps_valid;
    double gps_p[3];
    double gps_v[3];
    int baro_valid;
    double baro_alt;
    int mag_valid;
    double mag_yaw;
};

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : line) {
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: ekf_tune <log.csv>\n";
        return 2;
    }
    std::ifstream f(argv[1]);
    if (!f.good()) {
        std::cerr << "cannot open " << argv[1] << "\n";
        return 2;
    }
    std::string line;
    std::getline(f, line); // header

    std::vector<Row> rows;
    while (std::getline(f, line)) {
        auto cols = split_csv(line);
        if (cols.size() < 27) continue;
        Row r{};
        std::size_t i = 0;
        r.t = std::atof(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.truth_p[k] = std::atof(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.truth_v[k] = std::atof(cols[i++].c_str());
        for (int k = 0; k < 4; ++k) r.truth_q[k] = std::atof(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.gyro[k] = std::atof(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.accel[k] = std::atof(cols[i++].c_str());
        r.gps_valid = std::atoi(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.gps_p[k] = std::atof(cols[i++].c_str());
        for (int k = 0; k < 3; ++k) r.gps_v[k] = std::atof(cols[i++].c_str());
        r.baro_valid = std::atoi(cols[i++].c_str());
        r.baro_alt = std::atof(cols[i++].c_str());
        r.mag_valid = std::atoi(cols[i++].c_str());
        r.mag_yaw = std::atof(cols[i++].c_str());
        rows.push_back(r);
    }
    if (rows.size() < 2) {
        std::cerr << "too few rows: " << rows.size() << "\n";
        return 2;
    }

    fcs::Ekf ekf;
    ekf.reset(fcs::Vec3{rows[0].truth_p[0], rows[0].truth_p[1], rows[0].truth_p[2]},
              fcs::Vec3{rows[0].truth_v[0], rows[0].truth_v[1], rows[0].truth_v[2]},
              fcs::Quat{rows[0].truth_q[0], rows[0].truth_q[1], rows[0].truth_q[2],
                        rows[0].truth_q[3]});

    double sse_p = 0.0, sse_v = 0.0;
    int n = 0;
    double t_prev = rows[0].t;
    for (std::size_t k = 1; k < rows.size(); ++k) {
        const auto& r = rows[k];
        const double dt = r.t - t_prev;
        t_prev = r.t;
        if (dt <= 0.0 || dt > 1.0) continue;
        ekf.predict(fcs::Vec3{r.accel[0], r.accel[1], r.accel[2]},
                    fcs::Vec3{r.gyro[0],  r.gyro[1],  r.gyro[2]}, dt);
        if (r.gps_valid) {
            ekf.update_gps(fcs::Vec3{r.gps_p[0], r.gps_p[1], r.gps_p[2]},
                           fcs::Vec3{r.gps_v[0], r.gps_v[1], r.gps_v[2]});
        }
        if (r.baro_valid) ekf.update_baro(r.baro_alt);
        if (r.mag_valid)  ekf.update_mag_yaw(r.mag_yaw);

        const auto p = ekf.position();
        const auto v = ekf.velocity();
        const double dpx = p.x - r.truth_p[0];
        const double dpy = p.y - r.truth_p[1];
        const double dpz = p.z - r.truth_p[2];
        sse_p += dpx*dpx + dpy*dpy + dpz*dpz;
        const double dvx = v.x - r.truth_v[0];
        const double dvy = v.y - r.truth_v[1];
        const double dvz = v.z - r.truth_v[2];
        sse_v += dvx*dvx + dvy*dvy + dvz*dvz;
        n++;
    }
    const double rms_p = (n > 0) ? std::sqrt(sse_p / n) : 0.0;
    const double rms_v = (n > 0) ? std::sqrt(sse_v / n) : 0.0;
    std::cout << "ekf_tune: rows=" << rows.size()
              << " samples=" << n
              << " rms_pos=" << rms_p << " m"
              << " rms_vel=" << rms_v << " m/s"
              << " accepted=" << ekf.updates_accepted()
              << " rejected=" << ekf.updates_rejected()
              << "\n";
    return 0;
}
