#include "fcs/estimation/ekf.hpp"
#include "fcs/estimation/mahalanobis.hpp"

#include <algorithm>
#include <cmath>

namespace fcs {

namespace {

// --- tiny fixed-size matrix algebra in a local namespace ----------------------

constexpr int N = EKF_N;

void zero_matrix(Matrix15& M) {
    for (auto& row : M) row.fill(0.0);
}

void identity_matrix(Matrix15& M) {
    zero_matrix(M);
    for (int i = 0; i < N; ++i) M[i][i] = 1.0;
}

// Compute C = A * B^T where A is NxK and B is MxK row-major (we view A as NxK).
// Not used generically — we write specific helpers inline below.

// Enforce symmetry: P = 0.5*(P + P^T).
void symmetrize(Matrix15& P) {
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            const double s = 0.5 * (P[i][j] + P[j][i]);
            P[i][j] = s;
            P[j][i] = s;
        }
    }
}

// (Cholesky/inverse helpers were removed — update paths use inline 6x6 Cholesky.)


// --- attitude bookkeeping -----------------------------------------------------

// Skew-symmetric matrix of 3-vector.
void skew(const Vec3& v, double S[3][3]) {
    S[0][0] =  0.0; S[0][1] = -v.z; S[0][2] =  v.y;
    S[1][0] =  v.z; S[1][1] =  0.0; S[1][2] = -v.x;
    S[2][0] = -v.y; S[2][1] =  v.x; S[2][2] =  0.0;
}

// Convert unit quat to 3x3 rotation (body->NED), R s.t. v_n = R * v_b.
void quat_to_R(const Quat& q, double R[3][3]) {
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    R[0][0] = 1.0 - 2.0 * (y*y + z*z);
    R[0][1] = 2.0 * (x*y - w*z);
    R[0][2] = 2.0 * (x*z + w*y);

    R[1][0] = 2.0 * (x*y + w*z);
    R[1][1] = 1.0 - 2.0 * (x*x + z*z);
    R[1][2] = 2.0 * (y*z - w*x);

    R[2][0] = 2.0 * (x*z - w*y);
    R[2][1] = 2.0 * (y*z + w*x);
    R[2][2] = 1.0 - 2.0 * (x*x + y*y);
}

// Apply error-state theta correction to nominal quaternion: q_new = exp(0.5*dtheta) * q
// (small-angle).
Quat apply_att_correction(const Quat& q, const Vec3& dtheta) {
    const Quat dq = Quat::from_rotvec(dtheta);
    return (dq * q).normalized();
}

// Matrix * vector 3x3 form.
Vec3 matvec3(const double M[3][3], const Vec3& v) {
    return Vec3{
        M[0][0]*v.x + M[0][1]*v.y + M[0][2]*v.z,
        M[1][0]*v.x + M[1][1]*v.y + M[1][2]*v.z,
        M[2][0]*v.x + M[2][1]*v.y + M[2][2]*v.z
    };
}

} // namespace

// ---------------------------------------------------------------------------

Ekf::Ekf() { zero_matrix(P_); }

Ekf::Ekf(const EkfParams& p) : params_(p) { zero_matrix(P_); }

void Ekf::set_params(const EkfParams& p) { params_ = p; }

void Ekf::reset(const Vec3& p_ned, const Vec3& v_ned, const Quat& q_nb,
                const Vec3& ba, const Vec3& bg) {
    p_ = p_ned;
    v_ = v_ned;
    q_ = q_nb.normalized();
    ba_ = ba;
    bg_ = bg;

    zero_matrix(P_);
    // Initial variances (diagonal).
    for (int i = 0; i < 3; ++i) {
        P_[i][i]     = 1.0;        // pos (m^2)
        P_[3+i][3+i] = 0.5;        // vel ((m/s)^2)
        P_[6+i][6+i] = 0.05;       // att (rad^2)
        P_[9+i][9+i] = 0.04;       // accel bias
        P_[12+i][12+i] = 1.0e-4;   // gyro bias
    }
    accepted_ = 0;
    rejected_ = 0;
}

// --- PREDICT ---------------------------------------------------------------

void Ekf::predict(const Vec3& accel_body_raw, const Vec3& gyro_body_raw, double dt) {
    if (dt <= 0.0) return;

    // De-bias IMU.
    const Vec3 a_b = accel_body_raw - ba_;
    const Vec3 w_b = gyro_body_raw - bg_;

    // Rotation R = q_nb (body->NED).
    double R[3][3];
    quat_to_R(q_, R);

    // Specific force rotated into NED, then add gravity (NED z-down: gravity = +g along z).
    const Vec3 a_b_vec{a_b.x, a_b.y, a_b.z};
    const Vec3 a_n = matvec3(R, a_b_vec);
    const Vec3 g_ned{0.0, 0.0, params_.g_mps2};

    // Nominal state propagation (Euler).
    const Vec3 v_new = v_ + (a_n + g_ned) * dt;
    // Technically accel in NED = R * (a_meas - ba) + g (if accel_meas is specific force with
    // gravity NOT included; for an IMU at rest, accel_body ~ -g in body z-up -> in our NED body
    // with z-down, a_body ~ +g along -z). We'll treat accel_body as measured specific force
    // (a_true - g_body): then v_dot = R*(a_meas) + g. We already added g above.
    const Vec3 p_new = p_ + v_ * dt + 0.5 * (a_n + g_ned) * dt * dt;

    // Attitude integration using de-biased gyro.
    const Quat q_new = q_.integrate(w_b, dt);

    p_ = p_new;
    v_ = v_new;
    q_ = q_new;

    // ------------------ Error-state covariance propagation --------------------
    // Linear discrete-time model (first-order):
    //   dx_{k+1} = F * dx_k + G * n
    // with blocks:
    //   dp/dt = dv
    //   dv/dt = -R * skew(a_b) * dtheta - R * dba + noise_a
    //   dtheta/dt = -skew(w_b) * dtheta - dbg + noise_g
    //   dba/dt = noise_ba
    //   dbg/dt = noise_bg
    //
    // F = I + A * dt. We build F, then P = F P F^T + Q_d.

    // A is 15x15; populate nonzero blocks only.
    Matrix15 F;
    identity_matrix(F);
    // d(dp)/d(dv) = I * dt
    for (int i = 0; i < 3; ++i) F[i][3 + i] += dt;

    // d(dv)/d(dtheta) = -R * skew(a_b) * dt
    double Sa[3][3];
    skew(a_b, Sa);
    // RSa = R * Sa
    double RSa[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            RSa[i][j] = R[i][0]*Sa[0][j] + R[i][1]*Sa[1][j] + R[i][2]*Sa[2][j];
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[3 + i][6 + j] += -RSa[i][j] * dt;
        }
    }
    // d(dv)/d(dba) = -R * dt
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[3 + i][9 + j] += -R[i][j] * dt;
        }
    }

    // d(dtheta)/d(dtheta) = I - skew(w_b) * dt  (already I from identity; add -skew*dt)
    double Sw[3][3];
    skew(w_b, Sw);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            F[6 + i][6 + j] += -Sw[i][j] * dt;
        }
    }
    // d(dtheta)/d(dbg) = -I * dt
    for (int i = 0; i < 3; ++i) F[6 + i][12 + i] += -dt;

    // P_new = F P F^T + Q_d
    // Compute Ftmp = F * P (15x15 * 15x15). Then P_new = Ftmp * F^T.
    Matrix15 FP;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += F[i][k] * P_[k][j];
            FP[i][j] = s;
        }
    }
    Matrix15 Pn;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += FP[i][k] * F[j][k]; // F^T has F[j][k]
            Pn[i][j] = s;
        }
    }

    // Add process noise Q_d (simple discretized model).
    const double q_a  = params_.sigma_accel * params_.sigma_accel * dt;
    const double q_g  = params_.sigma_gyro  * params_.sigma_gyro  * dt;
    const double q_ba = params_.sigma_accel_bias * params_.sigma_accel_bias * dt;
    const double q_bg = params_.sigma_gyro_bias  * params_.sigma_gyro_bias  * dt;
    for (int i = 0; i < 3; ++i) {
        Pn[3 + i][3 + i]   += q_a;
        Pn[6 + i][6 + i]   += q_g;
        Pn[9 + i][9 + i]   += q_ba;
        Pn[12 + i][12 + i] += q_bg;
    }

    P_ = Pn;
    symmetrize(P_);
}

// --- UPDATE HELPERS --------------------------------------------------------

namespace {

// Apply error-state correction dx (15 vec) to nominal state via Ekf internals.
// (Implemented inline in each update path to avoid exposing nominal state.)

} // namespace

// Generic Joseph-form covariance update:
//   K  (15 x m)
//   H  (m x 15) -- only sparse rows are set; caller passes full
//   R  (m x m)
//   S  (m x m)
//   y  (m)      : innovation
// We implement for m = 1, 2, 3, 6.

// --- GPS update (6-dim) ----------------------------------------------------
bool Ekf::update_gps(const Vec3& p_meas, const Vec3& v_meas) {
    constexpr int M = 6;
    // H: 6x15 with I on pos (cols 0..2) and I on vel (cols 3..5).
    // Innovation y = [p_meas - p_nom; v_meas - v_nom]
    double y[M] = {
        p_meas.x - p_.x, p_meas.y - p_.y, p_meas.z - p_.z,
        v_meas.x - v_.x, v_meas.y - v_.y, v_meas.z - v_.z
    };

    // Measurement covariance (diagonal).
    double R[M][M] = {};
    R[0][0] = params_.sigma_gps_pos_xy * params_.sigma_gps_pos_xy;
    R[1][1] = params_.sigma_gps_pos_xy * params_.sigma_gps_pos_xy;
    R[2][2] = params_.sigma_gps_pos_z  * params_.sigma_gps_pos_z;
    R[3][3] = params_.sigma_gps_vel    * params_.sigma_gps_vel;
    R[4][4] = params_.sigma_gps_vel    * params_.sigma_gps_vel;
    R[5][5] = params_.sigma_gps_vel    * params_.sigma_gps_vel;

    // S = H P H^T + R. Because H picks rows 0..5, S is just P[0..5][0..5] + R.
    double S[M][M];
    for (int i = 0; i < M; ++i) {
        for (int j = 0; j < M; ++j) {
            S[i][j] = P_[i][j] + R[i][j];
        }
    }
    // Innovation gating (full 6-dim chi-squared against S).
    // Solve S*t = y via Cholesky on 6x6 — decompose manually using symmetric sub-blocks;
    // to keep things simple, separate into pos (3) and vel (3) blocks with cross terms zero
    // because P cross-blocks for pos vs vel cross zero out after initial and always contain
    // only small cross terms. Better: do a full 6x6 Cholesky.
    // Full 6x6 Cholesky.
    double Lc[M][M] = {};
    for (int i = 0; i < M; ++i) {
        for (int j = 0; j <= i; ++j) {
            double s = S[i][j];
            for (int k = 0; k < j; ++k) s -= Lc[i][k] * Lc[j][k];
            if (i == j) {
                if (s <= 0.0) { rejected_++; return false; }
                Lc[i][j] = std::sqrt(s);
            } else {
                Lc[i][j] = s / Lc[j][j];
            }
        }
    }
    // Solve Lc * z = y, then Lc^T * t = z.
    double z[M];
    for (int i = 0; i < M; ++i) {
        double s = y[i];
        for (int k = 0; k < i; ++k) s -= Lc[i][k] * z[k];
        z[i] = s / Lc[i][i];
    }
    double t[M];
    for (int i = M - 1; i >= 0; --i) {
        double s = z[i];
        for (int k = i + 1; k < M; ++k) s -= Lc[k][i] * t[k];
        t[i] = s / Lc[i][i];
    }
    double mahal = 0.0;
    for (int i = 0; i < M; ++i) mahal += y[i] * t[i];

    if (params_.gate_updates && mahal > ChiSq3Sigma::value(6)) {
        rejected_++;
        return false;
    }

    // K = P H^T * S^-1. H^T picks cols 0..5 of P (rows 0..N-1, cols 0..M-1).
    // So K is 15xM with K[i][j] = (P H^T S^-1)[i][j] = sum_k P[i][k_obs] * Sinv[k_obs][j]
    // and k_obs index mapping is j_obs -> j (i.e., H rows project rows 0..5).
    // Compute Sinv via back-substitution per column.
    double Sinv[M][M] = {};
    for (int c = 0; c < M; ++c) {
        double e[M] = {0,0,0,0,0,0};
        e[c] = 1.0;
        double yv[M], xv[M];
        for (int i = 0; i < M; ++i) {
            double s = e[i];
            for (int k = 0; k < i; ++k) s -= Lc[i][k] * yv[k];
            yv[i] = s / Lc[i][i];
        }
        for (int i = M - 1; i >= 0; --i) {
            double s = yv[i];
            for (int k = i + 1; k < M; ++k) s -= Lc[k][i] * xv[k];
            xv[i] = s / Lc[i][i];
        }
        for (int i = 0; i < M; ++i) Sinv[i][c] = xv[i];
    }

    // K = PHt * Sinv   where PHt is P[:,0..5].
    double K[N][M];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < M; ++j) {
            double s = 0.0;
            for (int k = 0; k < M; ++k) s += P_[i][k] * Sinv[k][j];
            K[i][j] = s;
        }
    }

    // dx = K * y
    double dx[N] = {};
    for (int i = 0; i < N; ++i) {
        double s = 0.0;
        for (int j = 0; j < M; ++j) s += K[i][j] * y[j];
        dx[i] = s;
    }

    // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T
    // Compute (I - K H): M'=15, but K H only has nonzero columns 0..5.
    Matrix15 IKH;
    identity_matrix(IKH);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < M; ++j) {
            IKH[i][j] -= K[i][j]; // columns 0..5
        }
    }
    // Tmp = IKH * P
    Matrix15 Tmp;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += IKH[i][k] * P_[k][j];
            Tmp[i][j] = s;
        }
    }
    // P_new = Tmp * IKH^T + K R K^T
    Matrix15 Pn;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += Tmp[i][k] * IKH[j][k];
            Pn[i][j] = s;
        }
    }
    // Add K R K^T (R is diagonal -> K R K^T[i][j] = sum_m K[i][m]*R[m][m]*K[j][m])
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int m = 0; m < M; ++m) s += K[i][m] * R[m][m] * K[j][m];
            Pn[i][j] += s;
        }
    }
    P_ = Pn;
    symmetrize(P_);

    // Apply correction to nominal.
    p_.x += dx[0]; p_.y += dx[1]; p_.z += dx[2];
    v_.x += dx[3]; v_.y += dx[4]; v_.z += dx[5];
    q_ = apply_att_correction(q_, Vec3{dx[6], dx[7], dx[8]});
    ba_.x += dx[9];  ba_.y += dx[10]; ba_.z += dx[11];
    bg_.x += dx[12]; bg_.y += dx[13]; bg_.z += dx[14];

    accepted_++;
    return true;
}

// --- Baro update (1-dim, altitude = -p.z) ---------------------------------
bool Ekf::update_baro(double alt_m) {
    // Measurement: alt = -p.z  (NED z is down; altitude is up).
    // H = [0, 0, -1, 0,...,0]
    const double y = alt_m - (-p_.z);
    // S = H P H^T + R = P[2][2] + R
    const double R = params_.sigma_baro * params_.sigma_baro;
    const double S = P_[2][2] + R;
    if (S <= 0.0) { rejected_++; return false; }
    const double mahal = (y * y) / S;
    if (params_.gate_updates && mahal > ChiSq3Sigma::value(1)) {
        rejected_++;
        return false;
    }

    // K = P H^T * S^-1. H picks row 2 with sign -1 -> K[i] = -P[i][2] / S
    double K[N];
    for (int i = 0; i < N; ++i) K[i] = -P_[i][2] / S;

    // dx = K * y
    double dx[N];
    for (int i = 0; i < N; ++i) dx[i] = K[i] * y;

    // (I - K H): only column 2 is affected. IKH = I + K * 1_row2 (sign + because H is [0,0,-1,..])
    // Actually IKH[i][j] = delta_ij - K[i] * H[j]. H[2] = -1 so IKH[i][2] = delta_{i,2} + K[i].
    // Joseph: P' = IKH P IKH^T + K R K^T
    Matrix15 IKH;
    identity_matrix(IKH);
    for (int i = 0; i < N; ++i) IKH[i][2] += K[i];

    Matrix15 Tmp;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += IKH[i][k] * P_[k][j];
            Tmp[i][j] = s;
        }
    }
    Matrix15 Pn;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += Tmp[i][k] * IKH[j][k];
            Pn[i][j] = s + K[i] * R * K[j];
        }
    }
    P_ = Pn;
    symmetrize(P_);

    // Apply.
    p_.x += dx[0]; p_.y += dx[1]; p_.z += dx[2];
    v_.x += dx[3]; v_.y += dx[4]; v_.z += dx[5];
    q_ = apply_att_correction(q_, Vec3{dx[6], dx[7], dx[8]});
    ba_.x += dx[9];  ba_.y += dx[10]; ba_.z += dx[11];
    bg_.x += dx[12]; bg_.y += dx[13]; bg_.z += dx[14];

    accepted_++;
    return true;
}

// --- Magnetometer yaw update (1-dim) -------------------------------------
bool Ekf::update_mag_yaw(double yaw_meas_rad) {
    // Measurement: yaw = f(q). Use Euler ZYX yaw extraction.
    const auto euler = q_.to_euler();
    const double yaw_pred = euler[2];

    // Innovation wrapped into [-pi, pi].
    double y = yaw_meas_rad - yaw_pred;
    while (y > 3.141592653589793) y -= 2.0 * 3.141592653589793;
    while (y < -3.141592653589793) y += 2.0 * 3.141592653589793;

    // H: dyaw/dtheta = [0, 0, 1] in the body-yaw direction (small-angle).
    // So H is 1x15 with a 1 at index 8 (dtheta_z). (Linearization valid for small tilt.)
    const double R = params_.sigma_mag_yaw * params_.sigma_mag_yaw;
    const double S = P_[8][8] + R;
    if (S <= 0.0) { rejected_++; return false; }
    const double mahal = (y * y) / S;
    if (params_.gate_updates && mahal > ChiSq3Sigma::value(1)) {
        rejected_++;
        return false;
    }

    // K = P H^T / S -> K[i] = P[i][8] / S
    double K[N];
    for (int i = 0; i < N; ++i) K[i] = P_[i][8] / S;

    double dx[N];
    for (int i = 0; i < N; ++i) dx[i] = K[i] * y;

    // IKH[i][j] = delta_ij - K[i] * H[j];  H[8] = 1 -> IKH[i][8] = delta_{i,8} - K[i]
    Matrix15 IKH;
    identity_matrix(IKH);
    for (int i = 0; i < N; ++i) IKH[i][8] -= K[i];

    Matrix15 Tmp;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += IKH[i][k] * P_[k][j];
            Tmp[i][j] = s;
        }
    }
    Matrix15 Pn;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double s = 0.0;
            for (int k = 0; k < N; ++k) s += Tmp[i][k] * IKH[j][k];
            Pn[i][j] = s + K[i] * R * K[j];
        }
    }
    P_ = Pn;
    symmetrize(P_);

    // Apply (tiny pos/vel/bias deltas too because P is fully coupled).
    p_.x += dx[0]; p_.y += dx[1]; p_.z += dx[2];
    v_.x += dx[3]; v_.y += dx[4]; v_.z += dx[5];
    q_ = apply_att_correction(q_, Vec3{dx[6], dx[7], dx[8]});
    ba_.x += dx[9];  ba_.y += dx[10]; ba_.z += dx[11];
    bg_.x += dx[12]; bg_.y += dx[13]; bg_.z += dx[14];

    accepted_++;
    return true;
}

} // namespace fcs
