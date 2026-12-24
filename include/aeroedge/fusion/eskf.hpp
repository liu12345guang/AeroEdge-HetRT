#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "aeroedge/common/types.hpp"

namespace aeroedge::fusion {

struct EskfParams {
  // Continuous-time/sample IMU noise & bias random walk standard deviations
  double sigma_accel_n = 0.08;    // m / s^2
  double sigma_gyro_n = 0.008;    // rad / s
  double sigma_accel_w = 0.001;   // m / s^3 / sqrt(Hz)
  double sigma_gyro_w = 0.00025;  // rad / s^2 / sqrt(Hz)

  // Measurement noise standard deviations
  double sigma_baro_m = 0.22;
  double sigma_mag = 0.018;
  double sigma_vo_pos_m = 0.05;
  double sigma_vo_vel_m_s = 0.04;

  // World constants (ENU frame, mid-latitude geomagnetic dip ~47 deg)
  Eigen::Vector3d gravity_w{0.0, 0.0, -9.80665};
  Eigen::Vector3d mag_field_w{0.68, 0.0, -0.733};

  // Chi-square 99% gating thresholds
  double gate_baro_chi2 = 6.635;   // dof = 1
  double gate_mag_chi2 = 11.345;   // dof = 3
  double gate_vo_chi2 = 16.812;    // dof = 6
};

// 15-State Right-Multiplicative Quaternion Error-State Kalman Filter (ESKF).
// Fully stack-allocated fixed-size Eigen matrices -> ZERO heap allocations on RT hot path.
class Eskf {
 public:
  using Mat15 = Eigen::Matrix<double, 15, 15>;
  using Vec15 = Eigen::Matrix<double, 15, 1>;
  using Mat3 = Eigen::Matrix3d;
  using Vec3 = Eigen::Vector3d;

  explicit Eskf(const EskfParams& params = EskfParams{}) noexcept : params_(params) {
    Reset(Vec3::Zero(), Vec3::Zero(), Eigen::Quaterniond::Identity());
  }

  void Reset(const Vec3& p0,
             const Vec3& v0,
             const Eigen::Quaterniond& q0,
             const Vec3& ba0 = Vec3::Zero(),
             const Vec3& bg0 = Vec3::Zero()) noexcept {
    p_ = p0;
    v_ = v0;
    q_ = q0.normalized();
    ba_ = ba0;
    bg_ = bg0;

    P_.setZero();
    P_.block<3, 3>(0, 0) = Mat3::Identity() * 0.02;
    P_.block<3, 3>(3, 3) = Mat3::Identity() * 0.02;
    P_.block<3, 3>(6, 6) = Mat3::Identity() * 0.0015;
    P_.block<3, 3>(9, 9) = Mat3::Identity() * 0.0015;
    P_.block<3, 3>(12, 12) = Mat3::Identity() * 0.0005;

    noise_scale_ = 1.0;
    baro_rejected_ = 0;
    mag_rejected_ = 0;
    vo_rejected_ = 0;
  }

  void SetImuNoiseScale(double scale) noexcept {
    noise_scale_ = std::clamp(scale, 1.0, 25.0);
  }

  // Inflates attitude & bias uncertainty when a bias-step or VO gate-lockup anomaly is detected.
  void InflateBiasCovariance(double bg_var_add, double ba_var_add, double att_var_add = 0.0) noexcept {
    if (att_var_add > 0.0) {
      P_.block<3, 3>(6, 6) += Mat3::Identity() * att_var_add;
    }
    P_.block<3, 3>(9, 9) += Mat3::Identity() * ba_var_add;
    P_.block<3, 3>(12, 12) += Mat3::Identity() * bg_var_add;
  }

  // Constant-velocity dead-reckoning propagation used during IMU packet drop / sensor freeze.
  void PropagateDropout(double dt) noexcept {
    if (dt <= 0.0 || dt > 0.25) return;
    p_ += v_ * dt;
    Mat15 Fx = Mat15::Identity();
    Fx.block<3, 3>(0, 3) = Mat3::Identity() * dt;
    P_ = Fx * P_ * Fx.transpose();
    P_.block<3, 3>(3, 3).diagonal().array() += 4.0 * dt;
    P_.block<3, 3>(6, 6).diagonal().array() += 0.04 * dt;
    P_ = 0.5 * (P_ + P_.transpose());
  }

  static Mat3 Skew(const Vec3& v) noexcept {
    Mat3 s;
    s << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return s;
  }

  static Eigen::Quaterniond ExpSo3(const Vec3& dtheta) noexcept {
    const double angle = dtheta.norm();
    if (angle < 1e-10) {
      return Eigen::Quaterniond(1.0, 0.5 * dtheta.x(), 0.5 * dtheta.y(), 0.5 * dtheta.z())
          .normalized();
    }
    const Vec3 axis = dtheta / angle;
    const double half = 0.5 * angle;
    const double s = std::sin(half);
    return Eigen::Quaterniond(std::cos(half), axis.x() * s, axis.y() * s, axis.z() * s);
  }

  // 1000 Hz IMU nominal propagation + discrete 15x15 covariance prediction
  void Predict(const ImuSample& imu, double dt) noexcept {
    if (dt <= 0.0 || dt > 0.25) return;

    const Vec3 a_m(imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2]);
    const Vec3 w_m(imu.gyro_rad_s[0], imu.gyro_rad_s[1], imu.gyro_rad_s[2]);

    const Vec3 a_u = a_m - ba_;
    const Vec3 w_u = w_m - bg_;
    const Mat3 R = q_.toRotationMatrix();

    // 1. Nominal kinematics
    const Vec3 acc_w = R * a_u + params_.gravity_w;
    p_ += v_ * dt + 0.5 * acc_w * (dt * dt);
    v_ += acc_w * dt;
    const Eigen::Quaterniond dq = ExpSo3(w_u * dt);
    q_ = (q_ * dq).normalized();

    // 2. Exact block-sparse covariance propagation: P <- Fx * P * Fx^T
    //    Exploits the 5x5 (3x3-block) sparsity of Fx (only 7 non-identity/non-zero off-diag blocks),
    //    cutting ~6750 FLOPs (dense 15x15) down to ~1350 FLOPs with < 1e-14 equivalence.
    const Mat3 F_pth = -0.5 * R * Skew(a_u) * (dt * dt);
    const Mat3 F_pba = -0.5 * R * (dt * dt);
    const Mat3 F_vth = -R * Skew(a_u) * dt;
    const Mat3 F_vba = -R * dt;
    const Mat3 F_thth = dq.toRotationMatrix().transpose();
    const Mat3 F_thbg = -(Mat3::Identity() - 0.5 * Skew(w_u * dt)) * dt;

    // Step 2a: M = Fx * P  (row-block updates)
    Mat15 M;
    for (int j = 0; j < 5; ++j) {
      const int c = j * 3;
      const auto P0j = P_.block<3, 3>(0, c);
      const auto P1j = P_.block<3, 3>(3, c);
      const auto P2j = P_.block<3, 3>(6, c);
      const auto P3j = P_.block<3, 3>(9, c);
      const auto P4j = P_.block<3, 3>(12, c);

      M.block<3, 3>(0, c).noalias() = P0j + dt * P1j + F_pth * P2j + F_pba * P3j;
      M.block<3, 3>(3, c).noalias() = P1j + F_vth * P2j + F_vba * P3j;
      M.block<3, 3>(6, c).noalias() = F_thth * P2j + F_thbg * P4j;
      M.block<3, 3>(9, c) = P3j;
      M.block<3, 3>(12, c) = P4j;
    }

    // Step 2b: P = M * Fx^T  (column-block updates)
    const Mat3 F_pth_T = F_pth.transpose();
    const Mat3 F_pba_T = F_pba.transpose();
    const Mat3 F_vth_T = F_vth.transpose();
    const Mat3 F_vba_T = F_vba.transpose();
    const Mat3 F_thth_T = F_thth.transpose();
    const Mat3 F_thbg_T = F_thbg.transpose();

    for (int i = 0; i < 5; ++i) {
      const int r = i * 3;
      const auto Mi0 = M.block<3, 3>(r, 0);
      const auto Mi1 = M.block<3, 3>(r, 3);
      const auto Mi2 = M.block<3, 3>(r, 6);
      const auto Mi3 = M.block<3, 3>(r, 9);
      const auto Mi4 = M.block<3, 3>(r, 12);

      P_.block<3, 3>(r, 0).noalias() = Mi0 + dt * Mi1 + Mi2 * F_pth_T + Mi3 * F_pba_T;
      P_.block<3, 3>(r, 3).noalias() = Mi1 + Mi2 * F_vth_T + Mi3 * F_vba_T;
      P_.block<3, 3>(r, 6).noalias() = Mi2 * F_thth_T + Mi4 * F_thbg_T;
      P_.block<3, 3>(r, 9) = Mi3;
      P_.block<3, 3>(r, 12) = Mi4;
    }

    // 3. Process noise injection Q_d = F_i * Q_i * F_i^T matching docs/MATH_SPEC.md:
    //    sigma_accel_n [m/s^2], sigma_gyro_n [rad/s] are per-sample std devs ->
    //    integrated velocity/angle variance per step is sigma^2 * dt^2.
    const double s2 = noise_scale_ * noise_scale_;
    const double var_v = s2 * params_.sigma_accel_n * params_.sigma_accel_n * dt * dt;
    const double var_th = s2 * params_.sigma_gyro_n * params_.sigma_gyro_n * dt * dt;
    const double var_ba = params_.sigma_accel_w * params_.sigma_accel_w * dt;
    const double var_bg = params_.sigma_gyro_w * params_.sigma_gyro_w * dt;

    P_.block<3, 3>(0, 0).diagonal().array() += 0.25 * var_v * dt * dt;
    P_.block<3, 3>(3, 3).diagonal().array() += var_v;
    P_.block<3, 3>(6, 6).diagonal().array() += var_th;
    P_.block<3, 3>(9, 9).diagonal().array() += var_ba;
    P_.block<3, 3>(12, 12).diagonal().array() += var_bg;
    P_ = 0.5 * (P_ + P_.transpose());
  }

  // Barometer altitude update (m = 1)
  bool UpdateBaro(double alt_m, double* out_chi2 = nullptr) noexcept {
    Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
    H(0, 2) = 1.0;
    Eigen::Matrix<double, 1, 1> r;
    r(0, 0) = alt_m - p_.z();
    Eigen::Matrix<double, 1, 1> R_meas;
    R_meas(0, 0) = params_.sigma_baro_m * params_.sigma_baro_m;
    const bool accepted = GenericUpdate<1>(H, r, R_meas, params_.gate_baro_chi2, out_chi2);
    if (!accepted) ++baro_rejected_;
    return accepted;
  }

  // 3-Axis Magnetometer update (m = 3) with Mahalanobis anomaly rejection
  bool UpdateMag(const Vec3& mag_body, double* out_chi2 = nullptr) noexcept {
    const double norm = mag_body.norm();
    if (norm < 1e-6) {
      ++mag_rejected_;
      return false;
    }
    const Vec3 z = mag_body / norm;
    const Vec3 m_pred = q_.toRotationMatrix().transpose() * params_.mag_field_w.normalized();

    Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
    H.block<3, 3>(0, 6) = Skew(m_pred);
    const Vec3 r = z - m_pred;
    const Mat3 R_meas = Mat3::Identity() * (params_.sigma_mag * params_.sigma_mag);

    const bool accepted = GenericUpdate<3>(H, r, R_meas, params_.gate_mag_chi2, out_chi2);
    if (!accepted) ++mag_rejected_;
    return accepted;
  }

  // Visual Odometry position + velocity aiding update (m = 6)
  bool UpdateVo(const Vec3& pos_m,
                const Vec3& vel_m_s,
                double* out_chi2 = nullptr,
                bool bypass_gate = false) noexcept {
    Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
    H.block<3, 3>(0, 0) = Mat3::Identity();
    H.block<3, 3>(3, 3) = Mat3::Identity();

    Eigen::Matrix<double, 6, 1> r;
    r.head<3>() = pos_m - p_;
    r.tail<3>() = vel_m_s - v_;

    Eigen::Matrix<double, 6, 6> R_meas = Eigen::Matrix<double, 6, 6>::Zero();
    R_meas.block<3, 3>(0, 0) = Mat3::Identity() * (params_.sigma_vo_pos_m * params_.sigma_vo_pos_m);
    R_meas.block<3, 3>(3, 3) =
        Mat3::Identity() * (params_.sigma_vo_vel_m_s * params_.sigma_vo_vel_m_s);

    const double gate = bypass_gate ? 1e9 : params_.gate_vo_chi2;
    const bool accepted = GenericUpdate<6>(H, r, R_meas, gate, out_chi2);
    if (!accepted) ++vo_rejected_;
    return accepted;
  }

  [[nodiscard]] const Vec3& Position() const noexcept { return p_; }
  [[nodiscard]] const Vec3& Velocity() const noexcept { return v_; }
  [[nodiscard]] const Eigen::Quaterniond& Quaternion() const noexcept { return q_; }
  [[nodiscard]] const Vec3& AccelBias() const noexcept { return ba_; }
  [[nodiscard]] const Vec3& GyroBias() const noexcept { return bg_; }
  [[nodiscard]] const Mat15& Covariance() const noexcept { return P_; }

  [[nodiscard]] double AttitudeStdDeg() const noexcept {
    const double tr = std::max(0.0, P_.block<3, 3>(6, 6).trace());
    return std::sqrt(tr) * (180.0 / std::numbers::pi);
  }

  [[nodiscard]] std::array<double, 3> EulerDeg() const noexcept {
    const Mat3 R = q_.toRotationMatrix();
    const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
    const double roll = std::atan2(R(2, 1), R(2, 2));
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    constexpr double kRadToDeg = 180.0 / std::numbers::pi;
    return {roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg};
  }

  [[nodiscard]] uint32_t BaroRejected() const noexcept { return baro_rejected_; }
  [[nodiscard]] uint32_t MagRejected() const noexcept { return mag_rejected_; }
  [[nodiscard]] uint32_t VoRejected() const noexcept { return vo_rejected_; }

 private:
  template <int M>
  bool GenericUpdate(const Eigen::Matrix<double, M, 15>& H,
                     const Eigen::Matrix<double, M, 1>& r,
                     const Eigen::Matrix<double, M, M>& R_meas,
                     double chi2_gate,
                     double* out_chi2) noexcept {
    const Eigen::Matrix<double, M, M> S = H * P_ * H.transpose() + R_meas;
    const Eigen::Matrix<double, 15, M> PHt = P_ * H.transpose();
    Eigen::Matrix<double, 15, M> K;
    double chi2 = 0.0;

    if constexpr (M == 1) {
      const double s_val = S(0, 0);
      if (!std::isfinite(s_val) || s_val <= 1e-12) {
        return false;
      }
      const double inv_s = 1.0 / s_val;
      chi2 = r(0, 0) * r(0, 0) * inv_s;
      if (out_chi2 != nullptr) *out_chi2 = chi2;
      if (!std::isfinite(chi2) || chi2 > chi2_gate) {
        return false;
      }
      K = PHt * inv_s;
    } else {
      const Eigen::LDLT<Eigen::Matrix<double, M, M>> ldlt(S);
      if (ldlt.info() != Eigen::Success) {
        return false;
      }
      const Eigen::Matrix<double, M, 1> S_inv_r = ldlt.solve(r);
      chi2 = r.dot(S_inv_r);
      if (out_chi2 != nullptr) *out_chi2 = chi2;
      if (!std::isfinite(chi2) || chi2 > chi2_gate) {
        return false;
      }
      const Eigen::Matrix<double, M, 15> HP = PHt.transpose();
      const Eigen::Matrix<double, M, 15> S_inv_HP = ldlt.solve(HP);
      K = S_inv_HP.transpose();
    }

    const Vec15 dx = K * r;

    // Numerically stable Joseph-form covariance update
    const Mat15 I_KH = Mat15::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();

    // Manifold injection
    p_ += dx.segment<3>(0);
    v_ += dx.segment<3>(3);
    const Vec3 dtheta = dx.segment<3>(6);
    q_ = (q_ * ExpSo3(dtheta)).normalized();
    ba_ += dx.segment<3>(9);
    bg_ += dx.segment<3>(12);

    // Error-state reset Jacobian G = diag(I6, I3 - 0.5*[dtheta]_x, I6)
    Mat15 G = Mat15::Identity();
    G.block<3, 3>(6, 6) = Mat3::Identity() - 0.5 * Skew(dtheta);
    P_ = G * P_ * G.transpose();
    P_ = 0.5 * (P_ + P_.transpose());
    return true;
  }

  EskfParams params_;
  Vec3 p_ = Vec3::Zero();
  Vec3 v_ = Vec3::Zero();
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Vec3 ba_ = Vec3::Zero();
  Vec3 bg_ = Vec3::Zero();
  Mat15 P_ = Mat15::Identity();
  double noise_scale_ = 1.0;

  uint32_t baro_rejected_ = 0;
  uint32_t mag_rejected_ = 0;
  uint32_t vo_rejected_ = 0;
};

}  // namespace aeroedge::fusion
