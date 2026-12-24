#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>

#include "aeroedge/common/types.hpp"

namespace aeroedge::sim {

struct SilConfig {
  double imu_fs_hz = 1000.0;
  double aux_fs_hz = 50.0;
  double duration_s = 25.0;
  uint32_t seed = 2026U;

  // Baseline unbalanced multirotor harmonic vibration (fundamental + 2nd harmonic)
  double base_vib_freq_hz = 148.4375;   // Near bin 19 (148.44 Hz)
  double base_vib_gyro_amp = 6.5;       // rad/s narrowband rotor harmonic (induces coning if unfiltered)
  double base_vib_accel_amp = 32.0;     // m/s^2 (~3.3 g rotor harmonic, induces sculling if unfiltered)
  double second_harmonic_ratio = 0.45;  // 2*f0 amplitude ratio

  // White sensor noise std dev
  double gyro_noise_std = 0.005;
  double accel_noise_std = 0.05;
  double baro_noise_std = 0.18;
  double mag_noise_std = 0.015;
  double vo_pos_noise_std = 0.04;
  double vo_vel_noise_std = 0.03;

  // True initial post-calibration residual IMU biases (unknown to ESKF)
  Eigen::Vector3d init_accel_bias{0.025, -0.020, 0.018};
  Eigen::Vector3d init_gyro_bias{0.006, -0.005, 0.004};
};

// 6-DoF analytical rigid-body UAV trajectory & synthetic IMU/Baro/Mag/VO generator.
// Produces exact ground-truth kinematics consistent with IMU specific force & body angular rates.
class UavDynamicsSil {
 public:
  explicit UavDynamicsSil(const SilConfig& cfg = SilConfig{})
      : cfg_(cfg), rng_(cfg.seed), normal_(0.0, 1.0) {
    Reset();
  }

  void Reset() {
    rng_.seed(cfg_.seed);
    step_idx_ = 0;
    vib_phase_ = 0.0;
    ba_true_ = cfg_.init_accel_bias;
    bg_true_ = cfg_.init_gyro_bias;
  }

  void AddGyroBiasStep(const Eigen::Vector3d& delta_bg) noexcept {
    bg_true_ += delta_bg;
  }

  void AddAccelBiasStep(const Eigen::Vector3d& delta_ba) noexcept {
    ba_true_ += delta_ba;
  }

  [[nodiscard]] double Dt() const noexcept { return 1.0 / cfg_.imu_fs_hz; }
  [[nodiscard]] uint32_t TotalSteps() const noexcept {
    return static_cast<uint32_t>(std::llround(cfg_.duration_s * cfg_.imu_fs_hz));
  }

  // Generates next 1000 Hz IMU + 50 Hz Baro/Mag/VO + exact truth state.
  // Optional vibration frequency/amplitude overrides allow dynamic chirp & blade-chip fault injection.
  ImuFramePacket Step(double vib_freq_override_hz = -1.0,
                      double vib_amp_scale = 1.0) {
    const double dt = Dt();
    const double t = static_cast<double>(step_idx_) * dt;
    const uint64_t ts_ns = static_cast<uint64_t>(std::llround(t * 1e9));

    // Smooth agile figure-8 + altitude climb/descent trajectory
    constexpr double kWx = 0.35;  // rad/s
    constexpr double kWy = 0.70;  // rad/s (figure-8)
    constexpr double kWz = 0.25;

    const Eigen::Vector3d pos(
        6.0 * std::sin(kWx * t),
        3.0 * std::sin(kWy * t),
        10.0 + 2.0 * (1.0 - std::cos(kWz * t)));
    const Eigen::Vector3d vel(
        6.0 * kWx * std::cos(kWx * t),
        3.0 * kWy * std::cos(kWy * t),
        2.0 * kWz * std::sin(kWz * t));
    const Eigen::Vector3d acc_w(
        -6.0 * kWx * kWx * std::sin(kWx * t),
        -3.0 * kWy * kWy * std::sin(kWy * t),
        2.0 * kWz * kWz * std::cos(kWz * t));

    // Smooth agile coupled roll/pitch/yaw maneuvers
    const double roll = 0.35 * std::sin(0.8 * t);
    const double pitch = 0.26 * std::cos(0.6 * t) - 0.26;
    const double yaw = 0.75 * std::sin(0.40 * t);

    const double droll = 0.35 * 0.8 * std::cos(0.8 * t);
    const double dpitch = -0.26 * 0.6 * std::sin(0.6 * t);
    const double dyaw = 0.75 * 0.40 * std::cos(0.40 * t);

    const Eigen::Matrix3d R_bw =
        (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    const Eigen::Quaterniond q_bw(R_bw);

    // Exact body angular velocity from ZYX Euler rates
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const Eigen::Vector3d omega_b(
        droll - sp * dyaw,
        cr * dpitch + sr * cp * dyaw,
        -sr * dpitch + cr * cp * dyaw);

    // Specific force measured by accelerometer: f_b = R^T (a_w - g_w)
    const Eigen::Vector3d g_w(0.0, 0.0, -9.80665);
    const Eigen::Vector3d f_b = R_bw.transpose() * (acc_w - g_w);

    // Rotor harmonic vibration phase integration (continuous phase during chirps!)
    const double f_vib =
        (vib_freq_override_hz > 0.0) ? vib_freq_override_hz : cfg_.base_vib_freq_hz;
    vib_phase_ += 2.0 * std::numbers::pi * f_vib * dt;
    if (vib_phase_ > 2.0 * std::numbers::pi * 1e6) {
      vib_phase_ = std::fmod(vib_phase_, 2.0 * std::numbers::pi);
    }

    // Realistic multirotor quadrature-phase harmonics across axes -> induces
    // physical gyro coning and accelerometer sculling error if left unfiltered!
    const double gx_vib = vib_amp_scale * cfg_.base_vib_gyro_amp *
                          (std::sin(vib_phase_) + cfg_.second_harmonic_ratio * std::sin(2.0 * vib_phase_));
    const double gy_vib = vib_amp_scale * cfg_.base_vib_gyro_amp * 0.9 *
                          (std::cos(vib_phase_) + cfg_.second_harmonic_ratio * std::cos(2.0 * vib_phase_));
    const double gz_vib = vib_amp_scale * cfg_.base_vib_gyro_amp * 0.65 *
                          (std::sin(vib_phase_ + 0.9) + cfg_.second_harmonic_ratio * std::sin(2.0 * vib_phase_ + 0.5));

    const double ax_vib = vib_amp_scale * cfg_.base_vib_accel_amp *
                          (std::sin(vib_phase_ + 0.3) + cfg_.second_harmonic_ratio * std::sin(2.0 * vib_phase_));
    const double ay_vib = vib_amp_scale * cfg_.base_vib_accel_amp * 0.85 *
                          (std::cos(vib_phase_ + 0.3) + cfg_.second_harmonic_ratio * std::cos(2.0 * vib_phase_));
    const double az_vib = vib_amp_scale * cfg_.base_vib_accel_amp * 0.75 *
                          (std::sin(vib_phase_ + 1.1) + cfg_.second_harmonic_ratio * std::sin(2.0 * vib_phase_));

    // Slow random walk on true biases
    ba_true_ += Eigen::Vector3d(normal_(rng_), normal_(rng_), normal_(rng_)) *
                (0.0005 * std::sqrt(dt));
    bg_true_ += Eigen::Vector3d(normal_(rng_), normal_(rng_), normal_(rng_)) *
                (0.0001 * std::sqrt(dt));

    ImuFramePacket pkt{};
    pkt.valid_frame = true;
    pkt.raw_imu.timestamp_ns = ts_ns;
    pkt.raw_imu.seq = step_idx_;

    const Eigen::Vector3d gyro_vib_vec(gx_vib, gy_vib, gz_vib);
    const Eigen::Vector3d accel_vib_vec(ax_vib, ay_vib, az_vib);

    for (int i = 0; i < 3; ++i) {
      pkt.raw_imu.gyro_rad_s[static_cast<std::size_t>(i)] =
          omega_b[i] + bg_true_[i] + gyro_vib_vec[i] + cfg_.gyro_noise_std * normal_(rng_);
      pkt.raw_imu.accel_m_s2[static_cast<std::size_t>(i)] =
          f_b[i] + ba_true_[i] + accel_vib_vec[i] + cfg_.accel_noise_std * normal_(rng_);
    }
    pkt.filtered_imu = pkt.raw_imu;

    // 50 Hz aiding sensors (every 20 IMU steps)
    const uint32_t aux_div =
        std::max(1U, static_cast<uint32_t>(std::llround(cfg_.imu_fs_hz / cfg_.aux_fs_hz)));
    if (step_idx_ > 0 && (step_idx_ % aux_div) == 0U) {
      pkt.aux_baro.type = AuxType::kBaro;
      pkt.aux_baro.timestamp_ns = ts_ns;
      pkt.aux_baro.baro_alt_m = pos.z() + cfg_.baro_noise_std * normal_(rng_);

      const Eigen::Vector3d mag_w = Eigen::Vector3d(0.68, 0.0, -0.733).normalized();
      const Eigen::Vector3d mag_b =
          R_bw.transpose() * mag_w +
          Eigen::Vector3d(normal_(rng_), normal_(rng_), normal_(rng_)) * cfg_.mag_noise_std;
      pkt.aux_mag.type = AuxType::kMag;
      pkt.aux_mag.timestamp_ns = ts_ns;
      pkt.aux_mag.mag_body = {mag_b.x(), mag_b.y(), mag_b.z()};

      pkt.aux_vo.type = AuxType::kVo;
      pkt.aux_vo.timestamp_ns = ts_ns;
      for (int i = 0; i < 3; ++i) {
        pkt.aux_vo.vo_pos_m[static_cast<std::size_t>(i)] =
            pos[i] + cfg_.vo_pos_noise_std * normal_(rng_);
        pkt.aux_vo.vo_vel_m_s[static_cast<std::size_t>(i)] =
            vel[i] + cfg_.vo_vel_noise_std * normal_(rng_);
      }
    }

    // Ground truth snapshot
    constexpr double kRadToDeg = 180.0 / std::numbers::pi;
    pkt.truth.pos_m = {pos.x(), pos.y(), pos.z()};
    pkt.truth.vel_m_s = {vel.x(), vel.y(), vel.z()};
    pkt.truth.quat_wxyz = {q_bw.w(), q_bw.x(), q_bw.y(), q_bw.z()};
    pkt.truth.euler_deg = {roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg};
    pkt.truth.gyro_bias = {bg_true_.x(), bg_true_.y(), bg_true_.z()};
    pkt.truth.accel_bias = {ba_true_.x(), ba_true_.y(), ba_true_.z()};
    pkt.truth.injected_vib_freq_hz = f_vib;

    ++step_idx_;
    return pkt;
  }

 private:
  SilConfig cfg_;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_;
  uint32_t step_idx_ = 0;
  double vib_phase_ = 0.0;
  Eigen::Vector3d ba_true_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg_true_ = Eigen::Vector3d::Zero();
};

}  // namespace aeroedge::sim
