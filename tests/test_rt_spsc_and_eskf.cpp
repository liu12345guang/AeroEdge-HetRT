#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <thread>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/fault/fault_injector.hpp"
#include "aeroedge/fusion/eskf.hpp"
#include "aeroedge/rt/spsc_ring_buffer.hpp"
#include "aeroedge/sim/uav_dynamics_sil.hpp"

namespace {

using aeroedge::AuxType;
using aeroedge::ImuFramePacket;
using aeroedge::SafetyState;
using aeroedge::dsp::CascadedNotch6ChFloat;
using aeroedge::dsp::DesignNotch;
using aeroedge::fault::FaultInjector;
using aeroedge::fault::FaultScenario;
using aeroedge::fault::SafetyFsm;
using aeroedge::fusion::Eskf;
using aeroedge::rt::SpscRingBuffer;
using aeroedge::sim::SilConfig;
using aeroedge::sim::UavDynamicsSil;

TEST(SpscRingBufferTest, MultiThreadedStressFifoZeroLossTsanClean) {
  SpscRingBuffer<uint64_t, 1024> rb;
  constexpr uint64_t kCount = 200'000ULL;

  std::thread producer([&]() {
    for (uint64_t i = 0; i < kCount; ++i) {
      while (!rb.TryPush(i)) {
        std::this_thread::yield();
      }
    }
  });

  uint64_t expected = 0;
  std::thread consumer([&]() {
    uint64_t val = 0;
    while (expected < kCount) {
      if (rb.TryPop(val)) {
        ASSERT_EQ(val, expected);
        ++expected;
      } else {
        std::this_thread::yield();
      }
    }
  });

  producer.join();
  consumer.join();
  EXPECT_EQ(expected, kCount);
}

TEST(EskfAndFaultTest, NominalNotchedAttitudeRmseUnderHalfDegree) {
  SilConfig sil_cfg;
  sil_cfg.duration_s = 10.0;
  UavDynamicsSil sil(sil_cfg);

  CascadedNotch6ChFloat notch;
  notch.SetStageCoeffs(0, DesignNotch(1000.0, sil_cfg.base_vib_freq_hz, 8.0));
  notch.SetStageCoeffs(1, DesignNotch(1000.0, 2.0 * sil_cfg.base_vib_freq_hz, 8.0));

  Eskf eskf;
  const auto p0 = sil.Step();
  eskf.Reset(Eigen::Vector3d(p0.truth.pos_m[0], p0.truth.pos_m[1], p0.truth.pos_m[2]),
             Eigen::Vector3d(p0.truth.vel_m_s[0], p0.truth.vel_m_s[1], p0.truth.vel_m_s[2]),
             Eigen::Quaterniond(p0.truth.quat_wxyz[0], p0.truth.quat_wxyz[1],
                                p0.truth.quat_wxyz[2], p0.truth.quat_wxyz[3]));

  double sq_att_err = 0.0;
  int eval_cnt = 0;

  for (uint32_t k = 1; k < sil.TotalSteps(); ++k) {
    auto pkt = sil.Step();
    const std::array<double, 6> raw{
        pkt.raw_imu.gyro_rad_s[0],  pkt.raw_imu.gyro_rad_s[1],  pkt.raw_imu.gyro_rad_s[2],
        pkt.raw_imu.accel_m_s2[0],  pkt.raw_imu.accel_m_s2[1],  pkt.raw_imu.accel_m_s2[2],
    };
    const auto filt = notch.ProcessFrame(raw);
    pkt.filtered_imu.gyro_rad_s = {filt[0], filt[1], filt[2]};
    pkt.filtered_imu.accel_m_s2 = {filt[3], filt[4], filt[5]};

    eskf.Predict(pkt.filtered_imu, sil.Dt());
    if (pkt.aux_baro.type == AuxType::kBaro) eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
    if (pkt.aux_mag.type == AuxType::kMag) {
      eskf.UpdateMag(Eigen::Vector3d(pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1],
                                     pkt.aux_mag.mag_body[2]));
    }
    if (pkt.aux_vo.type == AuxType::kVo) {
      eskf.UpdateVo(
          Eigen::Vector3d(pkt.aux_vo.vo_pos_m[0], pkt.aux_vo.vo_pos_m[1], pkt.aux_vo.vo_pos_m[2]),
          Eigen::Vector3d(pkt.aux_vo.vo_vel_m_s[0], pkt.aux_vo.vo_vel_m_s[1],
                          pkt.aux_vo.vo_vel_m_s[2]));
    }

    if (k >= 1000U) {
      const Eigen::Quaterniond q_true(pkt.truth.quat_wxyz[0], pkt.truth.quat_wxyz[1],
                                      pkt.truth.quat_wxyz[2], pkt.truth.quat_wxyz[3]);
      const double ang_deg = q_true.angularDistance(eskf.Quaternion()) * (180.0 / std::numbers::pi);
      sq_att_err += ang_deg * ang_deg;
      ++eval_cnt;
    }
  }

  const double att_rmse_deg = std::sqrt(sq_att_err / static_cast<double>(eval_cnt));
  EXPECT_LT(att_rmse_deg, 0.5) << "Attitude RMSE=" << att_rmse_deg << " deg";
}

TEST(EskfAndFaultTest, F5MagAnomalyRejectionAndF4FreezeDetection) {
  // 1. Test F5 Mahalanobis rejection on 3x magnetic disturbance
  SilConfig cfg;
  cfg.duration_s = 17.0;
  UavDynamicsSil sil(cfg);
  FaultInjector inj(FaultScenario::kF5BiasJumpAndMagFault);
  CascadedNotch6ChFloat notch;
  notch.SetStageCoeffs(0, DesignNotch(1000.0, cfg.base_vib_freq_hz, 8.0));
  notch.SetStageCoeffs(1, DesignNotch(1000.0, 2.0 * cfg.base_vib_freq_hz, 8.0));

  Eskf eskf;
  SafetyFsm fsm;
  const auto p0 = sil.Step();
  eskf.Reset(Eigen::Vector3d(p0.truth.pos_m[0], p0.truth.pos_m[1], p0.truth.pos_m[2]),
             Eigen::Vector3d(p0.truth.vel_m_s[0], p0.truth.vel_m_s[1], p0.truth.vel_m_s[2]),
             Eigen::Quaterniond(p0.truth.quat_wxyz[0], p0.truth.quat_wxyz[1],
                                p0.truth.quat_wxyz[2], p0.truth.quat_wxyz[3]));

  uint32_t mag_injected_cnt = 0;
  uint32_t mag_rejected_during_fault = 0;
  uint32_t vo_reject_streak = 0;
  bool saw_degraded = false;

  for (uint32_t k = 1; k < sil.TotalSteps(); ++k) {
    const double t = static_cast<double>(k) * sil.Dt();
    if (inj.ShouldApplyBiasJump(t)) {
      sil.AddGyroBiasStep(Eigen::Vector3d(0.15, -0.08, 0.05));
    }
    auto pkt = sil.Step();
    inj.ApplyToPacket(t, pkt);

    const std::array<double, 6> raw{
        pkt.raw_imu.gyro_rad_s[0],  pkt.raw_imu.gyro_rad_s[1],  pkt.raw_imu.gyro_rad_s[2],
        pkt.raw_imu.accel_m_s2[0],  pkt.raw_imu.accel_m_s2[1],  pkt.raw_imu.accel_m_s2[2],
    };
    const auto filt = notch.ProcessFrame(raw);
    pkt.filtered_imu.gyro_rad_s = {filt[0], filt[1], filt[2]};
    pkt.filtered_imu.accel_m_s2 = {filt[3], filt[4], filt[5]};

    eskf.Predict(pkt.filtered_imu, sil.Dt());
    if (pkt.aux_baro.type == AuxType::kBaro) eskf.UpdateBaro(pkt.aux_baro.baro_alt_m);
    bool mag_rej = false;
    if (pkt.aux_mag.type == AuxType::kMag) {
      const bool ok = eskf.UpdateMag(Eigen::Vector3d(
          pkt.aux_mag.mag_body[0], pkt.aux_mag.mag_body[1], pkt.aux_mag.mag_body[2]));
      mag_rej = !ok;
      if (t >= 14.0 && t <= 18.0) {
        ++mag_injected_cnt;
        if (mag_rej) ++mag_rejected_during_fault;
      }
    }
    if (pkt.aux_vo.type == AuxType::kVo) {
      const Eigen::Vector3d vp(pkt.aux_vo.vo_pos_m[0], pkt.aux_vo.vo_pos_m[1],
                               pkt.aux_vo.vo_pos_m[2]);
      const Eigen::Vector3d vv(pkt.aux_vo.vo_vel_m_s[0], pkt.aux_vo.vo_vel_m_s[1],
                               pkt.aux_vo.vo_vel_m_s[2]);
      if (!eskf.UpdateVo(vp, vv)) {
        if (++vo_reject_streak >= 3U) {
          eskf.InflateBiasCovariance(0.08, 0.04, 0.03);
          (void)eskf.UpdateVo(vp, vv, nullptr, true);
          vo_reject_streak = 0;
        }
      } else {
        vo_reject_streak = 0;
      }
    }
    const auto dec = fsm.Step(pkt, eskf.AttitudeStdDeg(), mag_rej, 400000U);
    if (dec.request_bias_cov_inflate) {
      eskf.InflateBiasCovariance(0.06, 0.02, 0.01);
    }
    if (dec.state == SafetyState::kDegradedSensorFault) {
      saw_degraded = true;
    }
  }

  ASSERT_GT(mag_injected_cnt, 50U);
  const double reject_rate =
      static_cast<double>(mag_rejected_during_fault) / static_cast<double>(mag_injected_cnt);
  EXPECT_GT(reject_rate, 0.95) << "Mag outlier rejection rate=" << reject_rate;
  EXPECT_TRUE(saw_degraded);
  // Gyro bias estimate should track the +0.15 rad/s step within 0.04 rad/s after 3 s
  EXPECT_NEAR(eskf.GyroBias().x(), cfg.init_gyro_bias.x() + 0.15, 0.04);

  // 2. Test F4 sensor freeze detection triggers within <= 15 ms
  SafetyFsm fsm_freeze;
  ImuFramePacket frozen_pkt{};
  frozen_pkt.valid_frame = true;
  frozen_pkt.raw_imu.gyro_rad_s = {0.12, -0.05, 0.03};
  bool triggered = false;
  int trigger_ms = -1;
  for (uint64_t ms = 0; ms < 30U; ++ms) {
    frozen_pkt.raw_imu.timestamp_ns = ms * UINT64_C(1000000);
    const auto dec = fsm_freeze.Step(frozen_pkt, 0.5, false, 400000U);
    if (dec.state == SafetyState::kDegradedSensorFault) {
      triggered = true;
      trigger_ms = static_cast<int>(ms);
      break;
    }
  }
  EXPECT_TRUE(triggered);
  EXPECT_LE(trigger_ms, 15);
}

TEST(EskfAndFaultTest, SparseCovarianceMatchesDenseReference) {
  Eskf eskf;
  const Eigen::Quaterniond q0 = Eigen::Quaterniond(0.92, 0.15, -0.25, 0.26).normalized();
  eskf.Reset(Eigen::Vector3d(1.0, -2.0, 5.0), Eigen::Vector3d(0.5, 1.2, -0.3), q0,
             Eigen::Vector3d(0.04, -0.02, 0.01), Eigen::Vector3d(-0.01, 0.02, -0.015));

  const Eigen::Matrix<double, 15, 15> P0 = eskf.Covariance();
  aeroedge::ImuSample imu{};
  imu.accel_m_s2 = {0.4, -0.3, 10.2};
  imu.gyro_rad_s = {0.5, -0.4, 0.8};
  constexpr double kDt = 0.001;

  eskf.Predict(imu, kDt);

  // Build dense reference Fx * P0 * Fx^T + Qd
  const Eigen::Matrix3d R = q0.toRotationMatrix();
  const Eigen::Vector3d a_u = Eigen::Vector3d(0.4, -0.3, 10.2) - Eigen::Vector3d(0.04, -0.02, 0.01);
  const Eigen::Vector3d w_u = Eigen::Vector3d(0.5, -0.4, 0.8) - Eigen::Vector3d(-0.01, 0.02, -0.015);
  const Eigen::Quaterniond dq = Eskf::ExpSo3(w_u * kDt);

  Eigen::Matrix<double, 15, 15> Fx = Eigen::Matrix<double, 15, 15>::Identity();
  Fx.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * kDt;
  Fx.block<3, 3>(0, 6) = -0.5 * R * Eskf::Skew(a_u) * (kDt * kDt);
  Fx.block<3, 3>(0, 9) = -0.5 * R * (kDt * kDt);
  Fx.block<3, 3>(3, 6) = -R * Eskf::Skew(a_u) * kDt;
  Fx.block<3, 3>(3, 9) = -R * kDt;
  Fx.block<3, 3>(6, 6) = dq.toRotationMatrix().transpose();
  Fx.block<3, 3>(6, 12) = -(Eigen::Matrix3d::Identity() - 0.5 * Eskf::Skew(w_u * kDt)) * kDt;

  aeroedge::fusion::EskfParams p;
  Eigen::Matrix<double, 15, 15> P_ref = Fx * P0 * Fx.transpose();
  const double var_v = p.sigma_accel_n * p.sigma_accel_n * kDt * kDt;
  const double var_th = p.sigma_gyro_n * p.sigma_gyro_n * kDt * kDt;
  P_ref.block<3, 3>(0, 0).diagonal().array() += 0.25 * var_v * kDt * kDt;
  P_ref.block<3, 3>(3, 3).diagonal().array() += var_v;
  P_ref.block<3, 3>(6, 6).diagonal().array() += var_th;
  P_ref.block<3, 3>(9, 9).diagonal().array() += p.sigma_accel_w * p.sigma_accel_w * kDt;
  P_ref.block<3, 3>(12, 12).diagonal().array() += p.sigma_gyro_w * p.sigma_gyro_w * kDt;
  P_ref = 0.5 * (P_ref + P_ref.transpose());

  const double max_diff = (eskf.Covariance() - P_ref).cwiseAbs().maxCoeff();
  EXPECT_LT(max_diff, 1e-14) << "Sparse vs Dense covariance max diff=" << max_diff;
}

}  // namespace
