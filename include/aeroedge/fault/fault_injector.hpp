#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>

#include "aeroedge/common/types.hpp"

namespace aeroedge::fault {

enum class FaultScenario : uint8_t {
  kNone = 0,
  kF1BladeChipSurge = 1,      // +12 dB surge at 164 Hz + 328 Hz starting t = 10 s
  kF2DynamicRpmSweep = 2,     // Harmonic chirp 110 Hz -> 210 Hz over t = [5 s, 15 s]
  kF3PacketDropBurst = 3,     // 5% random drops + 20 ms contiguous burst at t = 15 s
  kF4SensorFreeze = 4,        // 100 ms frozen constant IMU sample at t = 12 s
  kF5BiasJumpAndMagFault = 5, // +0.15 rad/s gyro bias jump + 3x mag disturbance at t = 14 s
};

inline const char* FaultScenarioName(FaultScenario sc) noexcept {
  switch (sc) {
    case FaultScenario::kNone: return "NOMINAL";
    case FaultScenario::kF1BladeChipSurge: return "F1_BLADE_CHIP_SURGE";
    case FaultScenario::kF2DynamicRpmSweep: return "F2_DYNAMIC_RPM_SWEEP";
    case FaultScenario::kF3PacketDropBurst: return "F3_PACKET_DROP_BURST";
    case FaultScenario::kF4SensorFreeze: return "F4_SENSOR_FREEZE";
    case FaultScenario::kF5BiasJumpAndMagFault: return "F5_BIAS_JUMP_MAG_FAULT";
  }
  return "UNKNOWN";
}

// Deterministic fault-injection engine implementing scenarios F1..F5 from docs/BENCHMARK_PLAN.md
class FaultInjector {
 public:
  explicit FaultInjector(FaultScenario scenario = FaultScenario::kNone, uint32_t seed = 9001U)
      : scenario_(scenario), rng_(seed), uni_(0.0, 1.0) {}

  void Reset(FaultScenario scenario, uint32_t seed = 9001U) noexcept {
    scenario_ = scenario;
    rng_.seed(seed);
    bias_step_applied_ = false;
    freeze_active_ = false;
    frozen_imu_ = ImuSample{};
  }

  // Returns (vib_freq_override_hz, vib_amp_scale) for SIL step at time t_s
  void GetVibrationProfile(double t_s, double& freq_hz, double& amp_scale) const noexcept {
    freq_hz = -1.0;  // use SIL default (148.44 Hz)
    amp_scale = 1.0;
    if (scenario_ == FaultScenario::kF1BladeChipSurge && t_s >= 10.0) {
      freq_hz = 164.0625;  // Bin 21 (+8 dB amplitude / +16 dB energy blade-chip surge, ~8.2 g)
      amp_scale = 2.5;
    } else if (scenario_ == FaultScenario::kF2DynamicRpmSweep) {
      if (t_s < 5.0) {
        freq_hz = 110.0;
      } else if (t_s <= 15.0) {
        freq_hz = 110.0 + 10.0 * (t_s - 5.0);  // 110 -> 210 Hz linear chirp
      } else {
        freq_hz = 210.0;
      }
      amp_scale = 1.3;
    }
  }

  // Returns true once at t >= 14 s for F5 to trigger a sudden true gyro bias step
  bool ShouldApplyBiasJump(double t_s) noexcept {
    if (scenario_ == FaultScenario::kF5BiasJumpAndMagFault && !bias_step_applied_ && t_s >= 14.0) {
      bias_step_applied_ = true;
      return true;
    }
    return false;
  }

  // Mutates sensor packet in-place according to F3/F4/F5 profiles
  void ApplyToPacket(double t_s, ImuFramePacket& pkt) noexcept {
    if (scenario_ == FaultScenario::kF3PacketDropBurst) {
      // 20 ms contiguous dropout at [15.00, 15.02] + 5% random drops after t=8 s
      if ((t_s >= 15.0 && t_s < 15.02) || (t_s >= 8.0 && t_s < 18.0 && uni_(rng_) < 0.05)) {
        pkt.valid_frame = false;
        return;
      }
    }

    if (scenario_ == FaultScenario::kF4SensorFreeze) {
      if (t_s >= 12.0 && t_s < 12.10) {
        if (!freeze_active_) {
          freeze_active_ = true;
          frozen_imu_ = pkt.raw_imu;
        }
        pkt.raw_imu.gyro_rad_s = frozen_imu_.gyro_rad_s;
        pkt.raw_imu.accel_m_s2 = frozen_imu_.accel_m_s2;
      } else {
        freeze_active_ = false;
      }
    }

    if (scenario_ == FaultScenario::kF5BiasJumpAndMagFault) {
      // Severe 3x magnetic disturbance during [14.0, 18.0] s
      if (t_s >= 14.0 && t_s <= 18.0 && pkt.aux_mag.type == AuxType::kMag) {
        pkt.aux_mag.mag_body[0] += 1.8;
        pkt.aux_mag.mag_body[1] -= 1.4;
        pkt.aux_mag.mag_body[2] += 1.2;
      }
    }
  }

 private:
  FaultScenario scenario_;
  std::mt19937 rng_;
  std::uniform_real_distribution<double> uni_;
  bool bias_step_applied_ = false;
  bool freeze_active_ = false;
  ImuSample frozen_imu_{};
};

// 5-State Fault Detection & Safe-Degradation FSM (zero heap allocation, RT-safe).
class SafetyFsm {
 public:
  struct Decision {
    SafetyState state = SafetyState::kNominal;
    double imu_noise_scale = 1.0;
    bool skip_imu_predict = false;
    bool request_notch_retune = false;
    bool request_bias_cov_inflate = false;
    double target_notch_f0_hz = 148.4375;
  };

  void Reset() noexcept {
    state_ = SafetyState::kNominal;
    last_ts_ns_ = 0;
    has_prev_sample_ = false;
    prev_gyro_ = {0.0, 0.0, 0.0};
    freeze_streak_ = 0;
    healthy_streak_ = 0;
    high_vib_windows_ = 0;
    mag_reject_streak_ = 0;
    last_window_seq_ = 0;
    last_tuned_bin_ = 0;
  }

  Decision Step(const ImuFramePacket& pkt,
                double attitude_std_deg,
                bool mag_was_rejected,
                uint32_t high_vib_energy_thresh) noexcept {
    Decision d{};
    d.state = state_;

    // 1. Check IMU packet dropout / timestamp gap (> 2.5 ms at 1 kHz)
    bool packet_gap = false;
    if (!pkt.valid_frame) {
      packet_gap = true;
      d.skip_imu_predict = true;
    } else if (has_prev_sample_ && pkt.raw_imu.timestamp_ns > last_ts_ns_ + 2'500'000ULL) {
      packet_gap = true;
    }

    // 2. Check IMU sensor freeze (zero-delta across consecutive valid frames)
    bool sensor_frozen = false;
    if (pkt.valid_frame) {
      if (has_prev_sample_) {
        const double dg =
            std::abs(pkt.raw_imu.gyro_rad_s[0] - prev_gyro_[0]) +
            std::abs(pkt.raw_imu.gyro_rad_s[1] - prev_gyro_[1]) +
            std::abs(pkt.raw_imu.gyro_rad_s[2] - prev_gyro_[2]);
        if (dg < 1e-12) {
          ++freeze_streak_;
        } else {
          freeze_streak_ = 0;
        }
      }
      prev_gyro_ = pkt.raw_imu.gyro_rad_s;
      last_ts_ns_ = pkt.raw_imu.timestamp_ns;
      has_prev_sample_ = true;

      if (freeze_streak_ >= 8U) {
        sensor_frozen = true;
        d.skip_imu_predict = true;
      }
    }

    // 3. Track Mahalanobis outlier rejection streak (e.g., mag/bias anomaly)
    if (pkt.aux_mag.type == AuxType::kMag) {
      if (mag_was_rejected) {
        ++mag_reject_streak_;
      } else {
        mag_reject_streak_ = 0;
      }
    }

    // 4. Process PL Goertzel spectral window updates & vibration anomaly IRQ
    bool high_vib = pkt.pl_status.vibration_fault_latched ||
                    (pkt.pl_status.peak_energy_q24_8 > high_vib_energy_thresh);
    if (pkt.pl_status.window_ready && pkt.pl_status.window_seq != last_window_seq_) {
      last_window_seq_ = pkt.pl_status.window_seq;
      if (pkt.pl_status.peak_bin != last_tuned_bin_ && pkt.pl_status.peak_energy_q24_8 > 25000U) {
        d.request_notch_retune = true;
        d.target_notch_f0_hz = pkt.pl_status.peak_freq_hz;
        last_tuned_bin_ = pkt.pl_status.peak_bin;
      }
      if (high_vib) {
        ++high_vib_windows_;
      } else {
        high_vib_windows_ = 0;
      }
    }

    // 5. State transitions
    if (attitude_std_deg > 10.0) {
      state_ = SafetyState::kSafeHold;
      healthy_streak_ = 0;
    } else if (packet_gap || sensor_frozen || mag_reject_streak_ >= 3U) {
      state_ = SafetyState::kDegradedSensorFault;
      healthy_streak_ = 0;
      if (mag_reject_streak_ == 3U) {
        d.request_bias_cov_inflate = true;
      }
    } else if (high_vib) {
      healthy_streak_ = 0;
      state_ = (high_vib_windows_ >= 4U) ? SafetyState::kDegradedHighVib
                                         : SafetyState::kVibrationAdapting;
    } else {
      ++healthy_streak_;
      const uint32_t recover_ticks =
          (state_ == SafetyState::kVibrationAdapting) ? 200U : 500U;
      if (state_ != SafetyState::kNominal && healthy_streak_ >= recover_ticks) {
        state_ = SafetyState::kNominal;
        healthy_streak_ = 0;
      }
    }

    d.state = state_;
    switch (state_) {
      case SafetyState::kNominal:
        d.imu_noise_scale = 1.0;
        break;
      case SafetyState::kVibrationAdapting:
        d.imu_noise_scale = 2.0;
        break;
      case SafetyState::kDegradedHighVib:
        d.imu_noise_scale = 4.5;
        break;
      case SafetyState::kDegradedSensorFault:
        d.imu_noise_scale = 3.0;
        break;
      case SafetyState::kSafeHold:
        d.imu_noise_scale = 8.0;
        break;
    }
    return d;
  }

  [[nodiscard]] SafetyState State() const noexcept { return state_; }

 private:
  SafetyState state_ = SafetyState::kNominal;
  uint64_t last_ts_ns_ = 0;
  bool has_prev_sample_ = false;
  std::array<double, 3> prev_gyro_{0.0, 0.0, 0.0};
  uint32_t freeze_streak_ = 0;
  uint32_t healthy_streak_ = 0;
  uint32_t high_vib_windows_ = 0;
  uint32_t mag_reject_streak_ = 0;
  uint16_t last_window_seq_ = 0;
  uint8_t last_tuned_bin_ = 0;
};

}  // namespace aeroedge::fault
