#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace aeroedge {

// ---------------------------------------------------------------------------
// Fixed-point conversion utilities matching rtl/ and docs/MATH_SPEC.md
// ---------------------------------------------------------------------------
inline constexpr int32_t kQ8_15Min = -(1 << 23);
inline constexpr int32_t kQ8_15Max = (1 << 23) - 1;
inline constexpr double kQ8_15Scale = static_cast<double>(1 << 15);
inline constexpr double kQ2_22Scale = static_cast<double>(1 << 22);

inline int32_t ToQ8_15(double val) noexcept {
  const long long scaled = std::llround(val * kQ8_15Scale);
  if (scaled > kQ8_15Max) return kQ8_15Max;
  if (scaled < kQ8_15Min) return kQ8_15Min;
  return static_cast<int32_t>(scaled);
}

inline double FromQ8_15(int32_t q) noexcept {
  // Sign-extend 24-bit value if caller passes raw lower 24 bits.
  const int32_t sext = (q << 8) >> 8;
  return static_cast<double>(sext) / kQ8_15Scale;
}

inline int32_t ToQ2_22(double val) noexcept {
  constexpr int32_t kMin = -(1 << 24);
  constexpr int32_t kMax = (1 << 24) - 1;
  const long long scaled = std::llround(val * kQ2_22Scale);
  if (scaled > kMax) return kMax;
  if (scaled < kMin) return kMin;
  return static_cast<int32_t>(scaled);
}

inline double FromQ2_22(int32_t q) noexcept {
  const int32_t sext = (q << 7) >> 7;
  return static_cast<double>(sext) / kQ2_22Scale;
}

// ---------------------------------------------------------------------------
// Core POD types (trivially copyable for zero-copy lock-free SPSC queues)
// ---------------------------------------------------------------------------
struct ImuSample {
  uint64_t timestamp_ns = 0;
  uint32_t seq = 0;
  uint32_t flags = 0;
  std::array<double, 3> gyro_rad_s{0.0, 0.0, 0.0};
  std::array<double, 3> accel_m_s2{0.0, 0.0, 0.0};
};

enum class AuxType : uint8_t {
  kNone = 0,
  kBaro = 1,
  kMag = 2,
  kVo = 3,
};

struct AuxMeasurement {
  AuxType type = AuxType::kNone;
  uint64_t timestamp_ns = 0;
  double baro_alt_m = 0.0;
  std::array<double, 3> mag_body{0.0, 0.0, 0.0};
  std::array<double, 3> vo_pos_m{0.0, 0.0, 0.0};
  std::array<double, 3> vo_vel_m_s{0.0, 0.0, 0.0};
};

struct PlStatusSnapshot {
  uint8_t peak_bin = 4;
  uint8_t saturation_count = 0;
  bool vibration_fault_latched = false;
  bool window_ready = false;
  uint16_t window_seq = 0;
  uint32_t peak_energy_q24_8 = 0;
  uint32_t total_energy_q24_8 = 0;
  uint64_t hw_timestamp_cycles = 0;
  uint32_t frame_latency_cycles = 0;
  double peak_freq_hz = 31.25;
};

struct TruthState {
  std::array<double, 3> pos_m{0.0, 0.0, 0.0};
  std::array<double, 3> vel_m_s{0.0, 0.0, 0.0};
  std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> euler_deg{0.0, 0.0, 0.0};
  std::array<double, 3> gyro_bias{0.0, 0.0, 0.0};
  std::array<double, 3> accel_bias{0.0, 0.0, 0.0};
  double injected_vib_freq_hz = 0.0;
};

enum class SafetyState : uint8_t {
  kNominal = 0,
  kVibrationAdapting = 1,
  kDegradedHighVib = 2,
  kDegradedSensorFault = 3,
  kSafeHold = 4,
};

inline const char* SafetyStateName(SafetyState s) noexcept {
  switch (s) {
    case SafetyState::kNominal: return "NOMINAL";
    case SafetyState::kVibrationAdapting: return "VIBRATION_ADAPTING";
    case SafetyState::kDegradedHighVib: return "DEGRADED_HIGH_VIB";
    case SafetyState::kDegradedSensorFault: return "DEGRADED_SENSOR_FAULT";
    case SafetyState::kSafeHold: return "SAFE_HOLD";
  }
  return "UNKNOWN";
}

struct alignas(64) ImuFramePacket {
  ImuSample raw_imu{};
  ImuSample filtered_imu{};
  AuxMeasurement aux_baro{};
  AuxMeasurement aux_mag{};
  AuxMeasurement aux_vo{};
  PlStatusSnapshot pl_status{};
  TruthState truth{};
  uint64_t enqueue_ns = 0;
  bool valid_frame = true;
};

struct TelemetryRecord {
  double sim_time_s = 0.0;
  uint32_t seq = 0;
  uint64_t dispatch_latency_ns = 0;
  uint64_t compute_latency_ns = 0;
  uint64_t total_latency_ns = 0;
  uint32_t pl_cycles = 0;
  double raw_gyro_x = 0.0;
  double filt_gyro_x = 0.0;
  double truth_roll_deg = 0.0;
  double truth_pitch_deg = 0.0;
  double truth_yaw_deg = 0.0;
  double est_roll_deg = 0.0;
  double est_pitch_deg = 0.0;
  double est_yaw_deg = 0.0;
  double pos_err_m = 0.0;
  double vel_err_m_s = 0.0;
  double att_err_deg = 0.0;
  double est_bg_x = 0.0;
  double truth_bg_x = 0.0;
  double pl_peak_freq_hz = 0.0;
  double injected_vib_freq_hz = 0.0;
  uint32_t pl_peak_energy = 0;
  bool pl_fault_irq = false;
  SafetyState safety_state = SafetyState::kNominal;
  uint32_t mag_rejected_count = 0;
};

static_assert(std::is_trivially_copyable_v<ImuFramePacket>,
              "ImuFramePacket must be trivially copyable for lock-free zero-copy IPC");
static_assert(std::is_trivially_copyable_v<TelemetryRecord>,
              "TelemetryRecord must be trivially copyable for lock-free zero-copy IPC");

}  // namespace aeroedge
