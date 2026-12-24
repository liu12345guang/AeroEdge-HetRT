#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

#include "aeroedge/common/types.hpp"

namespace aeroedge::dsp {

struct NotchCoeffs {
  double b0 = 1.0;
  double b1 = 0.0;
  double a2 = 0.0;
  int32_t b0_q2_22 = (1 << 22);
  int32_t b1_q2_22 = 0;
  int32_t a2_q2_22 = 0;
  bool bypass = true;
};

// Computes RBJ second-order notch filter independent coefficients (b2=b0, a1=b1)
// in both IEEE-754 float64 and hardware Q2.22 fixed-point.
inline NotchCoeffs DesignNotch(double fs_hz, double f0_hz, double q) noexcept {
  NotchCoeffs c{};
  if (f0_hz <= 10.0 || f0_hz >= 0.45 * fs_hz || q <= 0.5) {
    c.bypass = true;
    return c;
  }
  const double w0 = 2.0 * std::numbers::pi * f0_hz / fs_hz;
  const double alpha = std::sin(w0) / (2.0 * q);
  const double inv_a0 = 1.0 / (1.0 + alpha);
  c.b0 = inv_a0;
  c.b1 = -2.0 * std::cos(w0) * inv_a0;
  c.a2 = (1.0 - alpha) * inv_a0;
  c.b0_q2_22 = ToQ2_22(c.b0);
  c.b1_q2_22 = ToQ2_22(c.b1);
  c.a2_q2_22 = ToQ2_22(c.a2);
  c.bypass = false;
  return c;
}

// CPU float64 6-channel 2-stage cascaded 3-multiply TDF-II notch filter.
// Serves as both the golden mathematical reference and PS-only ablation B1.
class CascadedNotch6ChFloat {
 public:
  void Reset() noexcept {
    for (std::size_t s = 0; s < 2; ++s) {
      w1_[s].fill(0.0);
      w2_[s].fill(0.0);
    }
  }

  void SetStageCoeffs(std::size_t stage, const NotchCoeffs& c) noexcept {
    if (stage >= 2) return;
    const bool was_bypass = coeffs_[stage].bypass;
    coeffs_[stage] = c;
    if (was_bypass && !c.bypass) {
      w1_[stage].fill(0.0);
      w2_[stage].fill(0.0);
    }
  }

  std::array<double, 6> ProcessFrame(const std::array<double, 6>& in) noexcept {
    std::array<double, 6> cur = in;
    for (std::size_t s = 0; s < 2; ++s) {
      const auto& c = coeffs_[s];
      if (c.bypass) {
        w1_[s].fill(0.0);
        w2_[s].fill(0.0);
        continue;
      }
      for (std::size_t ch = 0; ch < 6; ++ch) {
        const double xn = cur[ch];
        const double p0 = c.b0 * xn;
        const double yn = p0 + w1_[s][ch];
        const double d = xn - yn;
        w1_[s][ch] = c.b1 * d + w2_[s][ch];
        w2_[s][ch] = p0 - c.a2 * yn;
        cur[ch] = yn;
      }
    }
    return cur;
  }

 private:
  std::array<NotchCoeffs, 2> coeffs_{};
  std::array<std::array<double, 6>, 2> w1_{};
  std::array<std::array<double, 6>, 2> w2_{};
};

// Bit-exact software mirror of rtl/biquad_notch_6ch.sv (2 cascaded stages).
// Guarantees 0-LSB match against Verilated aeroedge_pl_top RTL.
class CascadedNotch6ChBitExact {
 public:
  void Reset() noexcept {
    for (std::size_t s = 0; s < 2; ++s) {
      w1_[s].fill(0);
      w2_[s].fill(0);
    }
  }

  void SetStageCoeffs(std::size_t stage, const NotchCoeffs& c) noexcept {
    if (stage >= 2) return;
    const bool was_bypass = coeffs_[stage].bypass;
    coeffs_[stage] = c;
    if (was_bypass && !c.bypass) {
      w1_[stage].fill(0);
      w2_[stage].fill(0);
    }
  }

  std::array<int32_t, 6> ProcessFrame(const std::array<int32_t, 6>& in_q8_15) noexcept {
    std::array<int32_t, 6> cur{};
    for (std::size_t ch = 0; ch < 6; ++ch) {
      cur[ch] = std::clamp(in_q8_15[ch], kQ8_15Min, kQ8_15Max);
    }
    for (std::size_t s = 0; s < 2; ++s) {
      const auto& c = coeffs_[s];
      if (c.bypass) {
        w1_[s].fill(0);
        w2_[s].fill(0);
        continue;
      }
      const int64_t b0 = c.b0_q2_22;
      const int64_t b1 = c.b1_q2_22;
      const int64_t a2 = c.a2_q2_22;
      for (std::size_t ch = 0; ch < 6; ++ch) {
        const int64_t xn = cur[ch];
        const int64_t p0_s = (b0 * xn + 512LL) >> 10;
        const int64_t yn_s = p0_s + w1_[s][ch];
        const int64_t yn_unclamped = (yn_s + 2048LL) >> 12;
        const int64_t yn_sat = std::clamp<int64_t>(yn_unclamped, kQ8_15Min, kQ8_15Max);
        const int64_t diff = xn - yn_sat;
        const int64_t p1_s = (b1 * diff + 512LL) >> 10;
        const int64_t p2_s = (a2 * yn_sat + 512LL) >> 10;
        w1_[s][ch] = p1_s + w2_[s][ch];
        w2_[s][ch] = p0_s - p2_s;
        cur[ch] = static_cast<int32_t>(yn_sat);
      }
    }
    return cur;
  }

 private:
  std::array<NotchCoeffs, 2> coeffs_{};
  std::array<std::array<int64_t, 6>, 2> w1_{};
  std::array<std::array<int64_t, 6>, 2> w2_{};
};

// CPU float64 54-bin Hann-windowed Goertzel tracker (PS-only ablation B1 baseline).
class GoertzelMonitorCpu {
 public:
  static constexpr std::size_t kWindowLen = 128;
  static constexpr std::size_t kBinStart = 4;
  static constexpr std::size_t kNumBins = 54;

  GoertzelMonitorCpu() noexcept {
    for (std::size_t n = 0; n < kWindowLen; ++n) {
      hann_[n] = 0.5 * (1.0 - std::cos(2.0 * std::numbers::pi * static_cast<double>(n) /
                                       static_cast<double>(kWindowLen)));
    }
    for (std::size_t i = 0; i < kNumBins; ++i) {
      const double k = static_cast<double>(kBinStart + i);
      coeff_[i] = 2.0 * std::cos(2.0 * std::numbers::pi * k / static_cast<double>(kWindowLen));
    }
    Reset();
  }

  void Reset() noexcept {
    sample_idx_ = 0;
    s1_.fill(0.0);
    s2_.fill(0.0);
    peak_bin_ = static_cast<uint8_t>(kBinStart);
    peak_energy_ = 0.0;
    window_seq_ = 0;
  }

  // Returns true when an N=128 window completes.
  bool PushSample(double x) noexcept {
    const double xw = x * hann_[sample_idx_];
    for (std::size_t i = 0; i < kNumBins; ++i) {
      const double s0 = xw + coeff_[i] * s1_[i] - s2_[i];
      s2_[i] = s1_[i];
      s1_[i] = s0;
    }
    ++sample_idx_;
    if (sample_idx_ < kWindowLen) {
      return false;
    }

    double best_e = 0.0;
    std::size_t best_bin = kBinStart;
    for (std::size_t i = 0; i < kNumBins; ++i) {
      const double e = s1_[i] * s1_[i] + s2_[i] * s2_[i] - coeff_[i] * s1_[i] * s2_[i];
      if (e > best_e) {
        best_e = e;
        best_bin = kBinStart + i;
      }
      s1_[i] = 0.0;
      s2_[i] = 0.0;
    }
    sample_idx_ = 0;
    peak_bin_ = static_cast<uint8_t>(best_bin);
    peak_energy_ = best_e;
    ++window_seq_;
    return true;
  }

  [[nodiscard]] uint8_t PeakBin() const noexcept { return peak_bin_; }
  [[nodiscard]] double PeakFreqHz(double fs_hz = 1000.0) const noexcept {
    return static_cast<double>(peak_bin_) * fs_hz / static_cast<double>(kWindowLen);
  }
  [[nodiscard]] double PeakEnergy() const noexcept { return peak_energy_; }
  [[nodiscard]] uint16_t WindowSeq() const noexcept { return window_seq_; }

 private:
  std::array<double, kWindowLen> hann_{};
  std::array<double, kNumBins> coeff_{};
  std::array<double, kNumBins> s1_{};
  std::array<double, kNumBins> s2_{};
  std::size_t sample_idx_ = 0;
  uint8_t peak_bin_ = static_cast<uint8_t>(kBinStart);
  double peak_energy_ = 0.0;
  uint16_t window_seq_ = 0;
};

}  // namespace aeroedge::dsp
