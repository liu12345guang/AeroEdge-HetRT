#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <vector>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/sim/virtual_axi_dma.hpp"

namespace {

using aeroedge::FromQ8_15;
using aeroedge::ToQ8_15;
using aeroedge::dsp::CascadedNotch6ChBitExact;
using aeroedge::dsp::CascadedNotch6ChFloat;
using aeroedge::dsp::DesignNotch;
using aeroedge::sim::VirtualAxiDma;

TEST(PlRtlCoSimTest, BitExactZeroLsbMatchAndSqnrOver70dB) {
  VirtualAxiDma pl;
  constexpr double kFs = 1000.0;
  const auto s1 = DesignNotch(kFs, 150.0, 10.0);
  const auto s2 = DesignNotch(kFs, 300.0, 10.0);
  pl.ConfigureNotchStages(s1, s2, /*commit_shadow=*/true);

  CascadedNotch6ChBitExact ref_fixed;
  ref_fixed.SetStageCoeffs(0, s1);
  ref_fixed.SetStageCoeffs(1, s2);

  CascadedNotch6ChFloat ref_float;
  ref_float.SetStageCoeffs(0, s1);
  ref_float.SetStageCoeffs(1, s2);

  std::mt19937 rng(12345U);
  std::normal_distribution<double> noise(0.0, 0.005);

  double sig_power = 0.0;
  double err_power = 0.0;
  uint32_t min_cycles = 1'000'000U;
  uint32_t max_cycles = 0U;

  constexpr int kNumFrames = 800;
  for (int n = 0; n < kNumFrames; ++n) {
    const double t = static_cast<double>(n) / kFs;
    std::array<double, 6> x_f{};
    std::array<int32_t, 6> x_q{};
    for (std::size_t ch = 0; ch < 6; ++ch) {
      const double scale = 0.5 + 0.25 * static_cast<double>(ch);
      x_f[ch] = scale * std::sin(2.0 * std::numbers::pi * 2.0 * t + 0.3 * static_cast<double>(ch)) +
                3.5 * std::sin(2.0 * std::numbers::pi * 150.0 * t) +
                1.5 * std::sin(2.0 * std::numbers::pi * 300.0 * t) + noise(rng);
      x_q[ch] = ToQ8_15(x_f[ch]);
    }

    std::array<int32_t, 6> pl_out_q{};
    uint32_t cycles = 0;
    ASSERT_TRUE(pl.TransferImuFrameFixed(x_q, pl_out_q, cycles));
    min_cycles = std::min(min_cycles, cycles);
    max_cycles = std::max(max_cycles, cycles);

    const auto ref_q = ref_fixed.ProcessFrame(x_q);
    const auto ref_d = ref_float.ProcessFrame(x_f);

    for (std::size_t ch = 0; ch < 6; ++ch) {
      // Bit-true 0-LSB assertion against exact fixed-point reference
      ASSERT_EQ(pl_out_q[ch], ref_q[ch]) << "frame=" << n << " ch=" << ch;
      if (n >= 250) {
        const double y_pl = FromQ8_15(pl_out_q[ch]);
        const double e = y_pl - ref_d[ch];
        sig_power += ref_d[ch] * ref_d[ch];
        err_power += e * e;
      }
    }
  }

  // Zero-jitter deterministic hardware latency check (v3 pipelined single-DSP notch)
  EXPECT_EQ(min_cycles, max_cycles);
  EXPECT_LE(max_cycles, 48U);  // <= 480 ns @ 100 MHz (0 ns jitter)!

  const double sqnr_db = 10.0 * std::log10(sig_power / (err_power + 1e-30));
  EXPECT_GT(sqnr_db, 75.0) << "Measured SQNR=" << sqnr_db << " dB";
}

TEST(PlRtlCoSimTest, RandomizedBackpressureAndGlitchFreeShadowSwap) {
  VirtualAxiDma pl;
  constexpr double kFs = 1000.0;
  const auto s1_a = DesignNotch(kFs, 120.0, 8.0);
  const auto s2_a = DesignNotch(kFs, 240.0, 8.0);
  pl.ConfigureNotchStages(s1_a, s2_a, true);

  CascadedNotch6ChBitExact ref;
  ref.SetStageCoeffs(0, s1_a);
  ref.SetStageCoeffs(1, s2_a);

  const auto s1_b = DesignNotch(kFs, 180.0, 8.0);
  const auto s2_b = DesignNotch(kFs, 360.0, 8.0);

  for (int n = 0; n < 400; ++n) {
    if (n == 200) {
      // Mid-stream atomic shadow-register coefficient hot-swap
      pl.ConfigureNotchStages(s1_b, s2_b, true);
      ref.SetStageCoeffs(0, s1_b);
      ref.SetStageCoeffs(1, s2_b);
    }

    const double t = static_cast<double>(n) / kFs;
    std::array<int32_t, 6> x_q{};
    for (std::size_t ch = 0; ch < 6; ++ch) {
      const double f = (n < 200) ? 120.0 : 180.0;
      const double v = 0.6 * std::sin(2.0 * std::numbers::pi * 1.5 * t) +
                       3.0 * std::sin(2.0 * std::numbers::pi * f * t + 0.1 * static_cast<double>(ch));
      x_q[ch] = ToQ8_15(v);
    }

    std::array<int32_t, 6> pl_out_q{};
    uint32_t cycles = 0;
    // Heavy randomized tvalid & tready backpressure on every single frame!
    ASSERT_TRUE(pl.TransferImuFrameFixed(
        x_q, pl_out_q, cycles, /*valid_prob=*/0.55, /*ready_prob=*/0.45,
        /*prng_seed=*/1000U + static_cast<uint32_t>(n)));

    const auto ref_q = ref.ProcessFrame(x_q);
    for (std::size_t ch = 0; ch < 6; ++ch) {
      ASSERT_EQ(pl_out_q[ch], ref_q[ch]) << "frame=" << n << " ch=" << ch;
    }
  }
}

TEST(PlRtlCoSimTest, HardwareGoertzelPeakDetectionAndAnomalyIrq) {
  VirtualAxiDma pl;
  constexpr double kFs = 1000.0;
  // Threshold: 200,000 in Q24.8 (~781 energy), hysteresis = 2 consecutive windows
  pl.ConfigureSpectralMonitor(/*energy_thresh_q24_8=*/200000U, /*hyst_windows=*/2U, /*ch=*/0U);

  aeroedge::ImuSample raw{};
  aeroedge::ImuSample filt{};
  aeroedge::PlStatusSnapshot st{};

  // Feed 2 full N=128 windows (256 samples) with strong 156.25 Hz tone (exact Bin 20)
  for (uint64_t n = 0; n < 260U; ++n) {
    const double t = static_cast<double>(n) / kFs;
    raw.seq = static_cast<uint32_t>(n);
    raw.timestamp_ns = n * UINT64_C(1000000);
    raw.gyro_rad_s[0] = 0.4 * std::sin(2.0 * std::numbers::pi * 2.0 * t) +
                        3.5 * std::sin(2.0 * std::numbers::pi * 156.25 * t);
    ASSERT_TRUE(pl.TransferImuFrame(raw, filt, st));
  }

  EXPECT_TRUE(st.window_ready);
  EXPECT_EQ(st.window_seq, 2U);
  EXPECT_EQ(st.peak_bin, 20U);
  EXPECT_NEAR(st.peak_freq_hz, 156.25, 0.01);
  EXPECT_GT(st.peak_energy_q24_8, 2'000'000U);
  EXPECT_TRUE(st.vibration_fault_latched);
  EXPECT_TRUE(pl.VibrationFaultIrq());

  // Verify W1C IRQ clear works cleanly
  pl.ClearFaultIrq();
  st = pl.ReadStatus();
  EXPECT_FALSE(st.vibration_fault_latched);
  EXPECT_FALSE(pl.VibrationFaultIrq());
}

}  // namespace
