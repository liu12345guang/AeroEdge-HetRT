#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <thread>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/hal/pl_backend.hpp"
#include "aeroedge/hal/uio_axi_dma_backend.hpp"

namespace {

using namespace aeroedge;
using namespace aeroedge::hal;

TEST(ZynqUioHalTest, CsrProgrammingAndDirectAxiDmaFrameTransfer) {
  std::array<uint32_t, 64> csr_regs{};
  std::array<uint32_t, 64> dma_regs{};
  std::array<int32_t, 16> tx_buf{};
  std::array<int32_t, 16> rx_buf{};

  // Pre-seed simulated hardware status registers and S2MM DMA idle completion
  csr_regs[csr::kStatus >> 2U] = (1U << 2U) | (1U << 3U) | (3U << 4U);  // fault | window_ready | sat=3
  csr_regs[csr::kPeakBinStatus >> 2U] = (7U << 16U) | 19U;  // window_seq=7, peak_bin=19
  csr_regs[csr::kPeakEnergy >> 2U] = 42'000'000U;
  csr_regs[csr::kTotalEnergy >> 2U] = 60'000'000U;
  csr_regs[csr::kHwTimestampLo >> 2U] = 0x12345678U;
  csr_regs[csr::kHwTimestampHi >> 2U] = 0x00000002U;
  dma_regs[axi_dma::kS2mmDmasr >> 2U] = axi_dma::kSrIdle | axi_dma::kSrIocIrq;

  ZynqUioAxiDmaBackend backend(csr_regs.data(), dma_regs.data(), tx_buf.data(), rx_buf.data(),
                               /*tx_phys=*/0x10000000U, /*rx_phys=*/0x10000040U);
  IPlAcceleratorBackend& hal = backend;
  EXPECT_EQ(hal.BackendName(), "Linux-ZynqUioAxiDma");

  const auto s1 = dsp::DesignNotch(1000.0, 150.0, 10.0);
  const auto s2 = dsp::DesignNotch(1000.0, 300.0, 10.0);
  hal.ConfigureNotchStages(s1, s2, /*commit_shadow=*/true);

  EXPECT_EQ(static_cast<int32_t>(csr_regs[csr::kNotch1B0 >> 2U]), ToQ2_22(s1.b0));
  EXPECT_EQ(static_cast<int32_t>(csr_regs[csr::kNotch1B1 >> 2U]), ToQ2_22(s1.b1));
  EXPECT_EQ(static_cast<int32_t>(csr_regs[csr::kNotch1A2 >> 2U]), ToQ2_22(s1.a2));
  EXPECT_EQ(static_cast<int32_t>(csr_regs[csr::kNotch2B0 >> 2U]), ToQ2_22(s2.b0));
  EXPECT_EQ(csr_regs[csr::kCtrl >> 2U], csr::kCtrlEnable | csr::kCtrlCommitShadow);

  hal.ConfigureSpectralMonitor(25'000'000U, 3U, 2U);
  EXPECT_EQ(csr_regs[csr::kFaultEnergyThresh >> 2U], 25'000'000U);
  EXPECT_EQ(csr_regs[csr::kFaultHystCfg >> 2U], (2U << 8U) | 3U);

  // Populate simulated PL filtered output buffer
  ImuSample raw{};
  raw.gyro_rad_s = {1.25, -0.5, 0.75};
  raw.accel_m_s2 = {0.1, -0.2, -9.81};
  for (std::size_t i = 0; i < 3; ++i) {
    rx_buf[i] = ToQ8_15(raw.gyro_rad_s[i] * 0.5);
    rx_buf[i + 3] = ToQ8_15(raw.accel_m_s2[i]);
  }

  ImuSample filtered{};
  PlStatusSnapshot st{};
  ASSERT_TRUE(hal.TransferImuFrame(raw, filtered, st));

  // Verify DMA MM2S/S2MM descriptors were programmed cleanly
  EXPECT_EQ(dma_regs[axi_dma::kMm2sSa >> 2U], 0x10000000U);
  EXPECT_EQ(dma_regs[axi_dma::kMm2sLength >> 2U], 24U);
  EXPECT_EQ(dma_regs[axi_dma::kS2mmDa >> 2U], 0x10000040U);
  EXPECT_EQ(dma_regs[axi_dma::kS2mmLength >> 2U], 24U);

  // Verify Q8.15 round-trip packing/unpacking
  EXPECT_NEAR(filtered.gyro_rad_s[0], 0.625, 1e-4);
  EXPECT_NEAR(filtered.accel_m_s2[2], -9.81, 1e-4);

  // Verify torn-read-safe 64-bit HW timestamp and Goertzel status decoding
  EXPECT_TRUE(st.vibration_fault_latched);
  EXPECT_TRUE(st.window_ready);
  EXPECT_EQ(st.saturation_count, 3U);
  EXPECT_EQ(st.peak_bin, 19U);
  EXPECT_EQ(st.window_seq, 7U);
  EXPECT_NEAR(st.peak_freq_hz, 19.0 * (1000.0 / 128.0), 1e-6);
  EXPECT_EQ(st.hw_timestamp_cycles, 0x0000000212345678ULL);
}

TEST(ZynqUioHalTest, ClearFaultIrqPreservesBypassBits) {
  std::array<uint32_t, 64> csr_regs{};
  ZynqUioAxiDmaBackend backend(csr_regs.data(), nullptr, nullptr, nullptr, 0U, 0U);
  dsp::NotchCoeffs s1 = dsp::DesignNotch(1000.0, 150.0, 10.0);
  dsp::NotchCoeffs s2{};
  s2.bypass = true;
  backend.ConfigureNotchStages(s1, s2, true);
  EXPECT_EQ(csr_regs[csr::kCtrl >> 2U],
            csr::kCtrlEnable | csr::kCtrlBypassStage2 | csr::kCtrlCommitShadow);

  backend.ClearFaultIrq();
  EXPECT_EQ(csr_regs[csr::kCtrl >> 2U],
            csr::kCtrlEnable | csr::kCtrlBypassStage2 | csr::kCtrlClearFaultIrq);
}

}  // namespace
