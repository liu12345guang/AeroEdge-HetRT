#pragma once

#include <cstdint>
#include <string_view>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"

namespace aeroedge::hal {

// Canonical AXI4-Lite CSR byte offsets matching rtl/aeroedge_pl_top.sv
namespace csr {
inline constexpr uint8_t kCtrl = 0x00;
inline constexpr uint8_t kStatus = 0x04;
inline constexpr uint8_t kNotch1B0 = 0x08;
inline constexpr uint8_t kNotch1B1 = 0x0C;
inline constexpr uint8_t kNotch1A2 = 0x10;
inline constexpr uint8_t kNotch2B0 = 0x14;
inline constexpr uint8_t kNotch2B1 = 0x18;
inline constexpr uint8_t kNotch2A2 = 0x1C;
inline constexpr uint8_t kFaultEnergyThresh = 0x20;
inline constexpr uint8_t kFaultHystCfg = 0x24;
inline constexpr uint8_t kPeakBinStatus = 0x28;
inline constexpr uint8_t kPeakEnergy = 0x2C;
inline constexpr uint8_t kTotalEnergy = 0x30;
inline constexpr uint8_t kHwTimestampLo = 0x34;
inline constexpr uint8_t kHwTimestampHi = 0x38;
inline constexpr uint32_t kRegisterWindowBytes = 0x1000U;  // Standard 4 KiB AXI-Lite page

// CTRL register bit masks (matching rtl/aeroedge_pl_top.sv lines 386-393)
inline constexpr uint32_t kCtrlEnable = (1U << 0);
inline constexpr uint32_t kCtrlBypassStage1 = (1U << 1);
inline constexpr uint32_t kCtrlBypassStage2 = (1U << 2);
inline constexpr uint32_t kCtrlCommitShadow = (1U << 3);
inline constexpr uint32_t kCtrlClearFaultIrq = (1U << 4);
inline constexpr uint32_t kCtrlSoftReset = (1U << 5);
}  // namespace csr

// Unified Hardware Abstraction Layer (HAL) decoupling the Embedded Linux PS RT engine
// from the underlying PL transport:
//   - Co-simulation backend : aeroedge::sim::VirtualAxiDma (Verilator cycle-accurate RTL)
//   - Physical silicon      : aeroedge::hal::ZynqUioAxiDmaBackend (Linux /dev/uio + AXI-DMA)
class IPlAcceleratorBackend {
 public:
  virtual ~IPlAcceleratorBackend() = default;

  virtual void WriteReg(uint8_t addr, uint32_t value, uint8_t strb = 0xF) = 0;
  virtual uint32_t ReadReg(uint8_t addr) = 0;

  virtual void ConfigureNotchStages(const dsp::NotchCoeffs& stage1,
                                    const dsp::NotchCoeffs& stage2,
                                    bool commit_shadow = true) = 0;

  virtual void ConfigureSpectralMonitor(uint32_t energy_thresh_q24_8,
                                        uint8_t hyst_windows,
                                        uint8_t channel_sel = 0) = 0;

  virtual void ClearFaultIrq() = 0;

  virtual bool TransferImuFrame(const ImuSample& raw,
                                ImuSample& filtered,
                                PlStatusSnapshot& status_out) = 0;

  virtual PlStatusSnapshot ReadStatus() = 0;
  [[nodiscard]] virtual std::string_view BackendName() const noexcept = 0;
};

}  // namespace aeroedge::hal
