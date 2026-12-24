#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/hal/pl_backend.hpp"

namespace aeroedge::hal {

// Xilinx LogiCORE AXI-DMA v7.1 Direct-Register-Mode offsets (PG021)
namespace axi_dma {
inline constexpr uint32_t kMm2sDmacr = 0x00U;
inline constexpr uint32_t kMm2sDmasr = 0x04U;
inline constexpr uint32_t kMm2sSa = 0x18U;
inline constexpr uint32_t kMm2sLength = 0x28U;
inline constexpr uint32_t kS2mmDmacr = 0x30U;
inline constexpr uint32_t kS2mmDmasr = 0x34U;
inline constexpr uint32_t kS2mmDa = 0x48U;
inline constexpr uint32_t kS2mmLength = 0x58U;

inline constexpr uint32_t kCrRunStop = (1U << 0);
inline constexpr uint32_t kCrReset = (1U << 2);
inline constexpr uint32_t kSrHalted = (1U << 0);
inline constexpr uint32_t kSrIdle = (1U << 1);
inline constexpr uint32_t kSrIocIrq = (1U << 12);
}  // namespace axi_dma

inline void HardwareMemoryBarrier() noexcept {
#if defined(__aarch64__)
  asm volatile("dsb sy" ::: "memory");
#elif defined(__arm__)
  asm volatile("dsb" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
  asm volatile("mfence" ::: "memory");
#else
  asm volatile("" ::: "memory");
#endif
}

// Physical Zynq-7000 / ZynqMP Linux UIO (/dev/uioX mmap) + AXI-DMA Direct-Mode Backend.
// Supports both real hardware /dev/uio device nodes and caller-backed MMIO windows
// for deterministic host-side unit & sanitizer testing.
class ZynqUioAxiDmaBackend final : public IPlAcceleratorBackend {
 public:
  // Host-testable / pre-mapped MMIO constructor (non-owning pointers).
  ZynqUioAxiDmaBackend(volatile uint32_t* csr_mmio,
                       volatile uint32_t* dma_mmio,
                       int32_t* tx_dma_buf,
                       int32_t* rx_dma_buf,
                       uint32_t tx_phys_addr,
                       uint32_t rx_phys_addr,
                       double pl_clk_hz = 100e6,
                       double imu_fs_hz = 1000.0) noexcept
      : csr_mmio_(csr_mmio),
        dma_mmio_(dma_mmio),
        tx_dma_buf_(tx_dma_buf),
        rx_dma_buf_(rx_dma_buf),
        tx_phys_addr_(tx_phys_addr),
        rx_phys_addr_(rx_phys_addr),
        pl_clk_hz_(pl_clk_hz),
        imu_fs_hz_(imu_fs_hz) {}

  // Opens real Linux UIO devices (e.g., /dev/uio0 for aeroedge_pl_top CSR,
  // /dev/uio1 for Xilinx AXI-DMA, /dev/udmabuf0 for coherent DMA buffer).
  static ZynqUioAxiDmaBackend OpenLinuxUio(const std::string& csr_uio_dev,
                                           const std::string& dma_uio_dev,
                                           const std::string& dmabuf_dev,
                                           uint32_t dmabuf_phys_base,
                                           double pl_clk_hz = 100e6,
                                           double imu_fs_hz = 1000.0) {
    ZynqUioAxiDmaBackend drv(nullptr, nullptr, nullptr, nullptr, dmabuf_phys_base,
                             dmabuf_phys_base + 64U, pl_clk_hz, imu_fs_hz);
    drv.csr_fd_ = ::open(csr_uio_dev.c_str(), O_RDWR | O_SYNC);
    if (drv.csr_fd_ < 0) {
      throw std::runtime_error("Failed to open PL CSR UIO device: " + csr_uio_dev);
    }
    void* csr_map = ::mmap(nullptr, csr::kRegisterWindowBytes, PROT_READ | PROT_WRITE, MAP_SHARED,
                           drv.csr_fd_, 0);
    if (csr_map == MAP_FAILED) {
      drv.Cleanup();
      throw std::runtime_error("mmap failed on PL CSR UIO device: " + csr_uio_dev);
    }
    drv.csr_mmio_ = static_cast<volatile uint32_t*>(csr_map);

    drv.dma_fd_ = ::open(dma_uio_dev.c_str(), O_RDWR | O_SYNC);
    if (drv.dma_fd_ < 0) {
      drv.Cleanup();
      throw std::runtime_error("Failed to open AXI-DMA UIO device: " + dma_uio_dev);
    }
    void* dma_map = ::mmap(nullptr, csr::kRegisterWindowBytes, PROT_READ | PROT_WRITE, MAP_SHARED,
                           drv.dma_fd_, 0);
    if (dma_map == MAP_FAILED) {
      drv.Cleanup();
      throw std::runtime_error("mmap failed on AXI-DMA UIO device: " + dma_uio_dev);
    }
    drv.dma_mmio_ = static_cast<volatile uint32_t*>(dma_map);

    drv.buf_fd_ = ::open(dmabuf_dev.c_str(), O_RDWR | O_SYNC);
    if (drv.buf_fd_ < 0) {
      drv.Cleanup();
      throw std::runtime_error("Failed to open udmabuf device: " + dmabuf_dev);
    }
    void* buf_map = ::mmap(nullptr, csr::kRegisterWindowBytes, PROT_READ | PROT_WRITE, MAP_SHARED,
                           drv.buf_fd_, 0);
    if (buf_map == MAP_FAILED) {
      drv.Cleanup();
      throw std::runtime_error("mmap failed on udmabuf device: " + dmabuf_dev);
    }
    drv.owns_mappings_ = true;
    drv.tx_dma_buf_ = static_cast<int32_t*>(buf_map);
    drv.rx_dma_buf_ = static_cast<int32_t*>(buf_map) + 16;  // 64B cache-line separated
    return drv;
  }

  ZynqUioAxiDmaBackend(const ZynqUioAxiDmaBackend&) = delete;
  ZynqUioAxiDmaBackend& operator=(const ZynqUioAxiDmaBackend&) = delete;

  ZynqUioAxiDmaBackend(ZynqUioAxiDmaBackend&& other) noexcept
      : csr_mmio_(other.csr_mmio_),
        dma_mmio_(other.dma_mmio_),
        tx_dma_buf_(other.tx_dma_buf_),
        rx_dma_buf_(other.rx_dma_buf_),
        tx_phys_addr_(other.tx_phys_addr_),
        rx_phys_addr_(other.rx_phys_addr_),
        pl_clk_hz_(other.pl_clk_hz_),
        imu_fs_hz_(other.imu_fs_hz_),
        csr_fd_(other.csr_fd_),
        dma_fd_(other.dma_fd_),
        buf_fd_(other.buf_fd_),
        owns_mappings_(other.owns_mappings_),
        ctrl_shadow_(other.ctrl_shadow_) {
    other.csr_mmio_ = nullptr;
    other.dma_mmio_ = nullptr;
    other.tx_dma_buf_ = nullptr;
    other.rx_dma_buf_ = nullptr;
    other.csr_fd_ = -1;
    other.dma_fd_ = -1;
    other.buf_fd_ = -1;
    other.owns_mappings_ = false;
  }

  ~ZynqUioAxiDmaBackend() override { Cleanup(); }

  void WriteReg(uint8_t addr, uint32_t value, uint8_t /*strb*/ = 0xF) override {
    if (!csr_mmio_) return;
    csr_mmio_[addr >> 2U] = value;
    HardwareMemoryBarrier();
  }

  uint32_t ReadReg(uint8_t addr) override {
    if (!csr_mmio_) return 0U;
    HardwareMemoryBarrier();
    return csr_mmio_[addr >> 2U];
  }

  // Torn-read-safe 64-bit hardware timestamp read across two 32-bit AXI-Lite registers.
  // Loops HI -> LO -> HI2 until HI == HI2 so a 32-bit rollover mid-read never corrupts.
  [[nodiscard]] uint64_t ReadHwTimestamp64() {
    for (int guard = 0; guard < 8; ++guard) {
      const uint32_t hi1 = ReadReg(csr::kHwTimestampHi);
      const uint32_t lo = ReadReg(csr::kHwTimestampLo);
      const uint32_t hi2 = ReadReg(csr::kHwTimestampHi);
      if (hi1 == hi2) {
        return (static_cast<uint64_t>(hi1) << 32U) | static_cast<uint64_t>(lo);
      }
    }
    const uint32_t hi = ReadReg(csr::kHwTimestampHi);
    const uint32_t lo = ReadReg(csr::kHwTimestampLo);
    return (static_cast<uint64_t>(hi) << 32U) | static_cast<uint64_t>(lo);
  }

  void ConfigureNotchStages(const dsp::NotchCoeffs& stage1,
                            const dsp::NotchCoeffs& stage2,
                            bool commit_shadow = true) override {
    WriteReg(csr::kNotch1B0, static_cast<uint32_t>(ToQ2_22(stage1.b0)));
    WriteReg(csr::kNotch1B1, static_cast<uint32_t>(ToQ2_22(stage1.b1)));
    WriteReg(csr::kNotch1A2, static_cast<uint32_t>(ToQ2_22(stage1.a2)));

    WriteReg(csr::kNotch2B0, static_cast<uint32_t>(ToQ2_22(stage2.b0)));
    WriteReg(csr::kNotch2B1, static_cast<uint32_t>(ToQ2_22(stage2.b1)));
    WriteReg(csr::kNotch2A2, static_cast<uint32_t>(ToQ2_22(stage2.a2)));

    uint32_t ctrl = csr::kCtrlEnable;
    if (stage1.bypass) ctrl |= csr::kCtrlBypassStage1;
    if (stage2.bypass) ctrl |= csr::kCtrlBypassStage2;
    ctrl_shadow_ = ctrl;
    if (commit_shadow) {
      ctrl |= csr::kCtrlCommitShadow;
    }
    WriteReg(csr::kCtrl, ctrl);
  }

  void ConfigureSpectralMonitor(uint32_t energy_thresh_q24_8,
                                uint8_t hyst_windows,
                                uint8_t channel_sel = 0) override {
    WriteReg(csr::kFaultEnergyThresh, energy_thresh_q24_8);
    const uint32_t hyst_cfg = (static_cast<uint32_t>(channel_sel & 0x7U) << 8U) |
                              static_cast<uint32_t>(hyst_windows);
    WriteReg(csr::kFaultHystCfg, hyst_cfg);
  }

  void ClearFaultIrq() override {
    WriteReg(csr::kCtrl, ctrl_shadow_ | csr::kCtrlClearFaultIrq);
  }

  // Zero-allocation direct-mode AXI-DMA 6-beat (24-byte) IMU frame transaction.
  bool TransferImuFrame(const ImuSample& raw,
                        ImuSample& filtered,
                        PlStatusSnapshot& status_out) override {
    if (!dma_mmio_ || !tx_dma_buf_ || !rx_dma_buf_) {
      return false;
    }

    // 1. Pack 6 physical axes into Q8.15 32-bit sign-extended AXI-Stream words
    tx_dma_buf_[0] = ToQ8_15(raw.gyro_rad_s[0]);
    tx_dma_buf_[1] = ToQ8_15(raw.gyro_rad_s[1]);
    tx_dma_buf_[2] = ToQ8_15(raw.gyro_rad_s[2]);
    tx_dma_buf_[3] = ToQ8_15(raw.accel_m_s2[0]);
    tx_dma_buf_[4] = ToQ8_15(raw.accel_m_s2[1]);
    tx_dma_buf_[5] = ToQ8_15(raw.accel_m_s2[2]);
    HardwareMemoryBarrier();

    constexpr uint32_t kFrameBytes = 6U * sizeof(int32_t);  // 24 bytes = 6 beats

    // 2. Arm S2MM (PL -> PS) receive buffer first to avoid AXI-Stream backpressure
    WriteDmaReg(axi_dma::kS2mmDmacr, axi_dma::kCrRunStop);
    WriteDmaReg(axi_dma::kS2mmDa, rx_phys_addr_);
    WriteDmaReg(axi_dma::kS2mmLength, kFrameBytes);

    // 3. Kick MM2S (PS -> PL) transmit doorbell
    WriteDmaReg(axi_dma::kMm2sDmacr, axi_dma::kCrRunStop);
    WriteDmaReg(axi_dma::kMm2sSa, tx_phys_addr_);
    WriteDmaReg(axi_dma::kMm2sLength, kFrameBytes);

    // 4. Bounded poll for S2MM completion (sub-microsecond on Zynq HP0)
    bool done = false;
    for (uint32_t spins = 0; spins < 100'000U; ++spins) {
      const uint32_t sr = ReadDmaReg(axi_dma::kS2mmDmasr);
      if ((sr & (axi_dma::kSrIdle | axi_dma::kSrIocIrq)) != 0U) {
        if ((sr & axi_dma::kSrIocIrq) != 0U) {
          WriteDmaReg(axi_dma::kS2mmDmasr, axi_dma::kSrIocIrq);  // W1C
        }
        done = true;
        break;
      }
    }
    if (!done) {
      return false;
    }

    HardwareMemoryBarrier();
    filtered = raw;
    filtered.gyro_rad_s = {FromQ8_15(rx_dma_buf_[0]), FromQ8_15(rx_dma_buf_[1]),
                           FromQ8_15(rx_dma_buf_[2])};
    filtered.accel_m_s2 = {FromQ8_15(rx_dma_buf_[3]), FromQ8_15(rx_dma_buf_[4]),
                           FromQ8_15(rx_dma_buf_[5])};
    status_out = ReadStatus();
    return true;
  }

  PlStatusSnapshot ReadStatus() override {
    PlStatusSnapshot st{};
    const uint32_t status = ReadReg(csr::kStatus);
    const uint32_t peak_reg = ReadReg(csr::kPeakBinStatus);
    st.vibration_fault_latched = ((status >> 2U) & 0x1U) != 0U;
    st.window_ready = ((status >> 3U) & 0x1U) != 0U;
    st.saturation_count = static_cast<uint8_t>((status >> 4U) & 0xFU);

    st.peak_bin = static_cast<uint8_t>(peak_reg & 0xFFU);
    st.window_seq = static_cast<uint16_t>((peak_reg >> 16U) & 0xFFFFU);
    st.peak_freq_hz = static_cast<double>(st.peak_bin) * (imu_fs_hz_ / 128.0);
    st.peak_energy_q24_8 = ReadReg(csr::kPeakEnergy);
    st.total_energy_q24_8 = ReadReg(csr::kTotalEnergy);
    st.hw_timestamp_cycles = ReadHwTimestamp64();
    return st;
  }

  [[nodiscard]] std::string_view BackendName() const noexcept override {
    return "Linux-ZynqUioAxiDma";
  }

  [[nodiscard]] double PlClockHz() const noexcept { return pl_clk_hz_; }

 private:
  void WriteDmaReg(uint32_t byte_off, uint32_t value) noexcept {
    dma_mmio_[byte_off >> 2U] = value;
    HardwareMemoryBarrier();
  }

  uint32_t ReadDmaReg(uint32_t byte_off) noexcept {
    HardwareMemoryBarrier();
    return dma_mmio_[byte_off >> 2U];
  }

  void Cleanup() noexcept {
    if (owns_mappings_) {
      if (csr_mmio_) ::munmap(const_cast<uint32_t*>(csr_mmio_), csr::kRegisterWindowBytes);
      if (dma_mmio_) ::munmap(const_cast<uint32_t*>(dma_mmio_), csr::kRegisterWindowBytes);
      if (tx_dma_buf_) ::munmap(tx_dma_buf_, csr::kRegisterWindowBytes);
      if (csr_fd_ >= 0) ::close(csr_fd_);
      if (dma_fd_ >= 0) ::close(dma_fd_);
      if (buf_fd_ >= 0) ::close(buf_fd_);
    }
    csr_mmio_ = nullptr;
    dma_mmio_ = nullptr;
    tx_dma_buf_ = nullptr;
    rx_dma_buf_ = nullptr;
    csr_fd_ = -1;
    dma_fd_ = -1;
    buf_fd_ = -1;
    owns_mappings_ = false;
  }

  volatile uint32_t* csr_mmio_ = nullptr;
  volatile uint32_t* dma_mmio_ = nullptr;
  int32_t* tx_dma_buf_ = nullptr;
  int32_t* rx_dma_buf_ = nullptr;
  uint32_t tx_phys_addr_ = 0U;
  uint32_t rx_phys_addr_ = 0U;
  double pl_clk_hz_ = 100e6;
  double imu_fs_hz_ = 1000.0;

  int csr_fd_ = -1;
  int dma_fd_ = -1;
  int buf_fd_ = -1;
  bool owns_mappings_ = false;
  uint32_t ctrl_shadow_ = 0U;
};

}  // namespace aeroedge::hal
