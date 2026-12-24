#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "aeroedge/common/types.hpp"
#include "aeroedge/dsp/notch_filter.hpp"
#include "aeroedge/hal/pl_backend.hpp"

class VerilatedContext;
class VerilatedFstC;
class Vaeroedge_pl_top;

namespace aeroedge::sim {

// Register byte offsets matching rtl/aeroedge_pl_top.sv and docs/ARCHITECTURE.md
namespace csr = aeroedge::hal::csr;

// Cycle-accurate Verilator bridge emulating Zynq AXI-DMA + AXI4-Lite CSR access
// to the synthesized aeroedge_pl_top RTL.
class VirtualAxiDma final : public aeroedge::hal::IPlAcceleratorBackend {
 public:
  explicit VirtualAxiDma(const std::string& fst_trace_path = "",
                         double pl_clk_hz = 100e6,
                         double imu_fs_hz = 1000.0);
  ~VirtualAxiDma() override;

  VirtualAxiDma(const VirtualAxiDma&) = delete;
  VirtualAxiDma& operator=(const VirtualAxiDma&) = delete;

  void Reset(int cycles = 8);
  void Tick(int cycles = 1);

  // AXI4-Lite CSR transactions
  void WriteReg(uint8_t addr, uint32_t value, uint8_t strb = 0xF) override;
  uint32_t ReadReg(uint8_t addr) override;

  // High-level atomic shadow coefficient programming
  void ConfigureNotchStages(const dsp::NotchCoeffs& stage1,
                            const dsp::NotchCoeffs& stage2,
                            bool commit_shadow = true) override;

  void ConfigureSpectralMonitor(uint32_t energy_thresh_q24_8,
                                uint8_t hyst_windows,
                                uint8_t channel_sel = 0) override;

  void ClearFaultIrq() override;

  // Transfers one 6-axis IMU frame (6 AXI-Stream beats, tlast on beat 5)
  // through the PL pipeline, measuring exact hardware clock cycle latency.
  // Optional backpressure simulation via ready_prob in (0, 1].
  bool TransferImuFrameFixed(const std::array<int32_t, 6>& in_q8_15,
                             std::array<int32_t, 6>& out_q8_15,
                             uint32_t& out_latency_cycles,
                             double valid_prob = 1.0,
                             double ready_prob = 1.0,
                             uint32_t prng_seed = 0);

  // HAL virtual transfer (no backpressure)
  bool TransferImuFrame(const ImuSample& raw,
                        ImuSample& filtered,
                        PlStatusSnapshot& status_out) override {
    return TransferImuFrame(raw, filtered, status_out, 1.0, 0U);
  }

  // Convenience physical-unit transfer (converts double <-> Q8.15 and runs
  // idle background clocks so Goertzel completes within the inter-sample budget).
  bool TransferImuFrame(const ImuSample& raw,
                        ImuSample& filtered,
                        PlStatusSnapshot& status_out,
                        double ready_prob,
                        uint32_t prng_seed = 0);

  PlStatusSnapshot ReadStatus() override;
  [[nodiscard]] std::string_view BackendName() const noexcept override {
    return "Verilator-VirtualAxiDma";
  }
  [[nodiscard]] bool VibrationFaultIrq() const noexcept;
  [[nodiscard]] uint64_t TotalSimCycles() const noexcept { return total_cycles_; }
  [[nodiscard]] double PlClockHz() const noexcept { return pl_clk_hz_; }

 private:
  void EvalAndDump();
  void StepOneCycle();

  double pl_clk_hz_;
  double imu_fs_hz_;
  uint64_t total_cycles_ = 0;
  uint32_t last_frame_cycles_ = 0;
  uint64_t last_dump_time_ = UINT64_MAX;

  std::unique_ptr<VerilatedContext> context_;
  std::unique_ptr<Vaeroedge_pl_top> dut_;
  std::unique_ptr<VerilatedFstC> trace_;
};

}  // namespace aeroedge::sim
