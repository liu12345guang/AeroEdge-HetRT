#include "aeroedge/sim/virtual_axi_dma.hpp"

#include <random>

#include "Vaeroedge_pl_top.h"
#include "verilated.h"
#include "verilated_fst_c.h"

namespace aeroedge::sim {

VirtualAxiDma::VirtualAxiDma(const std::string& fst_trace_path,
                             double pl_clk_hz,
                             double imu_fs_hz)
    : pl_clk_hz_(pl_clk_hz), imu_fs_hz_(imu_fs_hz) {
  context_ = std::make_unique<VerilatedContext>();
  // Single-threaded Verilator context prevents hidden VlThreadPool workers
  // from disturbing Linux RT isolation and guarantees TSan cleanliness.
  context_->threads(1);
  context_->traceEverOn(!fst_trace_path.empty());

  dut_ = std::make_unique<Vaeroedge_pl_top>(context_.get());
  if (!fst_trace_path.empty()) {
    trace_ = std::make_unique<VerilatedFstC>();
    dut_->trace(trace_.get(), 5);
    trace_->open(fst_trace_path.c_str());
  }

  dut_->clk = 0;
  dut_->rst_n = 0;
  dut_->s_axis_tdata = 0;
  dut_->s_axis_tvalid = 0;
  dut_->s_axis_tlast = 0;
  dut_->m_axis_tready = 0;
  dut_->s_axil_awaddr = 0;
  dut_->s_axil_awvalid = 0;
  dut_->s_axil_wdata = 0;
  dut_->s_axil_wstrb = 0;
  dut_->s_axil_wvalid = 0;
  dut_->s_axil_bready = 0;
  dut_->s_axil_araddr = 0;
  dut_->s_axil_arvalid = 0;
  dut_->s_axil_rready = 0;
  EvalAndDump();
  Reset(8);
}

VirtualAxiDma::~VirtualAxiDma() {
  if (trace_) {
    trace_->close();
  }
  if (dut_) {
    dut_->final();
  }
}

void VirtualAxiDma::EvalAndDump() {
  dut_->eval();
  if (trace_) {
    const uint64_t cur_t = context_->time();
    if (cur_t != last_dump_time_) {
      trace_->dump(cur_t);
      last_dump_time_ = cur_t;
    }
  }
}

void VirtualAxiDma::StepOneCycle() {
  dut_->clk = 1;
  context_->timeInc(5);
  EvalAndDump();
  dut_->clk = 0;
  context_->timeInc(5);
  EvalAndDump();
  ++total_cycles_;
}

void VirtualAxiDma::Reset(int cycles) {
  dut_->rst_n = 0;
  dut_->s_axis_tvalid = 0;
  dut_->m_axis_tready = 0;
  dut_->s_axil_awvalid = 0;
  dut_->s_axil_wvalid = 0;
  dut_->s_axil_bready = 0;
  dut_->s_axil_arvalid = 0;
  dut_->s_axil_rready = 0;
  EvalAndDump();
  for (int i = 0; i < cycles; ++i) {
    StepOneCycle();
  }
  dut_->rst_n = 1;
  EvalAndDump();
  // Allow 54-cycle FSM RAM clear (ST_CLEAR_RAM) to complete (540 ns @ 100 MHz).
  Tick(60);
}

void VirtualAxiDma::Tick(int cycles) {
  for (int i = 0; i < cycles; ++i) {
    StepOneCycle();
  }
}

void VirtualAxiDma::WriteReg(uint8_t addr, uint32_t value, uint8_t strb) {
  dut_->s_axil_awaddr = addr;
  dut_->s_axil_awvalid = 1;
  dut_->s_axil_wdata = value;
  dut_->s_axil_wstrb = strb;
  dut_->s_axil_wvalid = 1;
  dut_->s_axil_bready = 1;

  bool aw_done = false;
  bool w_done = false;
  for (int guard = 0; guard < 32; ++guard) {
    EvalAndDump();
    const bool aw_hs = !aw_done && (dut_->s_axil_awvalid != 0) && (dut_->s_axil_awready != 0);
    const bool w_hs = !w_done && (dut_->s_axil_wvalid != 0) && (dut_->s_axil_wready != 0);
    const bool b_hs = (dut_->s_axil_bvalid != 0) && (dut_->s_axil_bready != 0);
    StepOneCycle();
    if (aw_hs) {
      aw_done = true;
      dut_->s_axil_awvalid = 0;
    }
    if (w_hs) {
      w_done = true;
      dut_->s_axil_wvalid = 0;
    }
    if (b_hs) {
      dut_->s_axil_bready = 0;
      break;
    }
  }
  dut_->s_axil_awvalid = 0;
  dut_->s_axil_wvalid = 0;
  dut_->s_axil_bready = 0;
  EvalAndDump();
}

uint32_t VirtualAxiDma::ReadReg(uint8_t addr) {
  dut_->s_axil_araddr = addr;
  dut_->s_axil_arvalid = 1;
  dut_->s_axil_rready = 1;

  uint32_t result = 0;
  bool ar_done = false;
  for (int guard = 0; guard < 32; ++guard) {
    EvalAndDump();
    const bool ar_hs = !ar_done && (dut_->s_axil_arvalid != 0) && (dut_->s_axil_arready != 0);
    const bool r_hs = (dut_->s_axil_rvalid != 0) && (dut_->s_axil_rready != 0);
    if (r_hs) {
      result = dut_->s_axil_rdata;
    }
    StepOneCycle();
    if (ar_hs) {
      ar_done = true;
      dut_->s_axil_arvalid = 0;
    }
    if (r_hs) {
      dut_->s_axil_rready = 0;
      break;
    }
  }
  dut_->s_axil_arvalid = 0;
  dut_->s_axil_rready = 0;
  EvalAndDump();
  return result;
}

void VirtualAxiDma::ConfigureNotchStages(const dsp::NotchCoeffs& stage1,
                                         const dsp::NotchCoeffs& stage2,
                                         bool commit_shadow) {
  WriteReg(csr::kNotch1B0, static_cast<uint32_t>(stage1.b0_q2_22));
  WriteReg(csr::kNotch1B1, static_cast<uint32_t>(stage1.b1_q2_22));
  WriteReg(csr::kNotch1A2, static_cast<uint32_t>(stage1.a2_q2_22));

  WriteReg(csr::kNotch2B0, static_cast<uint32_t>(stage2.b0_q2_22));
  WriteReg(csr::kNotch2B1, static_cast<uint32_t>(stage2.b1_q2_22));
  WriteReg(csr::kNotch2A2, static_cast<uint32_t>(stage2.a2_q2_22));

  uint32_t ctrl = 0x1U;  // enable = 1
  if (stage1.bypass) ctrl |= (1U << 1);
  if (stage2.bypass) ctrl |= (1U << 2);
  if (commit_shadow) ctrl |= (1U << 3);
  WriteReg(csr::kCtrl, ctrl);
}

void VirtualAxiDma::ConfigureSpectralMonitor(uint32_t energy_thresh_q24_8,
                                             uint8_t hyst_windows,
                                             uint8_t channel_sel) {
  WriteReg(csr::kFaultEnergyThresh, energy_thresh_q24_8);
  const uint32_t cfg = static_cast<uint32_t>(hyst_windows) |
                       (static_cast<uint32_t>(channel_sel & 0x7U) << 8);
  WriteReg(csr::kFaultHystCfg, cfg);
}

void VirtualAxiDma::ClearFaultIrq() {
  const uint32_t cur_ctrl = ReadReg(csr::kCtrl);
  WriteReg(csr::kCtrl, cur_ctrl | (1U << 4));
}

bool VirtualAxiDma::TransferImuFrameFixed(const std::array<int32_t, 6>& in_q8_15,
                                          std::array<int32_t, 6>& out_q8_15,
                                          uint32_t& out_latency_cycles,
                                          double valid_prob,
                                          double ready_prob,
                                          uint32_t prng_seed) {
  std::mt19937 rng(prng_seed);
  std::bernoulli_distribution valid_dist(valid_prob);
  std::bernoulli_distribution ready_dist(ready_prob);

  const uint64_t start_cycle = total_cycles_;
  std::size_t tx_idx = 0;
  std::size_t rx_idx = 0;
  bool s_valid_held = false;
  uint32_t held_data = 0;
  bool held_last = false;

  constexpr uint32_t kMaxGuardCycles = 4096;
  for (uint32_t c = 0; c < kMaxGuardCycles; ++c) {
    if (!s_valid_held && tx_idx < 6U) {
      if (valid_prob >= 1.0 || valid_dist(rng)) {
        s_valid_held = true;
        held_data = static_cast<uint32_t>(in_q8_15[tx_idx]);
        held_last = (tx_idx == 5U);
      }
    }

    dut_->s_axis_tvalid = s_valid_held ? 1 : 0;
    dut_->s_axis_tdata = held_data;
    dut_->s_axis_tlast = held_last ? 1 : 0;
    dut_->m_axis_tready = (ready_prob >= 1.0 || ready_dist(rng)) ? 1 : 0;
    EvalAndDump();

    const bool s_hs = (dut_->s_axis_tvalid != 0) && (dut_->s_axis_tready != 0);
    const bool m_hs = (dut_->m_axis_tvalid != 0) && (dut_->m_axis_tready != 0);
    const int32_t m_data = static_cast<int32_t>(dut_->m_axis_tdata);
    const bool m_last = (dut_->m_axis_tlast != 0);

    StepOneCycle();

    if (s_hs) {
      ++tx_idx;
      s_valid_held = false;
    }
    if (m_hs) {
      if (rx_idx < 6U) {
        out_q8_15[rx_idx] = (m_data << 8) >> 8;  // sign-extend 24-bit Q8.15
      }
      ++rx_idx;
      if (rx_idx == 6U) {
        dut_->s_axis_tvalid = 0;
        dut_->m_axis_tready = 0;
        EvalAndDump();
        out_latency_cycles = static_cast<uint32_t>(total_cycles_ - start_cycle);
        last_frame_cycles_ = out_latency_cycles;
        return m_last;
      }
    }
  }

  dut_->s_axis_tvalid = 0;
  dut_->m_axis_tready = 0;
  EvalAndDump();
  out_latency_cycles = static_cast<uint32_t>(total_cycles_ - start_cycle);
  last_frame_cycles_ = out_latency_cycles;
  return false;
}

bool VirtualAxiDma::TransferImuFrame(const ImuSample& raw,
                                     ImuSample& filtered,
                                     PlStatusSnapshot& status_out,
                                     double ready_prob,
                                     uint32_t prng_seed) {
  std::array<int32_t, 6> in_q{
      ToQ8_15(raw.gyro_rad_s[0]),  ToQ8_15(raw.gyro_rad_s[1]),
      ToQ8_15(raw.gyro_rad_s[2]),  ToQ8_15(raw.accel_m_s2[0]),
      ToQ8_15(raw.accel_m_s2[1]),  ToQ8_15(raw.accel_m_s2[2]),
  };
  std::array<int32_t, 6> out_q{};
  uint32_t frame_cycles = 0;
  const bool ok = TransferImuFrameFixed(
      in_q, out_q, frame_cycles, /*valid_prob=*/1.0, ready_prob, prng_seed);

  // Advance PL clock briefly so parallel Goertzel completes its 54-cycle update
  // or 271-cycle end-of-window evaluation (real HW has 100,000 cycles @ 100 MHz per 1 kHz frame).
  Tick(290);

  filtered = raw;
  filtered.gyro_rad_s[0] = FromQ8_15(out_q[0]);
  filtered.gyro_rad_s[1] = FromQ8_15(out_q[1]);
  filtered.gyro_rad_s[2] = FromQ8_15(out_q[2]);
  filtered.accel_m_s2[0] = FromQ8_15(out_q[3]);
  filtered.accel_m_s2[1] = FromQ8_15(out_q[4]);
  filtered.accel_m_s2[2] = FromQ8_15(out_q[5]);

  status_out = ReadStatus();
  status_out.frame_latency_cycles = frame_cycles;
  return ok;
}

PlStatusSnapshot VirtualAxiDma::ReadStatus() {
  PlStatusSnapshot st{};
  const uint32_t status_word = ReadReg(csr::kStatus);
  const uint32_t peak_word = ReadReg(csr::kPeakBinStatus);
  st.vibration_fault_latched = ((status_word >> 2) & 0x1U) != 0U;
  st.window_ready = ((status_word >> 3) & 0x1U) != 0U;
  st.saturation_count = static_cast<uint8_t>((status_word >> 4) & 0xFU);
  st.peak_bin = static_cast<uint8_t>(peak_word & 0xFFU);
  st.window_seq = static_cast<uint16_t>((peak_word >> 16) & 0xFFFFU);
  st.peak_energy_q24_8 = ReadReg(csr::kPeakEnergy);
  st.total_energy_q24_8 = ReadReg(csr::kTotalEnergy);
  const uint32_t ts_lo = ReadReg(csr::kHwTimestampLo);
  const uint32_t ts_hi = ReadReg(csr::kHwTimestampHi);
  st.hw_timestamp_cycles =
      (static_cast<uint64_t>(ts_hi) << 32) | static_cast<uint64_t>(ts_lo);
  st.frame_latency_cycles = last_frame_cycles_;
  st.peak_freq_hz = static_cast<double>(st.peak_bin) * imu_fs_hz_ / 128.0;
  return st;
}

bool VirtualAxiDma::VibrationFaultIrq() const noexcept {
  return dut_->vibration_fault_irq != 0;
}

}  // namespace aeroedge::sim
