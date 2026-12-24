#include "aeroedge/sim/axis_smoke_harness.hpp"

#include <memory>
#include <random>

#include "Vaxis_reg_slice.h"
#include "verilated.h"
#include "verilated_fst_c.h"

namespace aeroedge::sim {

AxisSmokeResult RunAxisRegSliceBackpressureTest(
    const std::vector<AxisBeat>& stimulus,
    uint32_t seed,
    double valid_prob,
    double ready_prob,
    const std::string& fst_path) {
  auto context = std::make_unique<VerilatedContext>();
  // Keep Verilator single-threaded so hidden worker threads never interfere
  // with Linux RT core isolation (and avoid upstream Verilator 5.020 thread-pool race).
  context->threads(1);
  context->traceEverOn(!fst_path.empty());

  auto dut = std::make_unique<Vaxis_reg_slice>(context.get());
  std::unique_ptr<VerilatedFstC> trace;
  if (!fst_path.empty()) {
    trace = std::make_unique<VerilatedFstC>();
    dut->trace(trace.get(), 5);
    trace->open(fst_path.c_str());
  }

  auto eval_and_dump = [&]() {
    dut->eval();
    if (trace) {
      trace->dump(context->time());
    }
  };

  auto tick = [&]() {
    dut->clk = 1;
    context->timeInc(5);
    eval_and_dump();
    dut->clk = 0;
    context->timeInc(5);
    eval_and_dump();
  };

  // Reset sequence
  dut->clk = 0;
  dut->rst_n = 0;
  dut->s_axis_tdata = 0;
  dut->s_axis_tvalid = 0;
  dut->s_axis_tlast = 0;
  dut->m_axis_tready = 0;
  eval_and_dump();
  for (int i = 0; i < 4; ++i) {
    tick();
  }
  dut->rst_n = 1;
  eval_and_dump();

  std::mt19937 rng(seed);
  std::bernoulli_distribution valid_dist(valid_prob);
  std::bernoulli_distribution ready_dist(ready_prob);

  AxisSmokeResult result;
  result.received.reserve(stimulus.size());

  std::size_t tx_idx = 0;
  bool s_valid_held = false;
  AxisBeat held_beat{};
  const uint64_t max_cycles =
      static_cast<uint64_t>(stimulus.size()) * 20ULL + 200ULL;

  for (uint64_t cycle = 0; cycle < max_cycles; ++cycle) {
    // AXI-Stream rule: once tvalid is asserted, data/last/valid must remain
    // stable until handshake (tvalid && tready) occurs on posedge clk.
    if (!s_valid_held && tx_idx < stimulus.size()) {
      if (valid_dist(rng)) {
        s_valid_held = true;
        held_beat = stimulus[tx_idx];
      }
    }

    dut->s_axis_tvalid = s_valid_held ? 1 : 0;
    dut->s_axis_tdata = held_beat.data;
    dut->s_axis_tlast = held_beat.last ? 1 : 0;
    dut->m_axis_tready = ready_dist(rng) ? 1 : 0;
    eval_and_dump();

    // Observe handshakes just before the rising clock edge.
    const bool s_handshake =
        (dut->s_axis_tvalid != 0) && (dut->s_axis_tready != 0);
    const bool m_handshake =
        (dut->m_axis_tvalid != 0) && (dut->m_axis_tready != 0);
    const AxisBeat rx_beat{dut->m_axis_tdata, dut->m_axis_tlast != 0};

    tick();
    ++result.total_cycles;

    if (s_handshake) {
      ++tx_idx;
      s_valid_held = false;
    }
    if (m_handshake) {
      result.received.push_back(rx_beat);
    }

    if (tx_idx == stimulus.size() && result.received.size() == stimulus.size()) {
      break;
    }
  }

  result.timed_out = (result.received.size() != stimulus.size());

  if (trace) {
    trace->close();
  }
  dut->final();
  return result;
}

}  // namespace aeroedge::sim
