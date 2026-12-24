#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace aeroedge::sim {

struct AxisBeat {
  uint32_t data = 0;
  bool last = false;
};

struct AxisSmokeResult {
  std::vector<AxisBeat> received;
  uint64_t total_cycles = 0;
  bool timed_out = false;
};

// Runs the Verilated axis_reg_slice RTL with deterministic PRNG-driven
// tvalid/tready backpressure and optionally dumps an FST waveform.
AxisSmokeResult RunAxisRegSliceBackpressureTest(
    const std::vector<AxisBeat>& stimulus,
    uint32_t seed,
    double valid_prob,
    double ready_prob,
    const std::string& fst_path = "");

}  // namespace aeroedge::sim
