# AeroEdge-HetRT Benchmark, Ablation & Verification Plan (SSOT)

- **Version**: `1.0.0` (Milestone 1 Baseline)
- **Reproduction Goal**: One command (`./run_cosim_benchmark.sh` locally or via `docker compose up`) executes the full RTL lint, Yosys Xilinx synthesis, sanitizer tests, ablation suite, 5 fault-injection scenarios, and generates all publication-grade figures in `docs/figures/`.

---

## 1. Honest Co-Simulation Benchmarking Policy

Verilator executes RTL as a C++ model on the host CPU; host simulation wall-clock time is **never** presented as FPGA hardware speed. Every benchmark report strictly separates:
1. **PL Hardware Determinism (Cycle-Accurate)**: Measured in exact FPGA clock cycles from Verilator traces and converted at $f_{\text{clk}} = 100\,\text{MHz}$ (latency in ns, throughput in samples/s, **0 ns hardware jitter**).
2. **PL FPGA Resource Utilization (Real Synthesis)**: Measured via `yosys synth_xilinx -family xc7` targeting Zynq-7000 (`xc7z010` / `xc7z020` budget comparison: LUTs, FDRE flip-flops, DSP48E1 slices, BRAM).
3. **PS Real-Time Software Determinism**: Measured with `CLOCK_MONOTONIC_RAW` over $\ge 10{,}000$ frames at 1000 Hz under explicit privilege tagging (`SCHED_FIFO + mlockall` vs. `SCHED_OTHER + CPU Affinity`), reporting P50, P99, P99.9, and Max jitter.
4. **End-to-End Algorithm & Fixed-Point Fidelity**: Attitude Roll/Pitch/Yaw RMSE (deg), Position/Velocity RMSE (m, m/s), Fixed-Point vs. Float64 SQNR (dB), and Fault Detection Latency (ms).

---

## 2. Ablation Experiment Matrix

### Ablation A: Embedded Linux Real-Time Determinism (PS Thread & IPC)

| Variant | IPC & Memory | Threading / Scheduling | Stress Load | Primary Metrics |
| :--- | :--- | :--- | :--- | :--- |
| **A0 (Baseline)** | `std::mutex` + `std::deque` + per-frame `std::vector` heap alloc | Unpinned `SCHED_OTHER` | Background CPU/alloc noise thread | P50 / P99 / P99.9 / Max dispatch & compute latency ($\mu\text{s}$), heap alloc count |
| **A1 (AeroEdge-RT)** | 64B-aligned Lock-Free SPSC RingBuffer + static pool (**0 heap allocs**) | Core-pinned (`pthread_setaffinity_np`) + `SCHED_FIFO` (when permitted) | Identical background noise thread | P50 / P99 / P99.9 / Max latency ($\mu\text{s}$), **0 heap allocs verified** |

### Ablation B: Heterogeneous Signal Processing & Sensor Fusion Accuracy

30-second 6-DoF agile UAV trajectory (hover → figure-8 banking maneuver → climb → descent) with 1000 Hz IMU, 50 Hz Baro/Mag/VO, injected with strong sweeping rotor harmonics ($140\,\text{Hz} \to 185\,\text{Hz}$ fundamental + $2\times$ 2nd harmonic):

| Variant | Front-End DSP | State Estimator | Primary Metrics |
| :--- | :--- | :--- | :--- |
| **B0 (Raw)** | None (bypass) | 15-State ESKF | Attitude RMSE (deg), Gyro PSD peak (dB), CPU time/frame ($\mu\text{s}$) |
| **B1 (PS-Only Float64)** | CPU `float64` 2-stage dynamic notch + CPU FFT peak tracker | 15-State ESKF | Attitude RMSE, CPU time/frame ($\mu\text{s}$) |
| **B2 (PS+PL Co-Sim, AeroEdge-HetRT)** | **Verilated PL RTL** (`Q8.15`/`Q2.22` 2-stage notch + 54-bin Goertzel) | 15-State ESKF (PS offloaded) | Attitude RMSE, **PL SQNR vs. B1 (dB)**, **PS CPU load savings (%)**, **PL cycle latency (cycles / ns)** |

---

## 3. Five Extreme Fault-Injection Scenarios

| ID | Fault Scenario | Injection Profile | Expected System Behavior & KPI |
| :--- | :--- | :--- | :--- |
| **F1** | **Propeller Blade-Chip Surge** | Sudden +12 dB narrowband vibration surge at $165\,\text{Hz}$ + $330\,\text{Hz}$ at $t = 10\,\text{s}$ | PL `vibration_fault_latched` triggers within $\le 260\,\text{ms}$ (2 windows); PS retunes Stage 1/2 notches within 1 frame; stopband suppression $\ge 30\,\text{dB}$; attitude RMSE stays $< 0.6^\circ$ |
| **F2** | **Dynamic Rotor RPM Sweep** | Harmonic chirp $110\,\text{Hz} \to 210\,\text{Hz}$ over 10 s | PL Goertzel tracks peak bin continuously; glitch-free AXI-Lite shadow-swap retunes notch without output spikes; attitude RMSE $< 0.8^\circ$ |
| **F3** | **IMU Packet Drop Burst** | 5% random drops + 20 ms contiguous burst dropout at $t = 15\,\text{s}$ | Timestamp gap detector flags `DEGRADED_SENSOR_FAULT`, scales $\Delta t$ / inflates process noise cleanly without ESKF NaN or divergence; recovers to `NOMINAL` within 1 s |
| **F4** | **IMU Sensor Freeze** | Frozen constant gyro/accel readings for 100 ms at $t = 12\,\text{s}$ | Zero-variance streak detector triggers within $\le 15\,\text{ms}$; freezes/gates corrupted propagation and transitions to `DEGRADED_SENSOR_FAULT` |
| **F5** | **Sudden Gyro/Accel Bias Jump + Mag Disturbance** | $+0.15\,\text{rad/s}$ gyro bias step + $3\times$ magnetic anomaly at $t = 14\,\text{s}$ | Mahalanobis $\chi^2$ gate rejects corrupted magnetometer updates ($>95\%$ outlier rejection rate); ESKF re-converges gyro bias estimate within $\le 3\,\text{s}$ |

---

## 4. Big-Tech Acceptance KPIs (Pass/Fail Gates)

| Category | Metric | Target KPI |
| :--- | :--- | :--- |
| **Build & Safety Hygiene** | C++20 `-Wall -Wextra -Wpedantic -Werror` | 0 warnings |
| **Memory & Concurrency** | `ctest --preset asan` & `ctest --preset tsan` | 100% pass, 0 leaks, 0 data races |
| **RT Hot Path** | Instrumented `operator new` allocations inside RT loop | **Exactly 0** |
| **RTL Lint & Synthesis** | `verilator --lint-only -Wall` + `yosys synth_xilinx -family xc7` | 0 warnings, 0 latches, fits $< 25\%$ of Zynq-7010 (`xc7z010`) |
| **AXI-Stream Backpressure** | 10,000+ beat randomized `tvalid`/`tready` stress | 0 dropped beats, 0 corrupted beats, 0 deadlocks |
| **DSP Fixed-Point Fidelity** | PL `Q8.15`/`Q2.22` notch SQNR vs. `float64` golden model | $\ge 70\,\text{dB}$ (mid/high band $\ge 80\,\text{dB}$) |
| **DSP Vibration Suppression** | Narrowband rotor harmonic attenuation in PSD | $\ge 35\,\text{dB}$ steady-state attenuation |
| **ESKF Accuracy** | Attitude Roll/Pitch RMSE under heavy vibration (B2) | $< 0.5^\circ$ (vs. degraded unnotched baseline) |
| **RT Tail Latency** | A1 vs. A0 P99.9 dispatch+compute latency reduction | $\ge 3\times$ lower P99.9 tail latency under load |

---

## 5. Automated Figures Generated by Benchmark Pipeline

1. `fig1_rt_latency_cdf.png` — Latency CDF & P50/P99/P99.9 bar comparison (Baseline Mutex+Heap vs. AeroEdge-RT Lock-Free+Pinned).
2. `fig2_dsp_psd_and_sqnr.png` — Raw vs. Float64 CPU vs. Verilated PL Fixed-Point IMU PSD spectrum + fixed-point quantization error & SQNR plot.
3. `fig3_eskf_attitude_rmse.png` — 6-DoF trajectory attitude (Roll/Pitch/Yaw) error over time across B0/B1/B2 and RMSE summary.
4. `fig4_fault_injection_timeline.png` — Multi-panel timeline showing Fault F1–F5 triggers, PL `peak_bin`/`peak_energy`, hardware anomaly IRQ, Safety FSM state transitions, and ESKF recovery.
5. `fig5_fpga_resource_and_offload.png` — Yosys Zynq-7000 LUT/FF/DSP48 utilization vs. `xc7z010` capacity + PS CPU compute offload breakdown.
6. `waveforms/pl_fault_backpressure.fst` — Verilator `.fst` waveform proving AXI-Stream backpressure, atomic coefficient swap on `tlast`, and hardware anomaly IRQ assertion.
