# AeroEdge-HetRT

**Deterministic Embedded-Linux (PS) + FPGA (PL) Heterogeneous Real-Time Sensor-Fusion, Online Vibration Diagnosis & Fault-Injection Engine for UAVs**

面向无人机的嵌入式 Linux（PS）+ FPGA（PL）异构确定性实时传感融合、在线振动诊断与故障注入引擎

[![CI](https://github.com/liu12345guang/AeroEdge-HetRT/actions/workflows/ci.yml/badge.svg)](https://github.com/liu12345guang/AeroEdge-HetRT/actions/workflows/ci.yml)
[![C++20](https://img.shields.io/badge/C%2B%2B-20%20(-O3%20-Werror)-blue.svg)](#verification--quality-gates)
[![SystemVerilog](https://img.shields.io/badge/RTL-SystemVerilog%20(0%20Warnings%20%7C%200%20Loops)-orange.svg)](#fpga-synthesis-v1--v2--v3--pspl-compute-offload)
[![Yosys xc7z010](https://img.shields.io/badge/Yosys-Zynq--7010%20(8%20DSP%20%7C%202.7k%20FF)-green.svg)](#fpga-synthesis-v1--v2--v3--pspl-compute-offload)
[![Sanitizers](https://img.shields.io/badge/Tests-42%2F42%20Release%20%7C%20ASan%20%7C%20TSan-brightgreen.svg)](#verification--quality-gates)
[![Zero Heap Alloc](https://img.shields.io/badge/RT%20Hot--Path-0%20Heap%20Allocs%20Proven-purple.svg)](#verification--quality-gates)
[![License: MIT](https://img.shields.io/badge/License-MIT-lightgrey.svg)](LICENSE)

---

## Executive Highlights

**AeroEdge-HetRT** is a reproducible, hardware-free **PS+PL co-design** flagship system bridging **synthesizable Xilinx 7-Series FPGA RTL** (`rtl/*.sv`) and **deterministic Embedded Linux C++20** (`include/`, `src/`) through a **unified PS-PL Hardware Abstraction Layer** (`IPlAcceleratorBackend`) supporting both **Verilator cycle-accurate Virtual AXI-DMA co-simulation** and **physical Linux `/dev/uio` `mmap` + Xilinx AXI-DMA** hardware.

- **Synthesizable PL Accelerator (`aeroedge_pl_top.sv`, RTL v3)**: Dual cascaded 6-channel pipelined single-DSP TDF-II adaptive notch filters (`Q8.15` data / `Q2.22` coefficients / `Q12.27` states, atomic frame-boundary shadow-swap) + 54-bin Hann-windowed Goertzel spectral anomaly monitor (`Q16.15`) + 2-entry AXI-Stream skid buffer.
  - **42 clock cycles = 420 ns @ 100 MHz (0 ns jitter, 2.38 M IMU frames/s)**.
  - **101.24 dB 6-axis SQNR** vs. IEEE-754 FP64 golden model, **0-LSB bit-exact** match vs. C++ reference.
  - **3-Revision Yosys Zynq-7010 (`xc7z010`) Optimization (`v1 → v2 → v3`)**: **-72.4% DSP48E1** (`29 → 16 → 8`, only **10.0%** of chip), **-59.0% FFs** (`6,511 → 2,518 → 2,672`, **7.6%**), **-41.5% biquad critical path depth** (`41 → 24 LUT-6 levels`), **22 `RAM64M` inferred**, **0 combinational loops formally proven** (`yosys scc -expect 0`).
- **Deterministic Embedded Linux PS Engine + Hardware HAL (Pure C++20 + POSIX RT, zero ROS bloat)**:
  - 64B cache-line-aligned lock-free SPSC ring buffer (`acquire`/`release` + cached shadow indices), privilege-aware `SCHED_FIFO` / CPU pinning / `mlockall`, proven **0 heap allocations** over 2,000 RT ticks via global `operator new` guard.
  - **3.9× lower P99** (`153.6 → 39.8 µs`), **3.7× lower P99.9** (`1587.4 → 428.6 µs`), and **5.1× lower mean** tail latency under background contention, even on unprivileged CFS (`SCHED_OTHER+PINNED`).
  - Unified [`IPlAcceleratorBackend`](include/aeroedge/hal/pl_backend.hpp) + Linux [`ZynqUioAxiDmaBackend`](include/aeroedge/hal/uio_axi_dma_backend.hpp) (`O_SYNC` `mmap`, torn-read-safe 64-bit HW timestamp reader, ARMv8 `dsb sy` / x86 `mfence`) + Vivado Zynq-7010 `100 MHz` `.xdc`/`.tcl` flow (`fpga/zynq7010/`).
- **15-State Block-Sparse Quaternion ESKF + 6-DoF SIL + 5-Scenario Fault Injection**:
  - Stack-allocated $SO(3)$ right-multiplicative ESKF with sparse 3×3 block `Fx·P·Fx^T` (`< 1e-14` vs dense, **2.49 µs/ms**), Joseph-form update, reset Jacobian `G`, Mahalanobis $\chi^2$ gating, and PX4-style VO gate-lockup recovery.
  - Cuts coning/sculling-induced attitude RMSE in half (**`0.583° → 0.292°`**) and achieves **100.0% (`201/201`)** magnetic fault rejection while surviving 40 ms packet drops, 100 ms sensor freeze, blind closed-loop 110→210 Hz RPM sweep, and +0.15 rad/s gyro bias jump.

---

## Heterogeneous PS + PL Architecture

```mermaid
flowchart LR
    subgraph SIL["6-DoF UAV SIL + Fault Injector (F1..F5)"]
        IMU["1 kHz–8 kHz 6-Axis IMU<br/>(Quadrature Harmonics)"]
        AID["50 Hz Baro / Mag / VO"]
    end

    subgraph PL["FPGA PL Domain (Synthesizable SV v3, 100 MHz, 42 cyc = 420 ns, 8 DSP48E1)"]
        direction TB
        ING["AXI-Stream Ingress<br/>Q8.15 Saturator + 64-bit HW TS"]
        N1["Stage-1 6ch Pipelined TDF-II Notch<br/>(1 Shared DSP, 24-LUT Path, Atomic Swap)"]
        N2["Stage-2 6ch Pipelined TDF-II Notch<br/>(1 Shared DSP, s_swap_tag)"]
        GZT["54-Bin Hann Goertzel Monitor<br/>(22x RAM64M, 1 Shared DSP, HW IRQ)"]
        SKID["2-Entry AXI-Stream Skid Buffer<br/>(100% Throughput, Backpressure-Safe)"]
        CSR["AXI4-Lite CSR (0x00..0x38)<br/>Shadow Regs + IRQ Latch"]
        ING --> N1 --> N2 --> SKID
        N2 --> GZT
        CSR -.-> N1
        CSR -.-> N2
        GZT -.-> CSR
    end

    subgraph HAL["Unified PS-PL HAL (IPlAcceleratorBackend)"]
        BRIDGE["Verilator VirtualAxiDma (CI/Co-Sim)<br/>OR Linux /dev/uio + AXI-DMA (Zynq-7010)"]
        SPSC["64B-Aligned Lock-Free SPSC Ring<br/>(Zero-Copy, acquire/release)"]
        BRIDGE --> SPSC
    end

    subgraph PS["Embedded Linux PS Domain (C++20 RT, Core-Pinned, 0 Heap Alloc)"]
        ESKF["15-State Block-Sparse ESKF<br/>(2.49 µs/ms, Joseph + χ² Gate)"]
        FSM["5-State Safety Degradation FSM<br/>(NOMINAL → VIB → DEGRADED → SAFE_HOLD)"]
        ESKF --> FSM
        FSM -. "Closed-Loop AXI-Lite Notch Retune" .-> CSR
    end

    IMU --> ING
    SKID --> BRIDGE
    SPSC --> ESKF
    AID --> ESKF
```

---

## Reproducible Benchmark Results

All numbers and figures below are generated automatically by `./run_cosim_benchmark.sh` (and verified inside a clean `ubuntu:24.04` Docker container + GitHub Actions CI) from live Verilator RTL v3 co-simulation and Yosys synthesis.

### 1. Ablation A — Embedded Linux Real-Time Determinism

Measured over 10,000 frames under multi-thread background CPU/memory contention (`Runtime Mode: SCHED_OTHER+PINNED(UNPRIVILEGED)` on cloud container; automatically elevates to `SCHED_FIFO + mlockall` when launched with `--cap-add=SYS_NICE --cap-add=IPC_LOCK --ulimit rtprio=99 --ulimit memlock=-1`):

| Metric | A0 Baseline (`mutex` + heap, unpinned) | A1 AeroEdge-RT (Lock-Free SPSC, 0-alloc, pinned) | Improvement |
| :--- | :---: | :---: | :---: |
| **P50 Latency** | 6.13 µs | **2.31 µs** | **2.7× faster** |
| **P95 Latency** | 83.70 µs | **25.70 µs** | **3.3× faster** |
| **P99 Latency** | 153.63 µs | **39.76 µs** | **3.9× faster** |
| **P99.9 Latency** | 1587.38 µs | **428.56 µs** | **3.7× faster** |
| **Mean Latency** | 28.61 µs | **5.57 µs** | **5.1× faster** |

![Ablation A: Embedded Linux RT Latency CDF](docs/figures/fig1_rt_latency_cdf.png)

### 2. Ablation B — Fixed-Point DSP Fidelity & Attitude Estimation Accuracy

Agile 6-DoF figure-8 flight injected with quadrature-phase 150 Hz + 300 Hz rotor harmonics (physically inducing $SO(3)$ coning & sculling drift):

| Pipeline Variant | Roll RMSE | Pitch RMSE | Yaw RMSE | 3D Att RMSE | Pos RMSE | PL SQNR vs FP64 | PL HW Latency (@100 MHz) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **B0 Raw IMU + ESKF** | 0.365° | 0.270° | 0.369° | 0.583° | 0.0075 m | — | — |
| **B1 PS FP64 Notch + ESKF** | 0.121° | 0.055° | 0.297° | **0.292°** | **0.0068 m** | Golden Ref | — |
| **B2 Verilated PL RTL v3 + ESKF** | **0.121°** | **0.055°** | **0.297°** | **0.292°** | **0.0068 m** | **101.24 dB** | **42 cyc = 420 ns (0 jitter)** |

![DSP PSD Attenuation and Fixed-Point SQNR](docs/figures/fig2_dsp_psd_and_sqnr.png)
![ESKF Attitude RMSE Ablation](docs/figures/fig3_eskf_attitude_rmse.png)

### 3. Five Extreme Fault-Injection Scenarios (F1–F5)

| Scenario | Injected Failure | Detection Latency | Att RMSE | Pos RMSE | Key Safety Metric |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **F1 Blade-Chip Surge** | 4× 150 Hz vibration spike @ `t = 10.0 s` | **112 ms** (PL HW IRQ) | 0.434° | 0.0079 m | Hardware Goertzel IRQ latches & escalates FSM |
| **F2 Dynamic RPM Sweep** | Harmonic sweep 110 → 210 Hz | Blind closed-loop | 0.431° | 0.0080 m | PL Goertzel peak → AXI-Lite atomic shadow-swap |
| **F3 Packet Drop Burst** | 40 ms total IMU packet blackout | **15 ms** | 1.023° | 0.0072 m | `PropagateDropout(dt)` prevents velocity/pos divergence |
| **F4 Sensor Freeze** | 100 ms stuck IMU register | **8 ms** | 0.396° | 0.0070 m | Zero-variance freeze detector isolates stale IMU |
| **F5 Gyro Bias + Mag Fault** | `+0.15 rad/s` gyro step + 3× Mag | **520 ms** | 4.963° | 0.0071 m | **201/201 (100.0%)** Mag $\chi^2$ rejected; zero VO lockup |

![Five Fault-Injection Scenarios Timeline](docs/figures/fig4_fault_injection_timeline.png)

### 4. FPGA Synthesis (`v1 → v2 → v3`) & PS+PL Compute Offload

Real Yosys Xilinx 7-Series synthesis (`yosys synth_xilinx -top aeroedge_pl_top -family xc7` on Zynq-7010 `xc7z010`):

| Resource (`xc7z010` Capacity) | RTL v1 Baseline | RTL v2 (`RAM64M` + Shared Goertzel DSP) | RTL v3 (+ Pipelined Single-DSP Notch) | Total Change (`v1 → v3`) |
| :--- | :---: | :---: | :---: | :---: |
| **DSP48E1** (`80`) | 29 (36.2%) | 16 (20.0%) | **8 (10.0%)** | **-72.4%** |
| **Flip-Flops** (`35,200`) | 6,511 (18.5%) | 2,518 (7.2%) | **2,672 (7.6%)** | **-59.0%** |
| **LUTs** (`17,600`) | 4,062 (23.1%) | 2,459 (14.0%) | **3,654 (20.8%)** | **-10.0%** |
| **Distributed RAM (`RAM64M`)** | 0 | 22 | **22** | Inferred via `ST_CLEAR_RAM` |
| **Biquad Critical Path (`ltp -noff`)** | 41 LUT-6 levels | 41 LUT-6 levels | **24 LUT-6 levels** | **-41.5% logic depth** |
| **Deterministic Frame Latency (@100 MHz)** | 21 cyc (210 ns) | 21 cyc (210 ns) | **42 cyc (420 ns, 0 jitter)** | **2.38 M IMU frames/s** |

Core-1 pinned, 5-pass interleaved PS CPU offload measurement (never conflating Verilator host speed with FPGA silicon):
- **PS-Only (1 kHz IMU DSP + ESKF)**: `2.62 µs/ms`
- **PS-Only (8 kHz IMU DSP + ESKF)**: `3.27 µs/ms`
- **PS+PL Offloaded (1–8 kHz IMU in PL, ESKF in PS)**: **`2.49 µs/ms`** (**23.6% PS CPU saved @ 8 kHz IMU**)

![Zynq-7010 FPGA Utilization and PS CPU Offload](docs/figures/fig5_fpga_resource_and_offload.png)

---

## One-Command Reproduction (Docker & Native Linux)

### Option A: Zero-Setup Docker (Recommended for Reviewers)

```bash
docker build -f docker/Dockerfile -t aeroedge-hetrt .
docker run --rm aeroedge-hetrt
```

To enable real `SCHED_FIFO` + `mlockall` inside Docker on a Linux host:

```bash
docker run --rm \
  --cap-add=SYS_NICE --cap-add=IPC_LOCK \
  --ulimit rtprio=99 --ulimit memlock=-1 \
  aeroedge-hetrt
```

### Option B: Native Ubuntu 24.04

```bash
# Run full math proof, RTL lint + zero-loop proof + Yosys xc7 synthesis,
# C++20 release tests, co-sim benchmarks & 5 publication-grade plots
./run_cosim_benchmark.sh
```

### Option C: Physical Zynq-7010 Vivado OOC Synthesis (PYNQ-Z1 / Zybo Z7-10)

```bash
vivado -mode batch -source fpga/zynq7010/build_vivado_ip.tcl
```

### Verification & Quality Gates

```bash
# 1. Fixed-point SQNR, L1 overflow bounds, Goertzel & ESKF Jacobian proof
python3 scripts/verify_math_spec.py

# 2. Verilator -Wall (0 warnings), Yosys scc (0 loops) & Xilinx xc7 synthesis
./scripts/check_rtl.sh

# 3. Release (-O3 -Werror), ASan+UBSan, and TSan full suites (14 tests x 3 = 42/42 PASS)
cmake --preset release && cmake --build --preset release && ctest --preset release --output-on-failure
cmake --preset asan    && cmake --build --preset asan    && ctest --preset asan    --output-on-failure
cmake --preset tsan    && cmake --build --preset tsan    && ctest --preset tsan    --output-on-failure
```

Inspect the cycle-accurate RTL waveform (`reset`, randomized `tready` backpressure, atomic shadow-swap, and F1 HW anomaly IRQ) in GTKWave:

```bash
gtkwave results/waveforms/pl_fault_backpressure.fst
```

---

## Repository Structure & Documentation

- **`docs/` — Engineering Specifications, Red-Team Audit & Interview Prep**
  - [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — PS/PL partitioning, AXI-Stream/AXI-Lite contracts, Virtual AXI-DMA ring layout, RT thread topology, Safety FSM
  - [`docs/MATH_SPEC.md`](docs/MATH_SPEC.md) — 3-mul TDF-II fixed-point derivation, BIBO $\ell_1$ overflow proof, Goertzel scaling, 15-state ESKF Jacobians & Joseph-form updates
  - [`docs/BENCHMARK_PLAN.md`](docs/BENCHMARK_PLAN.md) — Ablation matrix, honest co-sim timing protocol, F1–F5 acceptance KPIs
  - [`docs/SELF_REVIEW_LOG.md`](docs/SELF_REVIEW_LOG.md) — Adversarial red-team audit log (12 real RTL/TSan/CFS/ESKF/Docker/HAL bugs & optimizations verified)
  - [`docs/INTERVIEW_GUIDE.md`](docs/INTERVIEW_GUIDE.md) — Big-Tech (DJI / Huawei HiSilicon & IAS / BYD / Unitree) technical interview Q&A deep-dive
  - [`docs/RESUME_BULLETS.md`](docs/RESUME_BULLETS.md) — Bilingual STAR-format resume templates backed by measured repo metrics
- **`rtl/` & `fpga/zynq7010/` — Synthesizable SystemVerilog & Vivado Implementation**
  - `rtl/aeroedge_pl_top.sv`, `rtl/biquad_notch_6ch.sv` (v3 pipelined single-DSP), `rtl/spectral_energy_mon.sv` (`RAM64M` + shared DSP), `rtl/axis_reg_slice.sv`
  - `fpga/zynq7010/timing_constraints.xdc`, `fpga/zynq7010/build_vivado_ip.tcl`
- **`sim/` & `include/aeroedge/hal/` — Unified PS-PL HAL (Co-Sim + Physical Zynq UIO)**
  - `include/aeroedge/hal/pl_backend.hpp`, `include/aeroedge/hal/uio_axi_dma_backend.hpp`
  - `sim/include/aeroedge/sim/virtual_axi_dma.hpp`, `sim/src/virtual_axi_dma.cpp`
- **`include/aeroedge/` & `src/` — Embedded Linux C++20 RT Engine**
  - `rt/spsc_ring_buffer.hpp`, `rt/rt_thread.hpp`, `dsp/notch_filter.hpp`, `fusion/eskf.hpp`, `sim/uav_dynamics_sil.hpp`, `fault/fault_injector.hpp`, `src/benchmark_runner.cpp`
- **`tests/` — Verification Suites (14 tests × 3 presets = 42/42 PASS)**
  - `test_pl_rtl_cosim.cpp`, `test_rt_spsc_and_eskf.cpp`, `test_zynq_uio_hal.cpp`, `test_zero_alloc_hotpath.cpp`, `test_env_smoke.cpp`
- **`.github/workflows/ci.yml`, `scripts/`, `docker/`**
  - GitHub Actions 3-job CI (`math-and-rtl`, `cpp20-co-sim-and-sanitizers`, `docker-reproducibility`), `verify_math_spec.py`, `check_rtl.sh`, `plot_benchmarks.py`, `sync_to_gdrive.py`, `docker/Dockerfile`
