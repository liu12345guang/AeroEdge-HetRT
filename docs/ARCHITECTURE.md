# AeroEdge-HetRT System Architecture Specification (SSOT)

- **Version**: `1.0.0` (Milestone 1 Baseline)
- **Target Platform Model**: Heterogeneous SoC (e.g., Xilinx Zynq-7000 / Zynq UltraScale+ MPSoC: ARM Linux PS + FPGA PL) reproduced bit-accurately on standard Linux via **Verilator 5.x** + **Yosys Xilinx 7-Series synthesis** + **Embedded Linux C++20 POSIX RT**.

---

## 1. Architectural Philosophy: Compute Partitioning (PS vs. PL)

`AeroEdge-HetRT` separates deterministic, high-rate streaming DSP from nonlinear matrix state estimation so each domain runs on the hardware best suited to it:

| Domain | Subsystems | Why Here? |
| :--- | :--- | :--- |
| **PL (FPGA / SystemVerilog)** | 1. **AXI-Stream 6-Axis IMU Ingress + Hardware Timestamping**<br>2. **2-Stage Cascaded Dynamic Biquad Notch Bank** (3-multiply TDF-II, `Q8.15` data, `Q2.22` coefficients, `Q12.27` state)<br>3. **Time-Multiplexed 54-Bin Hardware Goertzel Spectral Monitor** ($N=128$, 31.25–445.3 Hz) + **Hardware Anomaly Trigger**<br>4. **AXI-Lite Control/Status Register File** (double-buffered glitch-free coefficient swap)<br>5. **AXI-Stream Output Skid Buffer** (`axis_reg_slice`) | Sub-microsecond, **zero-jitter** deterministic hardware latency at 1–8 kHz IMU rates; native `tvalid`/`tready` backpressure; frees PS CPU from high-rate filtering and spectral scanning. |
| **PS-PL Interconnect** | **Virtual AXI-DMA Engine + Zero-Copy Lock-Free SPSC Ring Buffer** | Models Zynq AXI-DMA scatter-gather/ring transfer into preallocated cache-line-aligned host memory; decouples PL clock-domain simulation from PS RT scheduling while recording exact hardware cycle latency. |
| **PS (Embedded Linux C++20 RT)** | 1. **Privilege-Aware RT Runtime** (`SCHED_FIFO` + `mlockall` + `pthread_setaffinity_np`, graceful fallback)<br>2. **15-State Quaternion ESKF** (`double` / Eigen3)<br>3. **Closed-Loop Adaptive Notch Tuner** (reads PL peak bin -> updates AXI-Lite shadow regs)<br>4. **Fault-Injection Engine & Safe-Degradation FSM** | Nonlinear $SO(3)$ kinematics, $15 \times 15$ Joseph-form covariance updates, and Mahalanobis $\chi^2$ innovation gating are best executed in 64-bit floating point on PS cores. |

### End-to-End Dataflow

```mermaid
flowchart LR
    SIL["6-DoF UAV SIL + Fault Injector<br/>(1000 Hz IMU, 50 Hz Baro/Mag/VO)"] -->|"AXI-Stream (6x Q8.15 + tlast)"| PL_IN["PL: Ingress + HW Timestamp"]
    subgraph PL["FPGA Programmable Logic (Verilator Cycle-Accurate RTL @ 100 MHz)"]
        PL_IN --> NOTCH["2-Stage Cascaded Dynamic Notch<br/>(f0 + 2*f0, 3-mul TDF-II)"]
        PL_IN --> GOERTZEL["54-Bin Goertzel Spectral Monitor<br/>(N=128 Hann Window)"]
        GOERTZEL --> TRIG["HW Anomaly Threshold + Hysteresis"]
        NOTCH --> SKID["axis_reg_slice (2-Entry Skid Buffer)"]
        AXIL["AXI-Lite CSR + Shadow Coeff Bank"] -->|"Atomic Swap on tlast"| NOTCH
        TRIG --> AXIL
    end
    SKID -->|"AXI-Stream Out"| VDMA["Virtual AXI-DMA Bridge"]
    VDMA -->|"Zero-Copy Push"| SPSC1["Lock-Free SPSC RingBuffer #1<br/>(64B Cache-Line Aligned)"]
    subgraph PS["Embedded Linux PS (C++20 RT, Zero-Alloc Hot Path)"]
        SPSC1 --> RT["RT Fusion Thread (Core 1, SCHED_FIFO/80)<br/>15-State Quaternion ESKF + Fault FSM"]
        RT -->|"Shadow Coeff Update (AXI-Lite)"| AXIL
        RT -->|"Zero-Copy Push"| SPSC2["Lock-Free SPSC RingBuffer #2"]
        SPSC2 --> LOG["Non-RT Telemetry & Benchmark Logger (Core 2)"]
    end
```

---

## 2. PL Hardware Interface Contracts

### 2.1 AXI-Stream Frame Format (`s_axis` / `m_axis`)

- **Clock & Reset**: Single synchronous clock `clk` (nominal target $f_{\text{clk}} = 100\,\text{MHz}$, period $10\,\text{ns}$), synchronous active-low reset `rst_n`.
- **Bus Width**: `DATA_WIDTH = 32` bits.
  - Lower 24 bits `[23:0]` carry signed `Q8.15` fixed-point sample (`int24_t`, sign-extended to 32 bits in `[31:24]`).
- **Frame Structure (1 IMU Sample = 6 Consecutive AXI-Stream Beats)**:
  - Beat 0: `gyro_x` (`tlast = 0`)
  - Beat 1: `gyro_y` (`tlast = 0`)
  - Beat 2: `gyro_z` (`tlast = 0`)
  - Beat 3: `accel_x` (`tlast = 0`)
  - Beat 4: `accel_y` (`tlast = 0`)
  - Beat 5: `accel_z` (`tlast = 1`)
- **Backpressure Contract**:
  - Strict AXI4-Stream compliance: once `tvalid` is asserted, `tdata` and `tlast` MUST remain stable until `tvalid && tready` on a rising `clk` edge.
  - Output stage passes through [`axis_reg_slice.sv`](../rtl/axis_reg_slice.sv), ensuring purely registered `m_axis_*` and `s_axis_tready` ports with zero combinational loops.
  - Every RTL module must pass `verilator --lint-only -Wall` with zero warnings and randomized `tvalid`/`tready` backpressure tests with zero drops and zero deadlocks.

### 2.2 AXI-Lite Control & Status Register (CSR) Map

32-bit word-aligned register interface (`awaddr`/`araddr` byte offsets):

| Offset | Name | Access | Description |
| :--- | :--- | :--- | :--- |
| `0x00` | `CTRL` | R/W | `[0]` `enable` (1=active), `[1]` `notch1_bypass`, `[2]` `notch2_bypass`, `[3]` `shadow_commit` (write 1 to arm atomic swap on next frame boundary `tlast`), `[4]` `fault_irq_clear` (W1C), `[5]` `soft_reset` (self-clearing) |
| `0x04` | `STATUS` | RO | `[0]` `busy`, `[1]` `shadow_pending`, `[2]` `vibration_fault_latched`, `[3]` `spectral_window_ready`, `[7:4]` `saturation_count_sat` (saturating counter of Q8.15 output clips) |
| `0x08` | `NOTCH1_B0` | R/W | Stage 1 fundamental notch $b_0$ in signed `Q2.22` (25-bit sign-extended to 32b), shadow register |
| `0x0C` | `NOTCH1_B1` | R/W | Stage 1 fundamental notch $b_1$ ($= a_1$) in signed `Q2.22`, shadow register |
| `0x10` | `NOTCH1_A2` | R/W | Stage 1 fundamental notch $a_2$ in signed `Q2.22`, shadow register |
| `0x14` | `NOTCH2_B0` | R/W | Stage 2 second-harmonic notch $b_0$ in signed `Q2.22`, shadow register |
| `0x18` | `NOTCH2_B1` | R/W | Stage 2 second-harmonic notch $b_1$ ($= a_1$) in signed `Q2.22`, shadow register |
| `0x1C` | `NOTCH2_A2` | R/W | Stage 2 second-harmonic notch $a_2$ in signed `Q2.22`, shadow register |
| `0x20` | `FAULT_ENERGY_THRESH` | R/W | Unsigned 32-bit scaled peak spectral energy threshold triggering vibration anomaly |
| `0x24` | `FAULT_HYST_CFG` | R/W | `[7:0]` consecutive anomalous windows required to assert `vibration_fault_latched`; `[15:8]` Goertzel input channel select (`0..5`, default `0` = `gyro_x` or energy-summed gyro norm mode when `[16]=1`) |
| `0x28` | `PEAK_BIN_STATUS` | RO | `[7:0]` dominant frequency bin $k_{\max} \in [4, 57]$; `[31:16]` completed window sequence counter |
| `0x2C` | `PEAK_ENERGY` | RO | Unsigned 32-bit peak bin energy $E_{\max} = \lfloor |X[k_{\max}]|^2 / 2^{22} \rfloor$ (`Q24.8`) |
| `0x30` | `TOTAL_ENERGY` | RO | Unsigned 32-bit summed energy across monitored band $[k_{\min}, k_{\max}]$ (`Q24.8`) |
| `0x34` | `HW_TIMESTAMP_LO` | RO | Lower 32 bits of free-running 64-bit PL clock cycle counter latched on latest `tlast` |
| `0x38` | `HW_TIMESTAMP_HI` | RO | Upper 32 bits of latched 64-bit PL cycle counter |

#### Glitch-Free Coefficient Hot-Swap Protocol
1. PS computes updated Stage 1 ($f_0$) and Stage 2 ($2 f_0$) coefficients in `Q2.22` and writes `0x08..0x1C` (shadow bank).
2. PS writes `CTRL.shadow_commit = 1`. Active coefficients remain untouched mid-frame.
3. On the exact cycle an output frame completes (`m_axis_tvalid && m_axis_tready && m_axis_tlast`), PL atomically copies the shadow bank to the active bank and clears `STATUS.shadow_pending`. Thus all 6 IMU axes always share identical filter parameters per timestamp, and intermediate partial updates can never corrupt the filter poles.

---

## 3. PS Embedded Linux Real-Time Thread & Memory Architecture

### 3.1 Thread Topology & Core Pinning

On a 4-core Linux system (matching both our cloud VM and typical embedded ARM quad-core SoCs like Cortex-A53/A72):

| Thread | Core Affinity | Scheduling Policy / Priority | Hot-Path Rules | Responsibility |
| :--- | :--- | :--- | :--- | :--- |
| **Virtual-PL / DMA Thread** | Core 0 | `SCHED_FIFO` prio 75 (fallback `SCHED_OTHER`) | Preallocated buffers only; `VerilatedContext::threads(1)` | Steps 6-DoF SIL + Fault Injector + Verilated `aeroedge_pl_top` + pushes filtered `ImuFramePacket` into SPSC #1 |
| **RT Sensor-Fusion Thread** | Core 1 (isolated hot core) | `SCHED_FIFO` prio 80 (fallback `SCHED_OTHER`) | **ZERO** `malloc`/`new`, **ZERO** `std::mutex`, **ZERO** `std::cout`/file I/O | Pops `ImuFramePacket` from SPSC #1, executes 15-state ESKF, evaluates Fault-Degradation FSM, computes adaptive notch updates, pushes `TelemetryRecord` to SPSC #2 |
| **Non-RT Telemetry & Benchmark Thread** | Core 2 | `SCHED_OTHER` (normal) | Standard I/O allowed | Drains SPSC #2, writes CSV/JSON logs, collects latency histograms (P50/P99/P99.9) |
| **OS / Control Thread** | Core 3 / unpinned | `SCHED_OTHER` | Standard | Startup, teardown, signal handling |

### 3.2 Privilege-Aware Real-Time Initialization

Because unprivileged containers and cloud VMs typically have `RLIMIT_RTPRIO = 0` (`CAP_SYS_NICE` unavailable):
1. `RtRuntime::ConfigureThread(core_id, rt_prio)` attempts in order:
   - `pthread_setaffinity_np` (always attempted; works without root on Linux).
   - `mlockall(MCL_CURRENT | MCL_FUTURE)` (attempted if `RLIMIT_MEMLOCK` permits; logs status cleanly if `EPERM`/`ENOMEM`).
   - `pthread_setschedparam(..., SCHED_FIFO, ...)` (attempted if `RLIMIT_RTPRIO >= rt_prio` or `CAP_SYS_NICE`; gracefully falls back to `SCHED_OTHER` with explicit `rt_mode = "DEGRADED_UNPRIVILEGED"` recorded in benchmark metadata so results never misrepresent kernel privilege state).
2. In Docker on a Linux host with RT rights, full `SCHED_FIFO + mlockall` activates automatically via:
   `docker run --cap-add=SYS_NICE --cap-add=IPC_LOCK --ulimit rtprio=99 --ulimit memlock=-1 ...`

### 3.3 Cache-Line-Aligned Lock-Free SPSC Ring Buffer

- **Capacity**: Compile-time power of two (`N = 1024`, mask `N - 1`), statically preallocated (`std::array<T, N>`).
- **False-Sharing Elimination**:
  - `head_` (producer write index) placed on its own 64-byte cache line (`alignas(64)`).
  - `tail_` (consumer read index) placed on a separate 64-byte cache line (`alignas(64)`).
  - Cached shadow indices (`cached_tail_` on producer cache line, `cached_head_` on consumer cache line) avoid cross-core cache-line bouncing on the common non-full/non-empty path.
- **Memory Ordering Proof**:
  - Producer `TryPush(item)`: writes `buffer_[head & mask] = item`, then `head_.store(next, std::memory_order_release)`. Reads `tail_.load(std::memory_order_acquire)` only when `next == cached_tail_`.
  - Consumer `TryPop(out)`: reads `head_.load(std::memory_order_acquire)` when `tail == cached_head_`, copies `out = buffer_[tail & mask]`, then `tail_.store(next, std::memory_order_release)`.
  - Verified under ThreadSanitizer (`ctest --preset tsan`) with multi-million-message stress tests.

### 3.4 Zero-Allocation Hot-Path Proof

A dedicated unit test overrides global `operator new` with a thread-local allocation counter guard (`ScopedNoHeapAllocGuard`) active during RT loop execution, mathematically asserting **`heap_alloc_count == 0`** across thousands of ESKF + FSM + ring-buffer iterations.

---

## 4. Fault-Degradation State Machine (Safety FSM)

```mermaid
stateDiagram-v2
    [*] --> NOMINAL
    NOMINAL --> VIBRATION_ADAPTING : PL vibration_fault_latched OR peak_energy > thresh
    VIBRATION_ADAPTING --> NOMINAL : Filtered residual & PL energy nominal for 200 ms
    VIBRATION_ADAPTING --> DEGRADED_HIGH_VIB : Energy stays critical after notch retune (inflate IMU Q/R)
    NOMINAL --> DEGRADED_SENSOR_FAULT : IMU freeze / packet drop / Mahalanobis chi2 reject streak
    DEGRADED_HIGH_VIB --> SAFE_HOLD : Persistent divergence (trace(P_theta) > limit)
    DEGRADED_SENSOR_FAULT --> SAFE_HOLD : Multi-sensor loss or attitude covariance > limit
    DEGRADED_HIGH_VIB --> NOMINAL : Healthy recovery hysteresis (500 ms)
    DEGRADED_SENSOR_FAULT --> NOMINAL : Healthy recovery hysteresis (500 ms)
```

- **`NOMINAL`**: Standard IMU noise parameters ($Q_{\text{nom}}$), normal fusion rate.
- **`VIBRATION_ADAPTING`**: PL detected abnormal rotor tone; PS immediately updates Stage 1 & Stage 2 notch shadow registers (`f0 = k_peak * fs / N`, `2*f0`) and moderately inflates gyro/accel process noise ($2\times$).
- **`DEGRADED_HIGH_VIB`**: Vibration persists despite dynamic notching (e.g., severe mechanical damage); PS inflates IMU process noise ($5\times$) and increases trust in low-frequency Baro/Mag/VO aiding.
- **`DEGRADED_SENSOR_FAULT`**: Triggered by IMU sample freeze (zero-variance streak $\ge 10$ ticks), timestamp gap (dropped frames), or consecutive Mahalanobis $\chi^2$ rejections (e.g., sudden gyro/accel bias step); rejects outlier aiding measurements or switches to bias-re-estimation / covariance inflation.
- **`SAFE_HOLD`**: Attitude uncertainty exceeds safe flight envelope (`sqrt(trace(P_theta)) > 10 deg`); flags safety fallback output.

---

## 5. Core C++20 Module Interface Contracts

All modules live under `namespace aeroedge`:

1. `include/aeroedge/rt/spsc_ring_buffer.hpp` — `template <typename T, std::size_t Capacity> class SpscRingBuffer`
2. `include/aeroedge/rt/rt_thread.hpp` — `struct RtConfig`, `struct RtStatus`, `class RtThread`
3. `include/aeroedge/common/types.hpp` — `ImuSample`, `AuxMeasurement` (Baro/Mag/VO), `ImuFramePacket` (64B-aligned POD), `EskfState`, `FaultEvent`, `SafetyState`, `TelemetryRecord`
4. `include/aeroedge/dsp/notch_filter.hpp` — Float64 & Q2.22 coefficient generator + CPU float reference cascaded notch (for PS-only ablation baseline)
5. `include/aeroedge/fusion/eskf.hpp` — `class Eskf` (15-state quaternion ESKF with `Predict(imu, dt)`, `UpdateBaro`, `UpdateMag`, `UpdateVo`, `InflateImuNoise`, `Reset`)
6. `include/aeroedge/fault/fault_injector.hpp` — `class FaultInjector` (5 configurable fault profiles) & `class SafetyFsm`
7. `include/aeroedge/sim/uav_dynamics_sil.hpp` — `class UavDynamicsSil` (6-DoF rigid-body trajectory & synthetic noisy IMU/Baro/Mag/VO generator)
8. `sim/include/aeroedge/sim/virtual_axi_dma.hpp` — `class VirtualAxiDma` (drives Verilated `Vaeroedge_pl_top` via AXI-Stream + AXI-Lite, tracks exact PL cycle latency, supports FST trace export)
