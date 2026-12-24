# AeroEdge-HetRT — 大厂求职简历精修模板（中英双语 STAR 版）

可直接复制到 **大疆（飞控/嵌入式/图传）、华为（海思/车BU/2012实验室）、比亚迪、小米机器人、宇树科技、自动驾驶域控** 简历的“项目经历”板块。所有指标均与本仓库实测报告及 CI 可复现结果 100% 一致。

---

## 一、 中文简历版（推荐：嵌入式 Linux + FPGA 异构 / 飞控 / 机器人系统岗）

**AeroEdge-HetRT：面向无人机的嵌入式 Linux（PS）+ FPGA（PL）异构确定性实时传感融合与故障诊断引擎**  
*技术栈：SystemVerilog, Verilator, Yosys (Xilinx Zynq-7000), Vivado XDC/Tcl, C++20, POSIX RT, Lock-Free SPSC, Eigen3, Linux UIO/AXI-DMA, Docker, GitHub Actions*  
*GitHub：https://github.com/liu12345guang/AeroEdge-HetRT*

- **异构架构与可综合 FPGA 加速核（PL 端）**：独立设计实现基于 AXI-Stream / AXI4-Lite 的可综合多级动态自适应陷波（6 通道时分复用 3-mul TDF-II，`Q8.15`/`Q2.22`/`Q12.27`，帧边界原子影子寄存器切换）与 54-bin Hann 窗 Goertzel 频谱异常硬件中断核；经 3 轮 Yosys Zynq-7010（`xc7z010`）迭代优化（`ST_CLEAR_RAM` 推断 22×`RAM64M`、共享乘法器深度流水拆分 41 级组合关键路径至 24 级），将 **DSP48E1 从 29 压降至 8（-72.4%，仅占芯片 10%）**、**FF 从 6,511 降至 2,672（-59.0%）**，实现 **42 cycles = 420 ns @ 100 MHz（0 ns 抖动，2.38 M frames/s）**，相对 FP64 Golden Model 达 **101.24 dB SQNR（0-LSB 比特精确）**，8 kHz IMU 下卸载 **23.6%** PS 算力。
- **嵌入式 Linux 硬实时框架与硬件抽象层（PS 端）**：零 ROS 依赖纯 C++20 + POSIX RT 实现 64B Cache-Line 对齐无锁 SPSC 环形缓冲（`acquire`/`release` + Shadow Index 消除伪共享）、权限感知 `SCHED_FIFO`/绑核/`mlockall` 调度，并通过全局 `operator new` 守卫严格证明 **2,000 帧热路径 0 次堆分配**；多线程压力下实现 **P99 降低 3.9×（153.6 → 39.8 µs）、P99.9 降低 3.7×（1587.4 → 428.6 µs）**；构建统一 PS-PL HAL，同时支持 Verilator 周期精确协同仿真与真机 Linux `/dev/uio` mmap + AXI-DMA 驱动（含防撕裂 64-bit 硬件时间戳与 ARMv8 `dsb sy` 屏障）。
- **15 维块稀疏 ESKF 与全链路自动化验证**：手写右乘四元数 15 维 ESKF（3×3 分块稀疏 `Fx·P·Fx^T` 将单帧融合压至 **2.49 µs/ms**，Joseph 形式协方差更新 + Reset Jacobian `G` + 马氏距离 $\chi^2$ 门控 + PX4 风格 VO 防锁死恢复），在 6-DoF 强谐波（150/300 Hz）仿真下将姿态 RMSE 减半（**`0.583° → 0.292°`**）；在 5 类极端故障注入（桨叶缺口、110→210 Hz 扫频、40 ms 丢包、100 ms 冻结、陀螺阶跃+3×磁干扰）中实现 **100%（201/201）坏磁拒止** 与 `8–112 ms` 故障检测，全仓库通过 Verilator `-Wall` 零警告、Yosys 零组合环形式化校验、**42/42 Release/ASan/TSan 测试** 及 Docker + GitHub Actions 一键复现。

---

## 二、 中文简历精简版（适合 1 页紧凑型简历，4 行高密度）

- **PL 端 FPGA 加速（SystemVerilog / Yosys xc7z010）**：设计双级联 6 通道 TDF-II 动态陷波与 54-bin Goertzel 频谱监测 IP（AXI-Stream 2-entry skid buffer + 原子影子切换）；经 3 轮综合迭代（`RAM64M` 推断 + 单 DSP 流水拆解 41→24 级关键路径），**DSP48E1 降 72.4%（29→8）、FF 降 59.0%（6511→2672）**，确定性延迟 **420 ns @ 100 MHz（0 抖动，101.24 dB SQNR）**，8 kHz IMU 下节省 **23.6%** PS CPU。
- **PS 端 Linux C++20 实时引擎**：纯 C++20 实现 64B 对齐无锁 SPSC（`acquire/release`）、绑核与 `SCHED_FIFO`、统一 Verilator / Linux `/dev/uio` AXI-DMA HAL；通过 `operator new` 守卫证明热路径 **0 堆分配**，压测 **P99 降 3.9×、P99.9 降 3.7×**。
- **飞控算法与故障注入闭环**：手写 15 维块稀疏四元数 ESKF（`2.49 µs/ms`、Joseph 更新、PX4 风格 VO 门控防锁死），消除高频圆锥漂移使姿态 RMSE 减半（**0.583°→0.292°**）；5 场景极限故障注入达成 **100% 坏磁拒止** 与 `8–112 ms` 硬件/软件检出。
- **工程化验证闭环**：Verilator `-Wall` 0 警告、Yosys 零组合环校验、**Release/ASan/TSan 42/42 全绿**、1.8 MB GTKWave 波形、Vivado Zynq-7010 `.xdc`/`.tcl` 及 Docker + GitHub Actions 一键复现。

---

## 三、 English Resume Bullets (Global / Overseas Robotics & Embedded Roles)

**AeroEdge-HetRT — PS+PL Heterogeneous Embedded-Linux (C++20 RT) & FPGA UAV Sensor-Fusion Engine**  
*SystemVerilog, Verilator, Yosys (Zynq-7010), Vivado XDC/Tcl, C++20, POSIX RT, Lock-Free SPSC, Eigen3, Linux UIO/AXI-DMA, Docker, CI*

- Architected a synthesizable Xilinx Zynq-7010 (`xc7z010`) AXI-Stream/AXI4-Lite accelerator combining dual 6-ch 3-mul TDF-II dynamic notch filters (`Q8.15`/`Q2.22`/`Q12.27`, atomic frame-boundary shadow-swap) and a 54-bin Goertzel spectral anomaly IRQ engine; iteratively optimized synthesis across 3 revisions (`RAM64M` inference + pipelined single-DSP sharing cutting critical path from **41 → 24 LUT-6 levels**), reducing **DSP48E1 by 72.4% (29 → 8, 10% chip)** and **FFs by 59.0% (6,511 → 2,672)** at **420 ns deterministic latency (0 ns jitter, 101.24 dB SQNR vs. FP64)** while offloading **23.6%** PS CPU at 8 kHz IMU.
- Built a zero-ROS C++20 POSIX RT engine featuring a 64B cache-line-aligned lock-free SPSC ring buffer (`acquire`/`release`), CPU affinity/`SCHED_FIFO`, and a unified PL HAL supporting both Verilator cycle-accurate co-sim and Linux `/dev/uio` `mmap` AXI-DMA; proved **0 heap allocations** over 2,000 RT ticks via global `operator new` guard and achieved **3.9× lower P99** (`153.6 → 39.8 µs`) and **3.7× lower P99.9** latency under contention.
- Implemented a stack-allocated 15-state block-sparse Quaternion ESKF (`2.49 µs/ms`, Joseph form, reset Jacobian, $\chi^2$ gating, PX4-style VO gate-lockup recovery) with 6-DoF SIL and 5 fault-injection scenarios, halving attitude RMSE under 150/300 Hz rotor harmonics (**`0.583° → 0.292°`**) with **100% (201/201)** magnetometer fault rejection; enforced via **42/42 Release/ASan/TSan tests**, Yosys zero-loop checks, Docker, and GitHub Actions CI.
