# AeroEdge-HetRT Documentation Index (SSOT)

This directory holds the Single Source of Truth (SSOT) engineering specifications, red-team audit log, interview guide, resume templates, and curated figures for **AeroEdge-HetRT**.

## Core Documents

- [`ARCHITECTURE.md`](ARCHITECTURE.md) — PS/PL compute partitioning, AXI-Stream & AXI-Lite CSR/shadow-swap contracts, Virtual AXI-DMA zero-copy ring protocol, Linux C++20 RT thread topology, and 5-state Fault-Degradation FSM.
- [`MATH_SPEC.md`](MATH_SPEC.md) — 3-multiply TDF-II fixed-point notch filter (`Q8.15`/`Q2.22`/`Q12.27`) with BIBO $\ell_1$-norm overflow proof, 54-bin Goertzel spectral monitor (`Q16.15`), and 15-state Quaternion ESKF Jacobians & Joseph-form updates (verified by `scripts/verify_math_spec.py`).
- [`BENCHMARK_PLAN.md`](BENCHMARK_PLAN.md) — Honest cycle-accurate PL + Yosys Zynq-7000 metrics, PS RT determinism ablation, 5 extreme fault-injection scenarios, and Big-Tech acceptance KPIs.
- [`SELF_REVIEW_LOG.md`](SELF_REVIEW_LOG.md) — Adversarial self-review audit log documenting 12 real RTL, TSan, Linux CFS, ESKF, Docker, and HAL defects uncovered and resolved (including RTL `v1 → v2 → v3` reduction of -72.4% DSP48E1, -59.0% FF, and -41.5% critical path depth).
- [`INTERVIEW_GUIDE.md`](INTERVIEW_GUIDE.md) — Big-Tech (DJI / Huawei HiSilicon & IAS / BYD / Unitree / Autonomous Driving) deep-dive technical Q&A and 30-second elevator pitch.
- [`RESUME_BULLETS.md`](RESUME_BULLETS.md) — Bilingual Chinese & English STAR-format resume project bullets ready for Big-Tech applications.
- [`HANDOFF.md`](HANDOFF.md) — Repository state, GitHub publishing commands, and Google Drive mirror notes.
- [`GEMINI_REVIEW_PROMPT_M1.md`](GEMINI_REVIEW_PROMPT_M1.md) — Archived Milestone-1 external review prompt (optional).

## Curated Figures (`docs/figures/`)

1. [`fig1_rt_latency_cdf.png`](figures/fig1_rt_latency_cdf.png) — Ablation A: RT dispatch+compute latency CDF & tail reduction (P99 3.9×, P99.9 3.7×).
2. [`fig2_dsp_psd_and_sqnr.png`](figures/fig2_dsp_psd_and_sqnr.png) — Ablation B: Welch PSD harmonic suppression & 101.24 dB PL fixed-point SQNR.
3. [`fig3_eskf_attitude_rmse.png`](figures/fig3_eskf_attitude_rmse.png) — Ablation B: 3D attitude error time-series & RMSE halving (`0.583° → 0.292°`).
4. [`fig4_fault_injection_timeline.png`](figures/fig4_fault_injection_timeline.png) — Scenarios F1–F5 fault-injection recovery, HW IRQ latency, & 100% Mag $\chi^2$ rejection.
5. [`fig5_fpga_resource_and_offload.png`](figures/fig5_fpga_resource_and_offload.png) — Yosys Zynq-7010 (`xc7z010`) `v1 → v3` optimization (-72% DSP, -59% FF) & Core-1 interleaved PS CPU offload.
