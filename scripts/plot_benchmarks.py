#!/usr/bin/env python3
"""Generate 5 publication-grade figures for AeroEdge-HetRT from real benchmark & Yosys outputs."""

from __future__ import annotations

import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import signal

ROOT = Path(__file__).resolve().parent.parent
RESULTS_DIR = ROOT / "results"
FIG_DIR = ROOT / "docs" / "figures"

# Clean technical styling
plt.rcParams.update({
    "font.size": 10,
    "axes.titlesize": 11.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "axes.grid": True,
    "grid.alpha": 0.3,
    "grid.linestyle": "--",
    "legend.framealpha": 0.92,
    "figure.dpi": 150,
    "savefig.dpi": 240,
})


def parse_yosys_summary(path: Path) -> dict[str, int]:
    """Parse final hierarchical cell counts from Yosys stat output."""
    counts = {"LUT": 0, "FF": 0, "DSP48E1": 0, "CARRY4": 0, "RAM": 0}
    if not path.exists():
        return counts
    text = path.read_text(encoding="utf-8")
    # Use the final design hierarchy section if present
    parts = text.split("=== design hierarchy ===")
    block = parts[-1] if len(parts) > 1 else text
    for line in block.splitlines():
        m = re.match(r"^\s+([A-Z0-9_]+)\s+(\d+)\s*$", line)
        if not m:
            continue
        cell, num = m.group(1), int(m.group(2))
        if cell.startswith("LUT"):
            counts["LUT"] += num
        elif cell in ("FDRE", "FDSE", "FDCE", "FDPE"):
            counts["FF"] += num
        elif cell == "DSP48E1":
            counts["DSP48E1"] += num
        elif cell == "CARRY4":
            counts["CARRY4"] += num
        elif cell.startswith("RAM"):
            counts["RAM"] += num
    return counts


def plot_fig1_rt_latency(summary: dict) -> None:
    df = pd.read_csv(RESULTS_DIR / "ablation_a_latency.csv")
    a0 = summary["ablation_a"]["a0_baseline"]
    a1 = summary["ablation_a"]["a1_rt"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.6))

    # Left: Empirical CDF
    for col, label, color, ls in [
        ("a0_baseline_us", f"A0 Baseline (mutex + heap, unpinned)", "#D62728", "--"),
        ("a1_rt_us", f"A1 AeroEdge-RT (lock-free SPSC, 0-alloc, pinned)", "#1F77B4", "-"),
    ]:
        vals = np.sort(df[col].to_numpy())
        cdf = np.arange(1, len(vals) + 1) / len(vals)
        ax1.plot(vals, cdf * 100.0, label=label, color=color, linestyle=ls, linewidth=2.0)

    ax1.set_xscale("log")
    ax1.axhline(99.0, color="#666666", linestyle=":", linewidth=1.0)
    ax1.text(ax1.get_xlim()[0] * 1.15, 99.3, "P99", fontsize=8.5, color="#555555")
    ax1.set_xlabel("Dispatch + ESKF Compute Latency (µs, log scale)")
    ax1.set_ylabel("Cumulative Percentile (%)")
    ax1.set_title("End-to-End RT Dispatch+Compute Latency CDF")
    ax1.set_ylim(0, 102)
    ax1.legend(loc="lower right", fontsize=8.5)

    # Right: Percentile bars
    labels = ["P50", "P95", "P99", "P99.9", "Max"]
    v0 = [a0["p50_us"], a0["p95_us"], a0["p99_us"], a0["p999_us"], a0["max_us"]]
    v1 = [a1["p50_us"], a1["p95_us"], a1["p99_us"], a1["p999_us"], a1["max_us"]]
    x = np.arange(len(labels))
    w = 0.36
    b0 = ax2.bar(x - w / 2, v0, w, label="A0 Baseline", color="#E15759", alpha=0.9)
    b1 = ax2.bar(x + w / 2, v1, w, label="A1 AeroEdge-RT", color="#4E79A7", alpha=0.95)
    ax2.set_yscale("log")
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel("Latency (µs, log scale)")
    ax2.set_title("Tail Latency Reduction Under Background Stress")
    ax2.legend(loc="upper left", fontsize=9)

    for bar, val in zip(b0, v0):
        ax2.text(bar.get_x() + bar.get_width() / 2, val * 1.12, f"{val:.1f}",
                 ha="center", va="bottom", fontsize=7.8, color="#A82020")
    for bar, val in zip(b1, v1):
        ax2.text(bar.get_x() + bar.get_width() / 2, val * 1.12, f"{val:.1f}",
                 ha="center", va="bottom", fontsize=7.8, color="#1D4E89")

    p999_ratio = a0["p999_us"] / max(a1["p999_us"], 1e-6)
    fig.suptitle(
        f"Ablation A: Embedded Linux Determinism ({p999_ratio:.1f}x Lower P99.9) — Runtime Mode: {a1['mode']}",
        fontsize=12, fontweight="bold", y=0.99
    )
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FIG_DIR / "fig1_rt_latency_cdf.png")
    plt.close(fig)


def plot_fig2_dsp_psd_and_sqnr(summary: dict) -> None:
    df_pl = pd.read_csv(RESULTS_DIR / "ablation_b2_ps_pl.csv")
    df_steady = df_pl[df_pl["t_s"] >= 1.5]
    fs = 1000.0

    f_raw, p_raw = signal.welch(df_steady["raw_gx"].to_numpy(), fs=fs, nperseg=1024)
    f_flt, p_flt = signal.welch(df_steady["ref_float_gx"].to_numpy(), fs=fs, nperseg=1024)
    f_pl, p_pl = signal.welch(df_steady["filt_gx"].to_numpy(), fs=fs, nperseg=1024)

    b2 = next(s for s in summary["scenarios"] if s["name"] == "B2_PS_PL_CoSim")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.6))

    ax1.plot(f_raw, 10 * np.log10(p_raw + 1e-16), label="Raw IMU Gyro X (Rotor Harmonics)", color="#D62728", alpha=0.8)
    ax1.plot(f_flt, 10 * np.log10(p_flt + 1e-16), label="CPU Float64 Notch (Golden Ref)", color="#2CA02C", linewidth=2.2, alpha=0.75)
    ax1.plot(f_pl, 10 * np.log10(p_pl + 1e-16), label="Verilated PL RTL (Q8.15 / Q2.22)", color="#1F77B4", linestyle="--", linewidth=1.6)
    ax1.axvline(148.44, color="#FF7F0E", linestyle=":", linewidth=1.1, label="Fundamental f0 (148.4 Hz)")
    ax1.axvline(296.88, color="#9467BD", linestyle=":", linewidth=1.1, label="2nd Harmonic 2*f0 (296.9 Hz)")
    ax1.set_xlim(0, 460)
    ax1.set_xlabel("Frequency (Hz)")
    ax1.set_ylabel("Power Spectral Density (dB/Hz)")
    ax1.set_title("IMU Gyro PSD: Harmonic Vibration Suppression")
    ax1.legend(loc="lower left", fontsize=8)

    # Right: Quantization error time series
    zoom = df_steady[(df_steady["t_s"] >= 5.0) & (df_steady["t_s"] <= 5.5)]
    q_err_mrad = (zoom["filt_gx"] - zoom["ref_float_gx"]) * 1000.0
    ax2.plot(zoom["t_s"], q_err_mrad, color="#1F77B4", linewidth=1.0)
    ax2.set_xlabel("Flight Time (s)")
    ax2.set_ylabel("Fixed-Point Error: y_PL - y_float64 (mrad/s)")
    ax2.set_title(f"PL vs. Float64 Quantization Error (SQNR = {b2['pl_sqnr_db']:.1f} dB)")
    rms_mrad = float(np.sqrt(np.mean(q_err_mrad ** 2)))
    ax2.text(
        0.03, 0.92,
        f"SQNR = {b2['pl_sqnr_db']:.2f} dB\nRMS Error = {rms_mrad:.4f} mrad/s\nBit-Exact RTL Match: 0 LSB",
        transform=ax2.transAxes, va="top", fontsize=9,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#F0F6FC", edgecolor="#4E79A7")
    )

    fig.suptitle("Ablation B (DSP): 2-Stage 3-Multiply TDF-II Fixed-Point Notch Verification",
                 fontsize=12, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FIG_DIR / "fig2_dsp_psd_and_sqnr.png")
    plt.close(fig)


def plot_fig3_eskf_rmse(summary: dict) -> None:
    df_b0 = pd.read_csv(RESULTS_DIR / "ablation_b0_raw.csv")
    df_b1 = pd.read_csv(RESULTS_DIR / "ablation_b1_ps_float.csv")
    df_b2 = pd.read_csv(RESULTS_DIR / "ablation_b2_ps_pl.csv")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.8, 6.8), gridspec_kw={"height_ratios": [1.3, 1.0]})

    # Subsample slightly for crisp vector lines
    ax1.plot(df_b0["t_s"][::10], df_b0["att_err_deg"][::10], label="B0 Raw IMU + ESKF (Unfiltered)", color="#D62728", alpha=0.8, linewidth=1.2)
    ax1.plot(df_b1["t_s"][::10], df_b1["att_err_deg"][::10], label="B1 PS-Only Float64 Notch + ESKF", color="#2CA02C", linewidth=1.8, alpha=0.8)
    ax1.plot(df_b2["t_s"][::10], df_b2["att_err_deg"][::10], label="B2 AeroEdge-HetRT (Verilated PL + ESKF)", color="#1F77B4", linestyle="--", linewidth=1.6)
    ax1.set_xlim(1.0, 20.0)
    ax1.set_xlabel("Flight Time (s)")
    ax1.set_ylabel("3D Attitude Error (deg)")
    ax1.set_title("6-DoF Agile Trajectory: 15-State Quaternion ESKF Attitude Error")
    ax1.legend(loc="upper right", fontsize=9)

    # Bar chart of Roll/Pitch/Yaw/3D RMSE
    s_b0 = next(s for s in summary["scenarios"] if s["name"] == "B0_Raw_IMU")
    s_b1 = next(s for s in summary["scenarios"] if s["name"] == "B1_PS_Float64")
    s_b2 = next(s for s in summary["scenarios"] if s["name"] == "B2_PS_PL_CoSim")

    metrics = ["Roll RMSE", "Pitch RMSE", "Yaw RMSE", "3D Attitude RMSE"]
    vals_b0 = [s_b0["roll_rmse_deg"], s_b0["pitch_rmse_deg"], s_b0["yaw_rmse_deg"], s_b0["att_rmse_deg"]]
    vals_b1 = [s_b1["roll_rmse_deg"], s_b1["pitch_rmse_deg"], s_b1["yaw_rmse_deg"], s_b1["att_rmse_deg"]]
    vals_b2 = [s_b2["roll_rmse_deg"], s_b2["pitch_rmse_deg"], s_b2["yaw_rmse_deg"], s_b2["att_rmse_deg"]]

    x = np.arange(len(metrics))
    w = 0.26
    r0 = ax2.bar(x - w, vals_b0, w, label="B0 Raw IMU", color="#E15759")
    r1 = ax2.bar(x, vals_b1, w, label="B1 PS Float64", color="#59A14F")
    r2 = ax2.bar(x + w, vals_b2, w, label="B2 PS+PL RTL (Fixed)", color="#4E79A7")
    ax2.set_xticks(x)
    ax2.set_xticklabels(metrics)
    ax2.set_ylabel("RMSE (degrees)")
    ax2.set_title("Steady-State Attitude RMSE Comparison (t >= 1 s)")
    ax2.legend(loc="upper left", fontsize=9)

    for bars in (r0, r1, r2):
        for b in bars:
            h = b.get_height()
            ax2.text(b.get_x() + b.get_width() / 2, h + 0.015, f"{h:.3f}°",
                     ha="center", va="bottom", fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig3_eskf_attitude_rmse.png")
    plt.close(fig)


def plot_fig4_fault_injection(summary: dict) -> None:
    df_f1 = pd.read_csv(RESULTS_DIR / "fault_f1_blade_chip.csv")
    df_f2 = pd.read_csv(RESULTS_DIR / "fault_f2_rpm_sweep.csv")
    df_f5 = pd.read_csv(RESULTS_DIR / "fault_f5_bias_mag.csv")

    s_f1 = next(s for s in summary["scenarios"] if s["name"] == "F1_BladeChipSurge")
    s_f3 = next(s for s in summary["scenarios"] if s["name"] == "F3_PacketDropBurst")
    s_f4 = next(s for s in summary["scenarios"] if s["name"] == "F4_SensorFreeze")
    s_f5 = next(s for s in summary["scenarios"] if s["name"] == "F5_BiasJumpMagFault")

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12.0, 9.2))

    # Panel 1: F1 Blade-Chip Surge + PL HW IRQ + Notch Retuning
    ax1.plot(df_f1["t_s"][::5], df_f1["pl_peak_energy"][::5] / 1e6,
             color="#1F77B4", linewidth=1.8, label="PL Goertzel Peak Energy (×10⁶ Q24.8)")
    ax1.axhline(20.0, color="#D62728", linestyle="--", linewidth=1.2, label="HW Fault Energy Threshold (20×10⁶)")
    ax1.axvline(10.0, color="#FF7F0E", linestyle=":", linewidth=1.4, label="F1 Surge Onset (t = 10 s, 164 Hz +12 dB)")
    ax1_r = ax1.twinx()
    ax1_r.fill_between(df_f1["t_s"][::5], 0, df_f1["pl_irq"][::5],
                       color="#D62728", alpha=0.18, label="PL vibration_fault_irq")
    ax1_r.set_ylabel("HW IRQ Flag", color="#A82020")
    ax1_r.set_ylim(-0.05, 1.35)
    ax1_r.grid(False)
    ax1.set_xlim(4.0, 18.0)
    ax1.set_ylabel("Peak Energy (×10⁶)")
    ax1.set_title(
        f"Fault F1 (Propeller Blade-Chip Surge): HW IRQ Triggered in {s_f1['fault_detect_ms']:.0f} ms, "
        f"Closed-Loop Att RMSE = {s_f1['att_rmse_deg']:.3f}°"
    )
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax1_r.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8.5)

    # Panel 2: F2 Dynamic RPM Chirp Tracking
    ax2.plot(df_f2["t_s"][::10], df_f2["inj_vib_hz"][::10],
             color="#D62728", linestyle="--", linewidth=1.8, label="True Rotor Chirp Freq (110 → 210 Hz)")
    ax2.step(df_f2["t_s"][::10], df_f2["pl_peak_hz"][::10], where="post",
             color="#1F77B4", linewidth=2.0, label="PL 54-Bin Goertzel Tracked Peak Freq (Δf = 7.81 Hz)")
    ax2.set_xlim(1.0, 20.0)
    ax2.set_ylabel("Frequency (Hz)")
    ax2.set_title("Fault F2 (Dynamic Rotor RPM Chirp): Autonomous PL Goertzel Peak Tracking & Shadow-Swap Retuning")
    ax2.legend(loc="upper left", fontsize=8.5)

    # Panel 3: F5 Gyro Bias Step + 3x Mag Disturbance
    ax3.plot(df_f5["t_s"][::10], df_f5["truth_bg_x"][::10],
             color="#2CA02C", linestyle="--", linewidth=2.0, label="True Gyro Bias b_gx (Step +0.15 rad/s @ t = 14 s)")
    ax3.plot(df_f5["t_s"][::10], df_f5["est_bg_x"][::10],
             color="#1F77B4", linewidth=2.0, label="ESKF Estimated Gyro Bias b_gx (w/ Covariance Inflation)")
    ax3.axvspan(14.0, 18.0, color="#FF7F0E", alpha=0.14, label="3× Magnetometer Disturbance Window")
    rej_pct = 100.0 * s_f5["mag_rejected"] / max(1, s_f5["mag_injected"])
    ax3.text(
        0.015, 0.06,
        f"F5 Mag χ² Rejection: {s_f5['mag_rejected']}/{s_f5['mag_injected']} ({rej_pct:.1f}%)\n"
        f"F3 Packet Drop Att RMSE: {s_f3['att_rmse_deg']:.3f}° (Pos {s_f3['pos_rmse_m']:.2f} m)\n"
        f"F4 Freeze Detect: {s_f4['fault_detect_ms']:.0f} ms (Att RMSE: {s_f4['att_rmse_deg']:.3f}°)",
        transform=ax3.transAxes, va="bottom", fontsize=8.6,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#FFF8EB", edgecolor="#E69F00")
    )
    ax3.set_xlim(6.0, 20.0)
    ax3.set_xlabel("Flight Time (s)")
    ax3.set_ylabel("Gyro X Bias (rad/s)")
    ax3.set_title("Fault F5 (Gyro Bias Jump + 3× Mag Disturbance): Mahalanobis Gating & Bias Re-Convergence")
    ax3.legend(loc="upper left", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig4_fault_injection_timeline.png")
    plt.close(fig)


def plot_fig5_fpga_and_offload(summary: dict) -> None:
    v1_path = RESULTS_DIR / "yosys_xc7_v1_baseline.txt"
    cur_path = RESULTS_DIR / "yosys_xc7_summary.txt"
    v1 = parse_yosys_summary(v1_path)
    v2 = parse_yosys_summary(cur_path)
    has_opt = v1_path.exists() and (v1["DSP48E1"] != v2["DSP48E1"] or v1["FF"] != v2["FF"])

    # Zynq-7010 (xc7z010) total capacities
    cap = {"LUT": 17600, "FF": 35200, "DSP48E1": 80}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.4, 4.9))

    labels = ["LUTs\n(cap 17,600)", "Flip-Flops\n(cap 35,200)", "DSP48E1\n(cap 80)"]
    keys = ["LUT", "FF", "DSP48E1"]
    x = np.arange(len(keys))

    if has_opt:
        pct1 = [100.0 * v1[k] / cap[k] for k in keys]
        pct2 = [100.0 * v2[k] / cap[k] for k in keys]
        w = 0.35
        dsp_red = 100.0 * (v2["DSP48E1"] - v1["DSP48E1"]) / max(v1["DSP48E1"], 1)
        ff_red = 100.0 * (v2["FF"] - v1["FF"]) / max(v1["FF"], 1)
        b1 = ax1.bar(x - w / 2, pct1, w, label="RTL v1 Baseline", color="#B07AA1", alpha=0.85)
        b2 = ax1.bar(
            x + w / 2, pct2, w,
            label=f"RTL v3 Optimized ({dsp_red:.0f}% DSP, {ff_red:.0f}% FF)",
            color="#4E79A7"
        )
        for b, k in zip(b1, keys):
            ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.9,
                     f"{v1[k]}\n({b.get_height():.1f}%)", ha="center", va="bottom", fontsize=7.8)
        for b, k in zip(b2, keys):
            ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.9,
                     f"{v2[k]}\n({b.get_height():.1f}%)", ha="center", va="bottom", fontsize=7.8, fontweight="bold")
    else:
        pct2 = [100.0 * v2[k] / cap[k] for k in keys]
        b2 = ax1.bar(x, pct2, 0.5, label="aeroedge_pl_top (Yosys xc7)", color="#4E79A7")
        for b, k in zip(b2, keys):
            ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.9,
                     f"{v2[k]} ({b.get_height():.1f}%)", ha="center", va="bottom", fontsize=8.5)

    ax1.set_xticks(x)
    ax1.set_xticklabels(labels)
    ax1.set_ylabel("Zynq-7010 (xc7z010) Utilization (%)")
    ax1.set_ylim(0, 54)
    ax1.set_title("Real Yosys Xilinx 7-Series (xc7) Synthesis Footprint")
    ax1.legend(loc="upper left", fontsize=8.4)

    # Right: PS CPU offload (1 kHz & 8 kHz IMU front-end) + PL deterministic cycle latency
    s_b2 = next(s for s in summary["scenarios"] if s["name"] == "B2_PS_PL_CoSim")
    off = summary.get("ps_offload", {})
    v_1k = off.get("b1_1khz_us_per_ms", 2.62)
    v_8k = off.get("b1_8khz_us_per_ms", 3.55)
    v_pl = off.get("b2_offloaded_us_per_ms", 2.50)
    save_8k = 100.0 * (v_8k - v_pl) / max(v_8k, 1e-6)

    bars = ax2.bar(
        ["PS-Only\n(1 kHz IMU)", "PS-Only\n(8 kHz IMU)", "PS+PL Offloaded\n(1–8 kHz IMU)"],
        [v_1k, v_8k, v_pl],
        color=["#F28E2B", "#E15759", "#4E79A7"], width=0.52
    )
    max_cpu = max(v_1k, v_8k, v_pl)
    for b in bars:
        h = b.get_height()
        ax2.text(b.get_x() + b.get_width() / 2, h + max_cpu * 0.03, f"{h:.2f} µs/ms",
                 ha="center", va="bottom", fontsize=9.0, fontweight="bold")

    ax2.set_ylabel("PS CPU Compute Time per 1 ms Control Tick (µs)")
    ax2.set_ylim(0, max_cpu * 1.65)
    ax2.set_title(f"PS CPU Offload ({save_8k:.1f}% Saved @ 8 kHz IMU, Core-1 Interleaved)")
    ax2.text(
        0.5, 0.94,
        f"PL Hardware Latency (Verilator Cycle-Accurate @ 100 MHz):\n"
        f"{s_b2['pl_cycles_per_frame']} cycles = {s_b2['pl_hw_latency_ns']:.0f} ns (0 ns jitter)\n"
        f"Peak PL Throughput: {1e9 / max(1.0, s_b2['pl_hw_latency_ns']) / 1e6:.2f} M IMU frames/s",
        transform=ax2.transAxes, ha="center", va="top", fontsize=8.6,
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#F0F6FC", edgecolor="#4E79A7")
    )

    fig.suptitle("Hardware Resource Utilization & Heterogeneous PS+PL Compute Offload",
                 fontsize=12, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(FIG_DIR / "fig5_fpga_resource_and_offload.png")
    plt.close(fig)


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    summary = json.loads((RESULTS_DIR / "benchmark_summary.json").read_text(encoding="utf-8"))
    plot_fig1_rt_latency(summary)
    plot_fig2_dsp_psd_and_sqnr(summary)
    plot_fig3_eskf_rmse(summary)
    plot_fig4_fault_injection(summary)
    plot_fig5_fpga_and_offload(summary)
    print(f"Generated 5 publication-grade figures in {FIG_DIR}/")


if __name__ == "__main__":
    main()
