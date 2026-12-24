#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${ROOT_DIR}"

echo "============================================================"
echo " AeroEdge-HetRT One-Command Heterogeneous Co-Sim Benchmark"
echo "============================================================"

echo "[1/5] Math & Fixed-Point Verification..."
python3 scripts/verify_math_spec.py

echo ""
echo "[2/5] RTL Strict Lint (-Wall) & Yosys Xilinx 7-Series Synthesis..."
./scripts/check_rtl.sh

echo ""
echo "[3/5] Building & Testing Release (-O3 -Werror) + Zero-Alloc Proof..."
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

echo ""
echo "[4/5] Running Full Co-Sim Ablations (A0/A1, B0/B1/B2) & Faults (F1..F5)..."
./build/release/aeroedge_benchmark results

echo ""
echo "[5/5] Generating Publication-Grade Figures in docs/figures/..."
python3 scripts/plot_benchmarks.py

echo ""
echo "ALL CHECKS, BENCHMARKS, WAVEFORMS & FIGURES COMPLETE!"
ls -lh docs/figures/*.png results/waveforms/*.fst results/benchmark_summary.json
