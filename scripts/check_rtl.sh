#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RTL_FILES=(
  "${ROOT_DIR}/rtl/axis_reg_slice.sv"
  "${ROOT_DIR}/rtl/biquad_notch_6ch.sv"
  "${ROOT_DIR}/rtl/spectral_energy_mon.sv"
  "${ROOT_DIR}/rtl/aeroedge_pl_top.sv"
)

echo "=== [1/3] Verilator strict lint (-Wall) on aeroedge_pl_top ==="
verilator --lint-only -Wall --top-module aeroedge_pl_top "${RTL_FILES[@]}"
echo "Verilator lint: PASS (0 warnings)"

echo ""
echo "=== [2/3] Yosys formal combinational loop check (scc -expect 0) ==="
yosys -q -p "
  read_verilog -sv ${RTL_FILES[*]};
  prep -top aeroedge_pl_top;
  flatten;
  scc -expect 0
"
echo "Combinational loop check: PASS (0 loops)"

echo ""
echo "=== [3/3] Yosys Xilinx 7-Series (Zynq-7000 xc7) synthesis check ==="
REPORT_DIR="${ROOT_DIR}/results"
mkdir -p "${REPORT_DIR}"
yosys -p "
  read_verilog -sv ${RTL_FILES[*]};
  synth_xilinx -top aeroedge_pl_top -family xc7;
  stat
" | tee "${REPORT_DIR}/yosys_xc7_full.log" \
  | awk '/Printing statistics\./{flag=1} /End of script\./{flag=0} flag' \
  | tail -n 60 | tee "${REPORT_DIR}/yosys_xc7_summary.txt"
echo "Yosys synthesis: PASS"
