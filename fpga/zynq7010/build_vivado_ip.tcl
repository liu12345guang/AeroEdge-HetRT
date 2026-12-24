# ==============================================================================
# AeroEdge-HetRT — Vivado Batch OOC Synthesis & Timing Report Script (Zynq-7010)
# Usage: vivado -mode batch -source fpga/zynq7010/build_vivado_ip.tcl
# ==============================================================================

set part_name "xc7z010clg400-1"
set top_name  "aeroedge_pl_top"
set out_dir   "build/vivado_xc7z010"

file mkdir $out_dir

# 1. Read synthesizable SystemVerilog sources
read_verilog -sv [list \
    rtl/axis_reg_slice.sv \
    rtl/biquad_notch_6ch.sv \
    rtl/spectral_energy_mon.sv \
    rtl/aeroedge_pl_top.sv \
]

# 2. Read 100 MHz out-of-context timing constraints
read_xdc fpga/zynq7010/timing_constraints.xdc

# 3. Synthesize out-of-context (no physical package IOB insertion for AXI IP core)
synth_design -top $top_name -part $part_name -mode out_of_context -directive AreaOptimized_high

# 4. Emit utilization, DSP/RAM breakdown, and static timing analysis (WNS/TNS)
report_utilization -hierarchical -file "${out_dir}/utilization_hier.rpt"
report_timing_summary -delay_type max -report_unconstrained -max_paths 10 \
    -file "${out_dir}/timing_summary.rpt"
report_drc -file "${out_dir}/drc.rpt"

write_checkpoint -force "${out_dir}/${top_name}_synth.dcp"
puts "AeroEdge-HetRT Vivado OOC synthesis complete -> ${out_dir}/"
