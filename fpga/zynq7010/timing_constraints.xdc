# ==============================================================================
# AeroEdge-HetRT — Xilinx Zynq-7000 (xc7z010clg400-1) Timing Constraints
# Target PL Fabric Clock: 100.0 MHz (Period = 10.000 ns, FCLK_CLK0 from Zynq PS)
# Compatible Boards: PYNQ-Z1 / Zybo Z7-10 / MicroZed 7010
# ==============================================================================

# 1. Primary fabric clock (driven by Zynq PS7 FCLK_CLK0 in block design; OOC port here)
create_clock -name pl_clk_100m -period 10.000 [get_ports clk]

# Clock uncertainty (PS7 PLL jitter + margin)
set_clock_uncertainty -setup 0.350 [get_clocks pl_clk_100m]
set_clock_uncertainty -hold  0.100 [get_clocks pl_clk_100m]

# 2. Asynchronous / quasi-static reset & interrupt ports
# rst_n is synchronized externally by proc_sys_reset in Zynq BD
set_false_path -from [get_ports rst_n]
# Level-latched anomaly IRQ routed to Zynq PS IRQ_F2P[0] (multi-cycle software latency)
set_false_path -to [get_ports vibration_fault_irq]

# 3. AXI-Stream & AXI4-Lite OOC I/O timing budgets (25% of 10 ns period)
set axis_in_ports  [get_ports {s_axis_tdata[*] s_axis_tvalid s_axis_tlast m_axis_tready}]
set axis_out_ports [get_ports {s_axis_tready m_axis_tdata[*] m_axis_tvalid m_axis_tlast}]
set axil_in_ports  [get_ports {s_axil_awaddr[*] s_axil_awvalid s_axil_wdata[*] s_axil_wstrb[*] s_axil_wvalid s_axil_bready s_axil_araddr[*] s_axil_arvalid s_axil_rready}]
set axil_out_ports [get_ports {s_axil_awready s_axil_wready s_axil_bresp[*] s_axil_bvalid s_axil_arready s_axil_rdata[*] s_axil_rresp[*] s_axil_rvalid}]

set_input_delay  -clock [get_clocks pl_clk_100m] -max 2.500 $axis_in_ports
set_input_delay  -clock [get_clocks pl_clk_100m] -min 0.250 $axis_in_ports
set_output_delay -clock [get_clocks pl_clk_100m] -max 2.500 $axis_out_ports
set_output_delay -clock [get_clocks pl_clk_100m] -min 0.250 $axis_out_ports

set_input_delay  -clock [get_clocks pl_clk_100m] -max 3.000 $axil_in_ports
set_input_delay  -clock [get_clocks pl_clk_100m] -min 0.250 $axil_in_ports
set_output_delay -clock [get_clocks pl_clk_100m] -max 3.000 $axil_out_ports
set_output_delay -clock [get_clocks pl_clk_100m] -min 0.250 $axil_out_ports

# 4. Encourage DSP48E1 inference for 25x25 notch & 32x32 Goertzel shared multipliers
set_property USE_DSP yes [get_cells -hier -filter {NAME =~ *u_notch*}]
set_property USE_DSP yes [get_cells -hier -filter {NAME =~ *u_spectral_mon*}]
