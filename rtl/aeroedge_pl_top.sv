// AeroEdge-HetRT Top-Level Programmable Logic (PL) Accelerator
//
// Integrates:
//   1. AXI4-Lite Control/Status Register (CSR) File + Atomic Shadow Coeff Bank
//   2. 6-Axis IMU Ingress (32b -> saturated 24b Q8.15) + 64-bit HW Timestamp
//   3. 2-Stage Cascaded Dynamic Notch Bank (Stage 1 f0 -> Stage 2 2*f0)
//   4. Parallel 54-Bin Goertzel Spectral Energy Monitor + Hardware Anomaly IRQ
//   5. AXI-Stream Output Decoupling Skid Buffer (axis_reg_slice)

`timescale 1ns/1ps

module aeroedge_pl_top (
  input  logic        clk,
  input  logic        rst_n,

  // AXI-Stream Slave (6-axis IMU frame: gyro x/y/z, accel x/y/z, tlast on beat 5)
  input  logic [31:0] s_axis_tdata,
  input  logic        s_axis_tvalid,
  output logic        s_axis_tready,
  input  logic        s_axis_tlast,

  // AXI-Stream Master (Filtered 6-axis IMU frame)
  output logic [31:0] m_axis_tdata,
  output logic        m_axis_tvalid,
  input  logic        m_axis_tready,
  output logic        m_axis_tlast,

  // AXI4-Lite Slave CSR Interface (word-aligned 0x00..0x38)
  input  logic [7:0]  s_axil_awaddr,
  input  logic        s_axil_awvalid,
  output logic        s_axil_awready,
  input  logic [31:0] s_axil_wdata,
  input  logic [3:0]  s_axil_wstrb,
  input  logic        s_axil_wvalid,
  output logic        s_axil_wready,
  output logic [1:0]  s_axil_bresp,
  output logic        s_axil_bvalid,
  input  logic        s_axil_bready,

  input  logic [7:0]  s_axil_araddr,
  input  logic        s_axil_arvalid,
  output logic        s_axil_arready,
  output logic [31:0] s_axil_rdata,
  output logic [1:0]  s_axil_rresp,
  output logic        s_axil_rvalid,
  input  logic        s_axil_rready,

  // Hardware Interrupt Output
  output logic        vibration_fault_irq
);

  localparam logic signed [24:0] UNITY_B0 = 25'sd4194304;  // 1.0 in Q2.22

  // -------------------------------------------------------------------------
  // Control & Shadow Registers
  // -------------------------------------------------------------------------
  logic        enable_q;
  logic        notch1_bypass_q;
  logic        notch2_bypass_q;
  logic        shadow_pending_q;
  logic        soft_reset_q;
  logic        fault_irq_clear_q;

  logic signed [24:0] shadow_n1_b0_q;
  logic signed [24:0] shadow_n1_b1_q;
  logic signed [24:0] shadow_n1_a2_q;
  logic signed [24:0] shadow_n2_b0_q;
  logic signed [24:0] shadow_n2_b1_q;
  logic signed [24:0] shadow_n2_a2_q;

  logic [31:0] fault_energy_thresh_q;
  logic [7:0]  fault_hyst_cfg_q;
  logic [2:0]  goertzel_ch_sel_q;

  logic [3:0]  sat_count_q;
  logic [63:0] hw_cycle_cnt_q;
  logic [63:0] hw_ts_latched_q;

  // Ingress channel tracker (0..5)
  logic [2:0]  ingress_ch_q;

  // Internal interconnect wires
  logic signed [23:0] ingress_data_q8_15;
  logic               s1_in_tvalid;
  logic               s1_in_tready;
  logic               s1_swap_tag;

  logic signed [23:0] s1_out_tdata;
  logic               s1_out_tvalid;
  logic               s1_out_tready;
  logic               s1_out_tlast;
  logic               s1_out_swap_tag;
  logic               s1_sat_pulse;
  logic               s1_busy;

  logic signed [23:0] s2_out_tdata;
  logic               s2_out_tvalid;
  logic               s2_out_tready;
  logic               s2_out_tlast;
  logic               s2_out_swap_tag_unused;
  logic               s2_sat_pulse;
  logic               s2_busy;

  logic [31:0]        s2_out_tdata_sext;

  // Spectral monitor signals
  logic               mon_sample_valid;
  logic [7:0]         mon_peak_bin;
  logic [31:0]        mon_peak_energy;
  logic [31:0]        mon_total_energy;
  logic [15:0]        mon_window_seq;
  logic               mon_window_ready;
  logic               mon_vib_fault;
  logic               mon_busy;

  // AXI-Lite handshake state
  logic        aw_seen_q;
  logic [7:0]  aw_addr_q;
  logic        w_seen_q;
  logic [31:0] w_data_q;
  logic [3:0]  w_strb_q;
  logic        b_valid_q;
  logic        r_valid_q;
  logic [31:0] r_data_q;

  logic        do_csr_write;
  logic [7:0]  csr_waddr;
  logic [31:0] csr_wdata;
  logic [3:0]  csr_wstrb;

  // -------------------------------------------------------------------------
  // Ingress Saturation (signed 32-bit AXI-Stream -> signed 24-bit Q8.15)
  // -------------------------------------------------------------------------
  logic signed [31:0] s_tdata_s;
  assign s_tdata_s = $signed(s_axis_tdata);

  always_comb begin
    if (s_tdata_s > 32'sd8388607) begin
      ingress_data_q8_15 = 24'sd8388607;
    end else if (s_tdata_s < -32'sd8388608) begin
      ingress_data_q8_15 = -24'sd8388608;
    end else begin
      ingress_data_q8_15 = s_tdata_s[23:0];
    end
  end

  assign s_axis_tready = enable_q && !soft_reset_q && s1_in_tready;
  assign s1_in_tvalid  = enable_q && !soft_reset_q && s_axis_tvalid;

  // Arm atomic frame-boundary swap on Beat 0 of the next frame entering Stage 1
  assign s1_swap_tag = shadow_pending_q && (ingress_ch_q == 3'd0);

  // Tap selected channel into parallel Goertzel spectral monitor
  assign mon_sample_valid = s_axis_tvalid && s_axis_tready && (ingress_ch_q == goertzel_ch_sel_q);

  assign vibration_fault_irq = mon_vib_fault;

  // -------------------------------------------------------------------------
  // Stage 1 Dynamic Notch (Fundamental f0)
  // -------------------------------------------------------------------------
  biquad_notch_6ch #(.NUM_CHANNELS(6)) u_notch_stage1 (
    .clk           (clk),
    .rst_n         (rst_n),
    .soft_reset    (soft_reset_q),
    .shadow_b0     (shadow_n1_b0_q),
    .shadow_b1     (shadow_n1_b1_q),
    .shadow_a2     (shadow_n1_a2_q),
    .shadow_bypass (notch1_bypass_q),
    .s_axis_tdata  (ingress_data_q8_15),
    .s_axis_tvalid (s1_in_tvalid),
    .s_axis_tready (s1_in_tready),
    .s_axis_tlast  (s_axis_tlast),
    .s_swap_tag    (s1_swap_tag),
    .m_axis_tdata  (s1_out_tdata),
    .m_axis_tvalid (s1_out_tvalid),
    .m_axis_tready (s1_out_tready),
    .m_axis_tlast  (s1_out_tlast),
    .m_swap_tag    (s1_out_swap_tag),
    .sat_pulse     (s1_sat_pulse),
    .busy          (s1_busy)
  );

  // -------------------------------------------------------------------------
  // Stage 2 Dynamic Notch (2nd Harmonic 2*f0)
  // -------------------------------------------------------------------------
  biquad_notch_6ch #(.NUM_CHANNELS(6)) u_notch_stage2 (
    .clk           (clk),
    .rst_n         (rst_n),
    .soft_reset    (soft_reset_q),
    .shadow_b0     (shadow_n2_b0_q),
    .shadow_b1     (shadow_n2_b1_q),
    .shadow_a2     (shadow_n2_a2_q),
    .shadow_bypass (notch2_bypass_q),
    .s_axis_tdata  (s1_out_tdata),
    .s_axis_tvalid (s1_out_tvalid),
    .s_axis_tready (s1_out_tready),
    .s_axis_tlast  (s1_out_tlast),
    .s_swap_tag    (s1_out_swap_tag),
    .m_axis_tdata  (s2_out_tdata),
    .m_axis_tvalid (s2_out_tvalid),
    .m_axis_tready (s2_out_tready),
    .m_axis_tlast  (s2_out_tlast),
    .m_swap_tag    (s2_out_swap_tag_unused),
    .sat_pulse     (s2_sat_pulse),
    .busy          (s2_busy)
  );

  // Sign-extend 24-bit Q8.15 to 32-bit AXI-Stream word
  assign s2_out_tdata_sext = {{8{s2_out_tdata[23]}}, s2_out_tdata};

  // -------------------------------------------------------------------------
  // Output AXI-Stream Skid Buffer (fully registered ports)
  // -------------------------------------------------------------------------
  axis_reg_slice #(.DATA_WIDTH(32)) u_out_skid (
    .clk           (clk),
    .rst_n         (rst_n && !soft_reset_q),
    .s_axis_tdata  (s2_out_tdata_sext),
    .s_axis_tvalid (s2_out_tvalid),
    .s_axis_tready (s2_out_tready),
    .s_axis_tlast  (s2_out_tlast),
    .m_axis_tdata  (m_axis_tdata),
    .m_axis_tvalid (m_axis_tvalid),
    .m_axis_tready (m_axis_tready),
    .m_axis_tlast  (m_axis_tlast)
  );

  // -------------------------------------------------------------------------
  // Parallel 54-Bin Goertzel Spectral Monitor + Hardware Anomaly Trigger
  // -------------------------------------------------------------------------
  spectral_energy_mon #(
    .WINDOW_LEN(128),
    .BIN_START (4),
    .NUM_BINS  (54)
  ) u_spectral_mon (
    .clk                 (clk),
    .rst_n               (rst_n),
    .soft_reset          (soft_reset_q),
    .sample_valid        (mon_sample_valid),
    .sample_data         (ingress_data_q8_15),
    .fault_energy_thresh (fault_energy_thresh_q),
    .fault_hyst_cfg      (fault_hyst_cfg_q),
    .fault_irq_clear     (fault_irq_clear_q),
    .peak_bin_o          (mon_peak_bin),
    .peak_energy_o       (mon_peak_energy),
    .total_energy_o      (mon_total_energy),
    .window_seq_o        (mon_window_seq),
    .window_ready_o      (mon_window_ready),
    .vibration_fault_o   (mon_vib_fault),
    .busy_o              (mon_busy)
  );

  // -------------------------------------------------------------------------
  // AXI4-Lite Slave Logic (supports simultaneous or staggered AW/W channels)
  // -------------------------------------------------------------------------
  assign s_axil_awready = !aw_seen_q && !b_valid_q;
  assign s_axil_wready  = !w_seen_q  && !b_valid_q;
  assign s_axil_bvalid  = b_valid_q;
  assign s_axil_bresp   = 2'b00;  // OKAY

  assign s_axil_arready = !r_valid_q;
  assign s_axil_rvalid  = r_valid_q;
  assign s_axil_rdata   = r_data_q;
  assign s_axil_rresp   = 2'b00;  // OKAY

  always_comb begin
    do_csr_write = (!b_valid_q) &&
                   ((aw_seen_q || s_axil_awvalid) && (w_seen_q || s_axil_wvalid));
    csr_waddr    = aw_seen_q ? aw_addr_q : s_axil_awaddr;
    csr_wdata    = w_seen_q  ? w_data_q  : s_axil_wdata;
    csr_wstrb    = w_seen_q  ? w_strb_q  : s_axil_wstrb;
  end

  logic [31:0] wstrb_mask;
  logic [31:0] old_csr_val;
  logic [31:0] merged_wval;
  logic [31:0] status_word;
  logic [31:0] ctrl_word;
  logic        unused_ok;

  assign unused_ok = &{1'b0, s2_out_swap_tag_unused, s_axil_araddr[1:0], csr_waddr[1:0], merged_wval[31:25]};

  assign ctrl_word = {29'd0, notch2_bypass_q, notch1_bypass_q, enable_q};
  assign status_word = {
    24'd0,
    sat_count_q,
    mon_window_ready,
    mon_vib_fault,
    shadow_pending_q,
    (s1_busy || s2_busy || mon_busy)
  };

  assign wstrb_mask = {
    {8{csr_wstrb[3]}},
    {8{csr_wstrb[2]}},
    {8{csr_wstrb[1]}},
    {8{csr_wstrb[0]}}
  };

  always_comb begin
    case (csr_waddr[7:2])
      6'h00: old_csr_val = ctrl_word;
      6'h02: old_csr_val = {{7{shadow_n1_b0_q[24]}}, shadow_n1_b0_q};
      6'h03: old_csr_val = {{7{shadow_n1_b1_q[24]}}, shadow_n1_b1_q};
      6'h04: old_csr_val = {{7{shadow_n1_a2_q[24]}}, shadow_n1_a2_q};
      6'h05: old_csr_val = {{7{shadow_n2_b0_q[24]}}, shadow_n2_b0_q};
      6'h06: old_csr_val = {{7{shadow_n2_b1_q[24]}}, shadow_n2_b1_q};
      6'h07: old_csr_val = {{7{shadow_n2_a2_q[24]}}, shadow_n2_a2_q};
      6'h08: old_csr_val = fault_energy_thresh_q;
      6'h09: old_csr_val = {21'd0, goertzel_ch_sel_q, fault_hyst_cfg_q};
      default: old_csr_val = 32'd0;
    endcase
    merged_wval = (old_csr_val & ~wstrb_mask) | (csr_wdata & wstrb_mask);
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      enable_q              <= 1'b1;
      notch1_bypass_q       <= 1'b1;
      notch2_bypass_q       <= 1'b1;
      shadow_pending_q      <= 1'b0;
      soft_reset_q          <= 1'b0;
      fault_irq_clear_q     <= 1'b0;
      shadow_n1_b0_q        <= UNITY_B0;
      shadow_n1_b1_q        <= 25'sd0;
      shadow_n1_a2_q        <= 25'sd0;
      shadow_n2_b0_q        <= UNITY_B0;
      shadow_n2_b1_q        <= 25'sd0;
      shadow_n2_a2_q        <= 25'sd0;
      fault_energy_thresh_q <= 32'hFFFF_FFFF;
      fault_hyst_cfg_q      <= 8'd2;
      goertzel_ch_sel_q     <= 3'd0;
      sat_count_q           <= 4'd0;
      hw_cycle_cnt_q        <= 64'd0;
      hw_ts_latched_q       <= 64'd0;
      ingress_ch_q          <= 3'd0;
      aw_seen_q             <= 1'b0;
      aw_addr_q             <= 8'd0;
      w_seen_q              <= 1'b0;
      w_data_q              <= 32'd0;
      w_strb_q              <= 4'd0;
      b_valid_q             <= 1'b0;
      r_valid_q             <= 1'b0;
      r_data_q              <= 32'd0;
    end else begin
      // Free-running hardware timestamp counter
      hw_cycle_cnt_q    <= hw_cycle_cnt_q + 64'd1;
      soft_reset_q      <= 1'b0;
      fault_irq_clear_q <= 1'b0;

      // Latch hardware timestamp on every completed output IMU frame
      if (m_axis_tvalid && m_axis_tready && m_axis_tlast) begin
        hw_ts_latched_q <= hw_cycle_cnt_q;
      end

      // Track saturating output clips
      if (soft_reset_q) begin
        sat_count_q  <= 4'd0;
        ingress_ch_q <= 3'd0;
      end else begin
        if ((s1_sat_pulse || s2_sat_pulse) && (sat_count_q != 4'hF)) begin
          sat_count_q <= sat_count_q + 4'd1;
        end
        if (s_axis_tvalid && s_axis_tready) begin
          if (s1_swap_tag) begin
            shadow_pending_q <= 1'b0;
          end
          if (s_axis_tlast || (ingress_ch_q == 3'd5)) begin
            ingress_ch_q <= 3'd0;
          end else begin
            ingress_ch_q <= ingress_ch_q + 3'd1;
          end
        end
      end

      // AXI-Lite Write channel
      if (b_valid_q && s_axil_bready) begin
        b_valid_q <= 1'b0;
      end

      if (do_csr_write) begin
        aw_seen_q <= 1'b0;
        w_seen_q  <= 1'b0;
        b_valid_q <= 1'b1;

        case (csr_waddr[7:2])
          6'h00: begin  // 0x00 CTRL
            enable_q        <= merged_wval[0];
            notch1_bypass_q <= merged_wval[1];
            notch2_bypass_q <= merged_wval[2];
            if (csr_wstrb[0] && csr_wdata[3]) shadow_pending_q  <= 1'b1;
            if (csr_wstrb[0] && csr_wdata[4]) fault_irq_clear_q <= 1'b1;
            if (csr_wstrb[0] && csr_wdata[5]) soft_reset_q      <= 1'b1;
          end
          6'h02: shadow_n1_b0_q        <= $signed(merged_wval[24:0]);
          6'h03: shadow_n1_b1_q        <= $signed(merged_wval[24:0]);
          6'h04: shadow_n1_a2_q        <= $signed(merged_wval[24:0]);
          6'h05: shadow_n2_b0_q        <= $signed(merged_wval[24:0]);
          6'h06: shadow_n2_b1_q        <= $signed(merged_wval[24:0]);
          6'h07: shadow_n2_a2_q        <= $signed(merged_wval[24:0]);
          6'h08: fault_energy_thresh_q <= merged_wval;
          6'h09: begin  // 0x24 FAULT_HYST_CFG
            fault_hyst_cfg_q  <= merged_wval[7:0];
            goertzel_ch_sel_q <= (merged_wval[10:8] <= 3'd5) ? merged_wval[10:8] : 3'd0;
          end
          default: begin
            // Read-only or unmapped addresses safely ignored
          end
        endcase
      end else begin
        if (s_axil_awvalid && s_axil_awready) begin
          aw_seen_q <= 1'b1;
          aw_addr_q <= s_axil_awaddr;
        end
        if (s_axil_wvalid && s_axil_wready) begin
          w_seen_q <= 1'b1;
          w_data_q <= s_axil_wdata;
          w_strb_q <= s_axil_wstrb;
        end
      end

      // AXI-Lite Read channel
      if (r_valid_q && s_axil_rready) begin
        r_valid_q <= 1'b0;
      end else if (s_axil_arvalid && s_axil_arready) begin
        r_valid_q <= 1'b1;
        case (s_axil_araddr[7:2])
          6'h00: r_data_q <= ctrl_word;
          6'h01: r_data_q <= status_word;
          6'h02: r_data_q <= {{7{shadow_n1_b0_q[24]}}, shadow_n1_b0_q};
          6'h03: r_data_q <= {{7{shadow_n1_b1_q[24]}}, shadow_n1_b1_q};
          6'h04: r_data_q <= {{7{shadow_n1_a2_q[24]}}, shadow_n1_a2_q};
          6'h05: r_data_q <= {{7{shadow_n2_b0_q[24]}}, shadow_n2_b0_q};
          6'h06: r_data_q <= {{7{shadow_n2_b1_q[24]}}, shadow_n2_b1_q};
          6'h07: r_data_q <= {{7{shadow_n2_a2_q[24]}}, shadow_n2_a2_q};
          6'h08: r_data_q <= fault_energy_thresh_q;
          6'h09: r_data_q <= {21'd0, goertzel_ch_sel_q, fault_hyst_cfg_q};
          6'h0A: r_data_q <= {mon_window_seq, 8'd0, mon_peak_bin};
          6'h0B: r_data_q <= mon_peak_energy;
          6'h0C: r_data_q <= mon_total_energy;
          6'h0D: r_data_q <= hw_ts_latched_q[31:0];
          6'h0E: r_data_q <= hw_ts_latched_q[63:32];
          default: r_data_q <= 32'h0000_0000;
        endcase
      end
    end
  end

endmodule
