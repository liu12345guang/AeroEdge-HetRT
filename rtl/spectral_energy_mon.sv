// Synthesizable Time-Multiplexed 54-Bin Hann-Windowed Goertzel Spectral Monitor (v2 Area-Optimized)
//
// Monitors bins k = 4..57 (31.25 Hz .. 445.31 Hz @ fs = 1000 Hz, N = 128).
//
// v2 Microarchitecture Optimizations (bit-exact with v1):
//   1. FSM-driven RAM initialization (ST_CLEAR_RAM) removes array reset loops so Xilinx
//      synthesis infers Distributed/Block RAM instead of 3,456 discrete FDRE flip-flops.
//   2. Single time-multiplexed 32x32 signed multiplier shared across Goertzel recurrence
//      (c_k * s1) and 4-substep end-of-window energy evaluation (c_k*s1, s1^2, s2^2, cs1*s2),
//      cutting Goertzel DSP48E1 usage by >70% while using <0.3% of the 100,000-cycle 1 kHz budget.

`timescale 1ns/1ps

module spectral_energy_mon #(
  parameter int unsigned WINDOW_LEN = 128,
  parameter int unsigned BIN_START  = 4,
  parameter int unsigned NUM_BINS   = 54
) (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               soft_reset,

  // Raw IMU sample tap (Q8.15 signed)
  input  logic               sample_valid,
  input  logic signed [23:0] sample_data,

  // Threshold & hysteresis config
  input  logic [31:0]        fault_energy_thresh,
  input  logic [7:0]         fault_hyst_cfg,
  input  logic               fault_irq_clear,

  // Spectral status outputs
  output logic [7:0]         peak_bin_o,
  output logic [31:0]        peak_energy_o,
  output logic [31:0]        total_energy_o,
  output logic [15:0]        window_seq_o,
  output logic               window_ready_o,
  output logic               vibration_fault_o,
  output logic               busy_o
);

  typedef enum logic [2:0] {
    ST_CLEAR_RAM   = 3'd0,
    ST_IDLE        = 3'd1,
    ST_UPDATE_BINS = 3'd2,
    ST_EVAL_ENERGY = 3'd3,
    ST_COMMIT      = 3'd4
  } mon_state_t;

  mon_state_t state_q;

  // Goertzel resonator state arrays (Q16.15 signed) — NO reset loop -> infers Xilinx RAM!
  logic signed [31:0] s1_ram [0:NUM_BINS-1];
  logic signed [31:0] s2_ram [0:NUM_BINS-1];

  // RAM read/write interface
  logic [5:0]         ram_addr;
  logic               ram_we;
  logic signed [31:0] ram_wdata_s1;
  logic signed [31:0] ram_wdata_s2;
  logic signed [31:0] cur_s1;
  logic signed [31:0] cur_s2;

  logic [6:0]         sample_idx_q;  // 0..127
  logic [5:0]         bin_idx_q;     // 0..53
  logic [1:0]         eval_step_q;   // 0..3 substep for shared multiplier
  logic signed [23:0] xw_q;          // Hann-windowed sample in Q8.15
  logic signed [31:0] cs1_latched_q; // Latched (c_k * s1) >> 22 for substep 3
  logic signed [63:0] mag2_acc_q;    // Running energy accumulator for current bin

  logic [7:0]         best_bin_q;
  logic [31:0]        best_energy_q;
  logic [31:0]        acc_total_energy_q;
  logic [7:0]         hyst_cnt_q;

  // Symmetric Hann ROM lookup (0..64)
  logic [6:0]  hann_addr;
  logic [15:0] hann_coeff;

  always_comb begin
    if (sample_idx_q <= 7'd64) begin
      hann_addr = sample_idx_q;
    end else begin
      hann_addr = 7'd0 - sample_idx_q;
    end

    case (hann_addr)
      7'd0:  hann_coeff = 16'd0;
      7'd1:  hann_coeff = 16'd20;
      7'd2:  hann_coeff = 16'd79;
      7'd3:  hann_coeff = 16'd177;
      7'd4:  hann_coeff = 16'd315;
      7'd5:  hann_coeff = 16'd491;
      7'd6:  hann_coeff = 16'd705;
      7'd7:  hann_coeff = 16'd958;
      7'd8:  hann_coeff = 16'd1247;
      7'd9:  hann_coeff = 16'd1573;
      7'd10: hann_coeff = 16'd1935;
      7'd11: hann_coeff = 16'd2331;
      7'd12: hann_coeff = 16'd2761;
      7'd13: hann_coeff = 16'd3224;
      7'd14: hann_coeff = 16'd3719;
      7'd15: hann_coeff = 16'd4244;
      7'd16: hann_coeff = 16'd4799;
      7'd17: hann_coeff = 16'd5381;
      7'd18: hann_coeff = 16'd5990;
      7'd19: hann_coeff = 16'd6624;
      7'd20: hann_coeff = 16'd7282;
      7'd21: hann_coeff = 16'd7961;
      7'd22: hann_coeff = 16'd8661;
      7'd23: hann_coeff = 16'd9379;
      7'd24: hann_coeff = 16'd10114;
      7'd25: hann_coeff = 16'd10864;
      7'd26: hann_coeff = 16'd11628;
      7'd27: hann_coeff = 16'd12403;
      7'd28: hann_coeff = 16'd13188;
      7'd29: hann_coeff = 16'd13980;
      7'd30: hann_coeff = 16'd14778;
      7'd31: hann_coeff = 16'd15580;
      7'd32: hann_coeff = 16'd16384;
      7'd33: hann_coeff = 16'd17188;
      7'd34: hann_coeff = 16'd17990;
      7'd35: hann_coeff = 16'd18788;
      7'd36: hann_coeff = 16'd19580;
      7'd37: hann_coeff = 16'd20365;
      7'd38: hann_coeff = 16'd21140;
      7'd39: hann_coeff = 16'd21904;
      7'd40: hann_coeff = 16'd22654;
      7'd41: hann_coeff = 16'd23389;
      7'd42: hann_coeff = 16'd24107;
      7'd43: hann_coeff = 16'd24807;
      7'd44: hann_coeff = 16'd25486;
      7'd45: hann_coeff = 16'd26144;
      7'd46: hann_coeff = 16'd26778;
      7'd47: hann_coeff = 16'd27387;
      7'd48: hann_coeff = 16'd27969;
      7'd49: hann_coeff = 16'd28524;
      7'd50: hann_coeff = 16'd29049;
      7'd51: hann_coeff = 16'd29544;
      7'd52: hann_coeff = 16'd30007;
      7'd53: hann_coeff = 16'd30437;
      7'd54: hann_coeff = 16'd30833;
      7'd55: hann_coeff = 16'd31195;
      7'd56: hann_coeff = 16'd31521;
      7'd57: hann_coeff = 16'd31810;
      7'd58: hann_coeff = 16'd32063;
      7'd59: hann_coeff = 16'd32277;
      7'd60: hann_coeff = 16'd32453;
      7'd61: hann_coeff = 16'd32591;
      7'd62: hann_coeff = 16'd32689;
      7'd63: hann_coeff = 16'd32748;
      7'd64: hann_coeff = 16'd32768;
      default: hann_coeff = 16'd0;
    endcase
  end

  // Goertzel coefficient ROM: c_k = round(2*cos(2*pi*k/128) * 2^22), k = 4..57
  logic signed [24:0] c_rom_val;

  always_comb begin
    case (bin_idx_q)
      6'd0:  c_rom_val =  25'sd8227423;
      6'd1:  c_rom_val =  25'sd8137212;
      6'd2:  c_rom_val =  25'sd8027397;
      6'd3:  c_rom_val =  25'sd7898244;
      6'd4:  c_rom_val =  25'sd7750063;
      6'd5:  c_rom_val =  25'sd7583212;
      6'd6:  c_rom_val =  25'sd7398092;
      6'd7:  c_rom_val =  25'sd7195149;
      6'd8:  c_rom_val =  25'sd6974873;
      6'd9:  c_rom_val =  25'sd6737793;
      6'd10: c_rom_val =  25'sd6484482;
      6'd11: c_rom_val =  25'sd6215549;
      6'd12: c_rom_val =  25'sd5931642;
      6'd13: c_rom_val =  25'sd5633445;
      6'd14: c_rom_val =  25'sd5321677;
      6'd15: c_rom_val =  25'sd4997088;
      6'd16: c_rom_val =  25'sd4660461;
      6'd17: c_rom_val =  25'sd4312606;
      6'd18: c_rom_val =  25'sd3954362;
      6'd19: c_rom_val =  25'sd3586592;
      6'd20: c_rom_val =  25'sd3210181;
      6'd21: c_rom_val =  25'sd2826037;
      6'd22: c_rom_val =  25'sd2435084;
      6'd23: c_rom_val =  25'sd2038265;
      6'd24: c_rom_val =  25'sd1636536;
      6'd25: c_rom_val =  25'sd1230864;
      6'd26: c_rom_val =  25'sd822227;
      6'd27: c_rom_val =  25'sd411609;
      6'd28: c_rom_val =  25'sd0;
      6'd29: c_rom_val = -25'sd411609;
      6'd30: c_rom_val = -25'sd822227;
      6'd31: c_rom_val = -25'sd1230864;
      6'd32: c_rom_val = -25'sd1636536;
      6'd33: c_rom_val = -25'sd2038265;
      6'd34: c_rom_val = -25'sd2435084;
      6'd35: c_rom_val = -25'sd2826037;
      6'd36: c_rom_val = -25'sd3210181;
      6'd37: c_rom_val = -25'sd3586592;
      6'd38: c_rom_val = -25'sd3954362;
      6'd39: c_rom_val = -25'sd4312606;
      6'd40: c_rom_val = -25'sd4660461;
      6'd41: c_rom_val = -25'sd4997088;
      6'd42: c_rom_val = -25'sd5321677;
      6'd43: c_rom_val = -25'sd5633445;
      6'd44: c_rom_val = -25'sd5931642;
      6'd45: c_rom_val = -25'sd6215549;
      6'd46: c_rom_val = -25'sd6484482;
      6'd47: c_rom_val = -25'sd6737793;
      6'd48: c_rom_val = -25'sd6974873;
      6'd49: c_rom_val = -25'sd7195149;
      6'd50: c_rom_val = -25'sd7398092;
      6'd51: c_rom_val = -25'sd7583212;
      6'd52: c_rom_val = -25'sd7750063;
      6'd53: c_rom_val = -25'sd7898244;
      default: c_rom_val = 25'sd0;
    endcase
  end

  // Single shared 32x32 signed multiplier for ALL Goertzel + Hann + Energy products!
  logic signed [31:0] mul_a;
  logic signed [31:0] mul_b;
  logic signed [63:0] mul_p;

  logic signed [63:0] win_rounded;
  logic signed [23:0] xw_comb;
  logic signed [63:0] cs1_rounded;
  logic signed [31:0] cs1_q16_15;
  logic signed [31:0] s0_next;
  logic signed [63:0] mag2_final;
  logic [31:0]        bin_energy_u32;
  logic [32:0]        total_energy_sum;

  logic unused_ok;
  assign unused_ok = &{
    1'b0,
    win_rounded[63:39], win_rounded[14:0],
    cs1_rounded[63:54], cs1_rounded[21:0],
    mag2_final[21:0]
  };

  assign busy_o   = (state_q != ST_IDLE);
  assign ram_addr = bin_idx_q;
  assign cur_s1   = s1_ram[ram_addr];
  assign cur_s2   = s2_ram[ram_addr];

  always_comb begin
    // Time-multiplexed single 32x32 multiplier input selection
    mul_a = 32'sd0;
    mul_b = 32'sd0;
    if (state_q == ST_IDLE) begin
      mul_a = $signed({{8{sample_data[23]}}, sample_data});
      mul_b = $signed({16'd0, hann_coeff});
    end else if (state_q == ST_UPDATE_BINS) begin
      mul_a = $signed({{7{c_rom_val[24]}}, c_rom_val});
      mul_b = cur_s1;
    end else if (state_q == ST_EVAL_ENERGY) begin
      case (eval_step_q)
        2'd0: begin
          mul_a = $signed({{7{c_rom_val[24]}}, c_rom_val});
          mul_b = cur_s1;
        end
        2'd1: begin
          mul_a = cur_s1;
          mul_b = cur_s1;
        end
        2'd2: begin
          mul_a = cur_s2;
          mul_b = cur_s2;
        end
        default: begin
          mul_a = cs1_latched_q;
          mul_b = cur_s2;
        end
      endcase
    end

    mul_p = $signed({{32{mul_a[31]}}, mul_a}) * $signed({{32{mul_b[31]}}, mul_b});

    // Hann window rounded output
    win_rounded = mul_p + 64'sd16384;
    xw_comb     = $signed(win_rounded[38:15]);

    // Goertzel c_k * s1 rounded >> 22
    cs1_rounded = mul_p + 64'sd2097152;
    cs1_q16_15  = $signed(cs1_rounded[53:22]);

    s0_next = $signed({{8{xw_q[23]}}, xw_q}) + cs1_q16_15 - cur_s2;

    // Final energy on substep 3: (s1^2 + s2^2) - (cs1 * s2)
    mag2_final = mag2_acc_q - mul_p;
    if (mag2_final <= 64'sd0) begin
      bin_energy_u32 = 32'd0;
    end else if (mag2_final[62:54] != 9'd0) begin
      bin_energy_u32 = 32'hFFFF_FFFF;
    end else begin
      bin_energy_u32 = mag2_final[53:22];
    end

    total_energy_sum = {1'b0, acc_total_energy_q} + {1'b0, bin_energy_u32};

    // RAM write control
    ram_we       = 1'b0;
    ram_wdata_s1 = 32'sd0;
    ram_wdata_s2 = 32'sd0;
    if (state_q == ST_CLEAR_RAM) begin
      ram_we       = 1'b1;
      ram_wdata_s1 = 32'sd0;
      ram_wdata_s2 = 32'sd0;
    end else if (state_q == ST_UPDATE_BINS) begin
      ram_we       = 1'b1;
      ram_wdata_s1 = s0_next;
      ram_wdata_s2 = cur_s1;
    end else if (state_q == ST_EVAL_ENERGY && eval_step_q == 2'd3) begin
      ram_we       = 1'b1;
      ram_wdata_s1 = 32'sd0;
      ram_wdata_s2 = 32'sd0;
    end
  end

  // Clean Distributed RAM inference block (no reset on memory array!)
  always_ff @(posedge clk) begin
    if (ram_we) begin
      s1_ram[ram_addr] <= ram_wdata_s1;
      s2_ram[ram_addr] <= ram_wdata_s2;
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n || soft_reset) begin
      state_q            <= ST_CLEAR_RAM;
      sample_idx_q       <= 7'd0;
      bin_idx_q          <= 6'd0;
      eval_step_q        <= 2'd0;
      xw_q               <= 24'sd0;
      cs1_latched_q      <= 32'sd0;
      mag2_acc_q         <= 64'sd0;
      best_bin_q         <= 8'(BIN_START);
      best_energy_q      <= 32'd0;
      acc_total_energy_q <= 32'd0;
      hyst_cnt_q         <= 8'd0;
      peak_bin_o         <= 8'(BIN_START);
      peak_energy_o      <= 32'd0;
      total_energy_o     <= 32'd0;
      window_seq_o       <= 16'd0;
      window_ready_o     <= 1'b0;
      vibration_fault_o  <= 1'b0;
    end else begin
      if (fault_irq_clear) begin
        vibration_fault_o <= 1'b0;
      end

      case (state_q)
        ST_CLEAR_RAM: begin
          if (bin_idx_q == 6'(NUM_BINS - 1)) begin
            bin_idx_q <= 6'd0;
            state_q   <= ST_IDLE;
          end else begin
            bin_idx_q <= bin_idx_q + 6'd1;
          end
        end

        ST_IDLE: begin
          if (sample_valid) begin
            xw_q      <= xw_comb;
            bin_idx_q <= 6'd0;
            state_q   <= ST_UPDATE_BINS;
          end
        end

        ST_UPDATE_BINS: begin
          if (bin_idx_q == 6'(NUM_BINS - 1)) begin
            bin_idx_q   <= 6'd0;
            eval_step_q <= 2'd0;
            if (sample_idx_q == 7'(WINDOW_LEN - 1)) begin
              best_bin_q         <= 8'(BIN_START);
              best_energy_q      <= 32'd0;
              acc_total_energy_q <= 32'd0;
              state_q            <= ST_EVAL_ENERGY;
            end else begin
              sample_idx_q <= sample_idx_q + 7'd1;
              state_q      <= ST_IDLE;
            end
          end else begin
            bin_idx_q <= bin_idx_q + 6'd1;
          end
        end

        ST_EVAL_ENERGY: begin
          case (eval_step_q)
            2'd0: begin
              cs1_latched_q <= cs1_q16_15;
              eval_step_q   <= 2'd1;
            end
            2'd1: begin
              mag2_acc_q  <= mul_p;
              eval_step_q <= 2'd2;
            end
            2'd2: begin
              mag2_acc_q  <= mag2_acc_q + mul_p;
              eval_step_q <= 2'd3;
            end
            default: begin
              if (bin_energy_u32 > best_energy_q) begin
                best_energy_q <= bin_energy_u32;
                best_bin_q    <= 8'(BIN_START) + {2'b00, bin_idx_q};
              end
              acc_total_energy_q <= total_energy_sum[32] ? 32'hFFFF_FFFF : total_energy_sum[31:0];
              eval_step_q        <= 2'd0;

              if (bin_idx_q == 6'(NUM_BINS - 1)) begin
                bin_idx_q <= 6'd0;
                state_q   <= ST_COMMIT;
              end else begin
                bin_idx_q <= bin_idx_q + 6'd1;
              end
            end
          endcase
        end

        ST_COMMIT: begin
          peak_bin_o     <= best_bin_q;
          peak_energy_o  <= best_energy_q;
          total_energy_o <= acc_total_energy_q;
          window_seq_o   <= window_seq_o + 16'd1;
          window_ready_o <= 1'b1;
          sample_idx_q   <= 7'd0;

          if (best_energy_q > fault_energy_thresh) begin
            if (hyst_cnt_q != 8'hFF) begin
              hyst_cnt_q <= hyst_cnt_q + 8'd1;
            end
            if ((fault_hyst_cfg != 8'd0) && ((hyst_cnt_q + 8'd1) >= fault_hyst_cfg)) begin
              vibration_fault_o <= 1'b1;
            end
          end else begin
            hyst_cnt_q <= 8'd0;
          end

          state_q <= ST_IDLE;
        end

        default: begin
          state_q <= ST_IDLE;
        end
      endcase
    end
  end

endmodule
