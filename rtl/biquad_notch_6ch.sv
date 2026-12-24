// Synthesizable 6-Channel Time-Multiplexed Pipelined Single-DSP TDF-II Dynamic Notch Filter (v3)
//
// Exploits RBJ notch symmetry (b2 = b0, a1 = b1) AND time-multiplexes ONE shared
// signed 25x25 multiplier across 4 short pipelined cycles per channel beat:
//   ST_MUL_P0 : p0        = round(b0 * x[n] >> 10)              (1 DSP multiply)
//   ST_COMP_Y : y[n]      = sat_q8_15(p0 + w1[n-1])             (add + sat + diff, 0 DSP)
//               d[n]      = x[n] - y[n]
//   ST_MUL_P1 : w1[n]     = round(b1 * d[n] >> 10) + w2[n-1]    (1 DSP multiply)
//   ST_MUL_P2 : w2[n]     = p0 - round(a2 * y[n] >> 10)         (1 DSP multiply)
//
// Benefits over 3-multiplier single-cycle ST_STAGE1 (v1/v2):
//   - Cuts DSP48E1 per notch stage by 67% (6 -> 2 DSP48E1, saving 8 DSP48E1 across 2 stages)
//   - Breaks the (41b add -> sat -> 25b sub -> 25x25 mul -> 40b add) critical path into
//     short registered single-operation stages for clean 100+ MHz Zynq-7010 timing closure
//   - Preserves 0-LSB bit-exact fixed-point output (101.24 dB SQNR vs FP64)
//
// Fixed-point formats (verified by scripts/verify_math_spec.py):
//   Data   x, y : signed 24-bit Q8.15  ([-256, +256))
//   Coeffs      : signed 25-bit Q2.22  ([-4, +4))
//   States w1,w2: signed 40-bit Q12.27 (> +22 dB guaranteed L1 overflow headroom)

`timescale 1ns/1ps

module biquad_notch_6ch #(
  parameter int unsigned NUM_CHANNELS = 6
) (
  input  logic               clk,
  input  logic               rst_n,
  input  logic               soft_reset,

  // Shadow coefficients (latched atomically when s_swap_tag is high on beat accept)
  input  logic signed [24:0] shadow_b0,
  input  logic signed [24:0] shadow_b1,
  input  logic signed [24:0] shadow_a2,
  input  logic               shadow_bypass,

  // AXI-Stream slave (24-bit signed Q8.15 + sideband swap tag)
  input  logic signed [23:0] s_axis_tdata,
  input  logic               s_axis_tvalid,
  output logic               s_axis_tready,
  input  logic               s_axis_tlast,
  input  logic               s_swap_tag,

  // AXI-Stream master (24-bit signed Q8.15 + propagated swap tag)
  output logic signed [23:0] m_axis_tdata,
  output logic               m_axis_tvalid,
  input  logic               m_axis_tready,
  output logic               m_axis_tlast,
  output logic               m_swap_tag,

  // Diagnostics
  output logic               sat_pulse,
  output logic               busy
);

  localparam logic signed [24:0] UNITY_B0  = 25'sd4194304;  // 1.0 in Q2.22
  localparam logic signed [23:0] Q8_15_MAX = 24'sd8388607;
  localparam logic signed [23:0] Q8_15_MIN = -24'sd8388608;

  typedef enum logic [2:0] {
    ST_IDLE   = 3'd0,
    ST_MUL_P0 = 3'd1,
    ST_COMP_Y = 3'd2,
    ST_MUL_P1 = 3'd3,
    ST_MUL_P2 = 3'd4,
    ST_OUT    = 3'd5
  } state_t;

  state_t state_q;

  // Active filter coefficients & bypass flag
  logic signed [24:0] act_b0_q;
  logic signed [24:0] act_b1_q;
  logic signed [24:0] act_a2_q;
  logic               act_bypass_q;

  // Per-channel TDF-II states (Q12.27, 40-bit signed)
  logic signed [39:0] w1_mem [0:NUM_CHANNELS-1];
  logic signed [39:0] w2_mem [0:NUM_CHANNELS-1];

  // Channel tracking (0..NUM_CHANNELS-1)
  logic [2:0] in_ch_q;

  // Registered pipeline operands (decouples I/O, add/sat, and shared DSP multiplier)
  logic signed [23:0] x_pipe_q;
  logic signed [39:0] p0_pipe_q;
  logic signed [39:0] w1_pipe_q;
  logic signed [39:0] w2_pipe_q;
  logic signed [24:0] diff_pipe_q;
  logic [2:0]         ch_pipe_q;
  logic               last_pipe_q;
  logic               swap_pipe_q;

  // Output holding registers (ST_OUT)
  logic signed [23:0] out_data_q;
  logic               out_last_q;
  logic               out_swap_q;
  logic               sat_pulse_q;

  // Effective bypass flag on current input beat
  logic eff_bypass;

  // Shared single 25x25 signed multiplier datapath (Q2.22 * Q9.15 -> Q12.27)
  logic signed [24:0] mul_a;
  logic signed [24:0] mul_b;
  logic signed [49:0] mul_prod;
  logic signed [49:0] mul_rounded;
  logic signed [39:0] mul_q12_27;

  // ST_COMP_Y combinational output & pre-adder difference (no multiplier in this cycle)
  logic signed [40:0] yn_q12_27;
  logic signed [40:0] yn_rounded;
  logic signed [28:0] yn_shifted;
  logic signed [23:0] yn_sat;
  logic               yn_did_sat;
  logic signed [24:0] diff_q9_15;

  assign s_axis_tready = (state_q == ST_IDLE) && !soft_reset;
  assign m_axis_tdata  = out_data_q;
  assign m_axis_tvalid = (state_q == ST_OUT);
  assign m_axis_tlast  = out_last_q;
  assign m_swap_tag    = out_swap_q;
  assign sat_pulse     = sat_pulse_q;
  assign busy          = (state_q != ST_IDLE);

  logic unused_ok;
  assign unused_ok = &{1'b0, mul_rounded[9:0], yn_rounded[11:0]};

  always_comb begin
    eff_bypass = s_swap_tag ? shadow_bypass : act_bypass_q;

    // Select operands for the single shared 25x25 signed multiplier
    unique case (state_q)
      ST_MUL_P0: begin
        mul_a = act_b0_q;
        mul_b = $signed({x_pipe_q[23], x_pipe_q});
      end
      ST_MUL_P1: begin
        mul_a = act_b1_q;
        mul_b = diff_pipe_q;
      end
      ST_MUL_P2: begin
        mul_a = act_a2_q;
        mul_b = $signed({out_data_q[23], out_data_q});
      end
      default: begin
        mul_a = 25'sd0;
        mul_b = 25'sd0;
      end
    endcase

    // Shared 25b * 25b = 50b signed product -> half-up round >> 10 -> 40b Q12.27
    mul_prod    = $signed({{25{mul_a[24]}}, mul_a}) * $signed({{25{mul_b[24]}}, mul_b});
    mul_rounded = mul_prod + 50'sd512;  // + 2^(10-1)
    mul_q12_27  = $signed(mul_rounded[49:10]);

    // ST_COMP_Y: y[n] = sat_q8_15(p0 + w1[n-1]) and d[n] = x[n] - y[n]
    yn_q12_27  = $signed({p0_pipe_q[39], p0_pipe_q}) + $signed({w1_pipe_q[39], w1_pipe_q});
    yn_rounded = yn_q12_27 + 41'sd2048;  // + 2^(12-1)
    yn_shifted = $signed(yn_rounded[40:12]);

    if (yn_shifted > 29'sd8388607) begin
      yn_sat     = Q8_15_MAX;
      yn_did_sat = 1'b1;
    end else if (yn_shifted < -29'sd8388608) begin
      yn_sat     = Q8_15_MIN;
      yn_did_sat = 1'b1;
    end else begin
      yn_sat     = yn_shifted[23:0];
      yn_did_sat = 1'b0;
    end

    diff_q9_15 = $signed({x_pipe_q[23], x_pipe_q}) - $signed({yn_sat[23], yn_sat});
  end

  integer i;
  always_ff @(posedge clk) begin
    if (!rst_n || soft_reset) begin
      state_q      <= ST_IDLE;
      act_b0_q     <= UNITY_B0;
      act_b1_q     <= 25'sd0;
      act_a2_q     <= 25'sd0;
      act_bypass_q <= 1'b1;
      in_ch_q      <= 3'd0;
      x_pipe_q     <= 24'sd0;
      p0_pipe_q    <= 40'sd0;
      w1_pipe_q    <= 40'sd0;
      w2_pipe_q    <= 40'sd0;
      diff_pipe_q  <= 25'sd0;
      ch_pipe_q    <= 3'd0;
      last_pipe_q  <= 1'b0;
      swap_pipe_q  <= 1'b0;
      out_data_q   <= 24'sd0;
      out_last_q   <= 1'b0;
      out_swap_q   <= 1'b0;
      sat_pulse_q  <= 1'b0;
      for (i = 0; i < NUM_CHANNELS; i = i + 1) begin
        w1_mem[i] <= 40'sd0;
        w2_mem[i] <= 40'sd0;
      end
    end else begin
      sat_pulse_q <= 1'b0;

      case (state_q)
        ST_IDLE: begin
          if (s_axis_tvalid) begin
            // Atomic frame-boundary coefficient swap before Beat 0 enters pipeline
            if (s_swap_tag) begin
              act_b0_q     <= shadow_b0;
              act_b1_q     <= shadow_b1;
              act_a2_q     <= shadow_a2;
              act_bypass_q <= shadow_bypass;
              if (act_bypass_q && !shadow_bypass) begin
                for (i = 0; i < NUM_CHANNELS; i = i + 1) begin
                  w1_mem[i] <= 40'sd0;
                  w2_mem[i] <= 40'sd0;
                end
              end
            end

            x_pipe_q    <= s_axis_tdata;
            w1_pipe_q   <= (s_swap_tag && act_bypass_q && !shadow_bypass) ? 40'sd0 : w1_mem[in_ch_q];
            w2_pipe_q   <= (s_swap_tag && act_bypass_q && !shadow_bypass) ? 40'sd0 : w2_mem[in_ch_q];
            ch_pipe_q   <= in_ch_q;
            last_pipe_q <= s_axis_tlast;
            swap_pipe_q <= s_swap_tag;

            if (s_axis_tlast || (in_ch_q == 3'(NUM_CHANNELS - 1))) begin
              in_ch_q <= 3'd0;
            end else begin
              in_ch_q <= in_ch_q + 3'd1;
            end

            if (eff_bypass) begin
              out_data_q      <= s_axis_tdata;
              out_last_q      <= s_axis_tlast;
              out_swap_q      <= s_swap_tag;
              w1_mem[in_ch_q] <= 40'sd0;
              w2_mem[in_ch_q] <= 40'sd0;
              state_q         <= ST_OUT;
            end else begin
              state_q <= ST_MUL_P0;
            end
          end
        end

        ST_MUL_P0: begin
          p0_pipe_q <= mul_q12_27;
          state_q   <= ST_COMP_Y;
        end

        ST_COMP_Y: begin
          out_data_q  <= yn_sat;
          sat_pulse_q <= yn_did_sat;
          diff_pipe_q <= diff_q9_15;
          out_last_q  <= last_pipe_q;
          out_swap_q  <= swap_pipe_q;
          state_q     <= ST_MUL_P1;
        end

        ST_MUL_P1: begin
          w1_mem[ch_pipe_q] <= mul_q12_27 + w2_pipe_q;
          state_q           <= ST_MUL_P2;
        end

        ST_MUL_P2: begin
          w2_mem[ch_pipe_q] <= p0_pipe_q - mul_q12_27;
          state_q           <= ST_OUT;
        end

        ST_OUT: begin
          if (m_axis_tready) begin
            state_q <= ST_IDLE;
          end
        end

        default: begin
          state_q <= ST_IDLE;
        end
      endcase
    end
  end

endmodule
