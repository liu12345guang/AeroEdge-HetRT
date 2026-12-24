// Synthesizable AXI-Stream Register Slice (2-Entry Skid Buffer)
// Breaks combinational paths on both forward (tdata/tvalid/tlast) and
// backward (tready) channels with 100% throughput (0 bubble cycles).

`timescale 1ns/1ps

module axis_reg_slice #(
  parameter int unsigned DATA_WIDTH = 32
) (
  input  logic                  clk,
  input  logic                  rst_n,

  // Slave AXI-Stream input
  input  logic [DATA_WIDTH-1:0] s_axis_tdata,
  input  logic                  s_axis_tvalid,
  output logic                  s_axis_tready,
  input  logic                  s_axis_tlast,

  // Master AXI-Stream output
  output logic [DATA_WIDTH-1:0] m_axis_tdata,
  output logic                  m_axis_tvalid,
  input  logic                  m_axis_tready,
  output logic                  m_axis_tlast
);

  logic [DATA_WIDTH-1:0] m_data_q;
  logic                  m_valid_q;
  logic                  m_last_q;

  logic [DATA_WIDTH-1:0] skid_data_q;
  logic                  skid_valid_q;
  logic                  skid_last_q;

  logic s_fire;
  logic m_fire;

  // Registered outputs only: no combinational loop between s_axis and m_axis.
  assign s_axis_tready = !skid_valid_q;
  assign m_axis_tdata  = m_data_q;
  assign m_axis_tvalid = m_valid_q;
  assign m_axis_tlast  = m_last_q;

  assign s_fire = s_axis_tvalid && !skid_valid_q;
  assign m_fire = m_valid_q && m_axis_tready;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      m_valid_q    <= 1'b0;
      m_data_q     <= '0;
      m_last_q     <= 1'b0;
      skid_valid_q <= 1'b0;
      skid_data_q  <= '0;
      skid_last_q  <= 1'b0;
    end else begin
      if (!m_valid_q) begin
        // Empty: accept directly into output register.
        if (s_fire) begin
          m_valid_q <= 1'b1;
          m_data_q  <= s_axis_tdata;
          m_last_q  <= s_axis_tlast;
        end
      end else if (!skid_valid_q) begin
        // One element in output register.
        if (m_fire && s_fire) begin
          m_valid_q <= 1'b1;
          m_data_q  <= s_axis_tdata;
          m_last_q  <= s_axis_tlast;
        end else if (m_fire && !s_fire) begin
          m_valid_q <= 1'b0;
        end else if (!m_fire && s_fire) begin
          skid_valid_q <= 1'b1;
          skid_data_q  <= s_axis_tdata;
          skid_last_q  <= s_axis_tlast;
        end
      end else begin
        // Full (2 elements): s_axis_tready is 0, so only output can drain.
        if (m_fire) begin
          m_valid_q    <= 1'b1;
          m_data_q     <= skid_data_q;
          m_last_q     <= skid_last_q;
          skid_valid_q <= 1'b0;
        end
      end
    end
  end

endmodule
