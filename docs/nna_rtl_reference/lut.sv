// @id: RTL-LUT
// @satisfies: SYS-NNA-LUT
// 2048-entry × DATA_WIDTH SRAM-based lookup table.
// Precomputed values for any 1D function (gamma, sigmoid, tanh, etc.).
// 1 cycle read latency (registered output).

import soc_top_pkg::*;

module lut #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [10:0]                 addr_i,       // 11-bit address (0..2047)
  output logic [DATA_WIDTH-1:0]       data_o,       // Precomputed value at addr_i
  output logic                        valid_o
);

  // ─── SRAM-based LUT storage ──────────────────────────────────────────

  // 2048 entries × DATA_WIDTH
  logic [DATA_WIDTH-1:0] lut_mem [2048];

  // Registered read output (1 cycle latency)
  logic [DATA_WIDTH-1:0] data_q;

  // Address valid check (registered)
  logic addr_valid_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin : lut_read
    if (!rst_ni) begin
      data_q      <= '0;
      addr_valid_q <= 1'b0;
    end else if (valid_i) begin
      data_q      <= lut_mem[addr_i];
      addr_valid_q <= (addr_i < 2048);
    end else begin
      data_q      <= data_q;
      addr_valid_q <= 1'b0;
    end
  end : lut_read

  assign ready_o = 1'b1;          // always ready to accept addresses
  assign data_o  = data_q;
  assign valid_o = addr_valid_q;  // output valid when address was in range

  // ─── SVA: address validity ──────────────────────────────────────────
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> addr_i < 2048);

endmodule : lut
