// @id: RTL-SCATTER_GATHER
// @satisfies: SYS-NNA-SCATTER_GATHER
// Indexed load/store unit with 8-entry × DATA_WIDTH register file.
// Dual mode (select_i):
//   0 = gather (read from regfile at address_i)
//   1 = scatter (write data_i to regfile at address_i)
// 1 cycle latency, ready_o is always high.

import soc_top_pkg::*;

module scatter_gather #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic                        select_i,     // 0=gather (read), 1=scatter (write)
  input  logic [2:0]                  addr_i,       // Address/index (0..7)
  input  logic [DATA_WIDTH-1:0]       data_i,       // Data to write (scatter mode)
  output logic [DATA_WIDTH-1:0]       data_o,       // Data read (gather mode)
  output logic                        valid_o
);

  // ─── 8-entry register file ──────────────────────────────────────────

  logic [DATA_WIDTH-1:0] regfile [8];

  // Write enable decoded from valid_i + mode
  logic [7:0] we_dec;
  always_comb begin : we_decode
    we_dec = '0;
    if (valid_i && select_i) begin
      we_dec[addr_i] = 1'b1;
    end
  end : we_decode

  // Register file write
  generate
    for (genvar gv = 0; gv < 8; gv++) begin : gen_rf
      always_ff @(posedge clk_i or negedge rst_ni) begin : rf_ff
        if (!rst_ni) begin
          regfile[gv] <= '0;
        end else if (we_dec[gv]) begin
          regfile[gv] <= data_i;
        end
      end : rf_ff
    end : gen_rf
  endgenerate

  // Read: combinational gather
  assign data_o = regfile[addr_i];

  // Valid output: gather returns data immediately, scatter completes write
  assign ready_o = 1'b1;
  assign valid_o = valid_i;

  // ─── SVA: index bounds check ────────────────────────────────────────
  // addr_i is 3 bits wide (0..7), so it is always in bounds.
  // The assertion documents the invariant.
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> addr_i < 8);

endmodule : scatter_gather
