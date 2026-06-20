// @id: RTL-VECTOR
// @satisfies: SYS-NNA-VECTOR
// Vector unit: element-wise arithmetic on 64 elements per cycle.
// Supports: add, sub, mul (signed), abs, neg, clamp.
// Combinational (1 cycle, ready_o is always high).

import soc_top_pkg::*;

module vector #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [2:0]                  op_i,         // 000=add, 001=sub, 010=mul, 011=abs, 100=neg, 101=clamp
  input  logic [DATA_WIDTH-1:0]       a_i     [VECTOR_WIDTH],  // Input vector A
  input  logic [DATA_WIDTH-1:0]       b_i     [VECTOR_WIDTH],  // Input vector B (operand or clamp bounds)
  output logic [DATA_WIDTH-1:0]       result_o [VECTOR_WIDTH],  // Result vector
  output logic                        valid_o
);

  // Element-wise operation (combinational)
  generate
    for (genvar gv = 0; gv < VECTOR_WIDTH; gv++) begin : gen_elem_ops
      always_comb begin : elem_logic
        unique case (op_i)
          3'd0: begin
            // add
            result_o[gv] = $signed(a_i[gv]) + $signed(b_i[gv]);
          end

          3'd1: begin
            // sub
            result_o[gv] = $signed(a_i[gv]) - $signed(b_i[gv]);
          end

          3'd2: begin
            // mul (signed)
            result_o[gv] = $signed(a_i[gv]) * $signed(b_i[gv]);
          end

          3'd3: begin
            // abs
            result_o[gv] = ($signed(a_i[gv]) < 0) ? -$signed(a_i[gv]) : a_i[gv];
          end

          3'd4: begin
            // neg
            result_o[gv] = -$signed(a_i[gv]);
          end

          3'd5: begin
            // clamp: a_i clamped to [-b_i, b_i]
            automatic logic signed [DATA_WIDTH-1:0] av = $signed(a_i[gv]);
            automatic logic signed [DATA_WIDTH-1:0] bv = $signed(b_i[gv]);
            automatic logic signed [DATA_WIDTH-1:0] nbv = -bv;
            if (av < nbv) begin
              result_o[gv] = nbv;
            end else if (av > bv) begin
              result_o[gv] = bv;
            end else begin
              result_o[gv] = a_i[gv];
            end
          end

          default: begin
            result_o[gv] = '0;
          end
        endcase
      end : elem_logic
    end : gen_elem_ops
  endgenerate

  // Always ready: combinational, accepts every cycle
  assign ready_o = 1'b1;
  assign valid_o = valid_i;

  // ─── SVA: valid_o follows valid_i after 1 cycle ─────────────────────
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> ##1 valid_o);

endmodule : vector
