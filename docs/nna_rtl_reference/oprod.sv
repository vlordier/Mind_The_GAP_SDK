// @id: RTL-OPROD
// @satisfies: SYS-NNA-MATMUL
// 8x8 outer-product MAC tile.
// Computes C[i][j] += A[i] * B[j] in one cycle for a single tile.
// Supports two modes:
//   mode_i=0: FP16 MAC — signed multiply-accumulate (existing behavior)
//   mode_i=1: BitNet b1.58 ternary — add/sub/zero with 2-bit encoded weights
//     b_i[1:0] encoding: 2'b00→0, 2'b01→+1 (add a_i), 2'b10→-1 (sub a_i), 2'b11→0
// Covers: matmul (via im2col/tiling), all-pairs distance, correlation, BitNet inference.
// Tiles are composed by the NNA sequencer for larger matrices.
// Latency: 1 cycle per tile (pipelined, ready_o is always high).

module oprod #(
  parameter int DATA_WIDTH  = 16,    // Input element precision
  parameter int ACCUM_WIDTH = 32     // Accumulator precision (widened)
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  input  logic                        mode_i,   // 0=FP16 MAC, 1=ternary add/sub
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       a_i [8],   // 8-element A vector
  input  logic [DATA_WIDTH-1:0]       b_i [8],   // 8-element B vector (or 2-bit ternary weight)
  output logic [ACCUM_WIDTH-1:0]      c_o  [8][8],  // Accumulator output
  output logic                        valid_o
);

  // MAC array: 8x8 signed multiply-accumulate
  logic [ACCUM_WIDTH-1:0] c_reg [8][8];

  // Combinational: one tile of MACs per cycle
  always_ff @(posedge clk_i or negedge rst_ni) begin : mac_array
    if (!rst_ni) begin
      for (int i = 0; i < 8; i++) begin
        for (int j = 0; j < 8; j++) begin
          c_reg[i][j] <= '0;
        end
      end
    end else if (valid_i) begin
      for (int i = 0; i < 8; i++) begin
        for (int j = 0; j < 8; j++) begin
          if (mode_i) begin
            // BitNet b1.58 ternary mode: add/sub/zero based on 2-bit encoded weight
            unique case (b_i[j][1:0])
              2'b00:    c_reg[i][j] <= c_reg[i][j];            // weight 0: no change
              2'b01:    c_reg[i][j] <= c_reg[i][j] + $signed(a_i[i]);  // weight +1: add
              2'b10:    c_reg[i][j] <= c_reg[i][j] - $signed(a_i[i]);  // weight -1: subtract
              default:  c_reg[i][j] <= c_reg[i][j];            // reserved: no change
            endcase
          end else begin
            // FP16 mode: signed multiplication with accumulation
            c_reg[i][j] <= c_reg[i][j]
              + $signed(a_i[i]) * $signed(b_i[j]);
          end
        end
      end
    end
  end : mac_array

  // Always ready: accepts one tile per cycle
  assign ready_o = 1'b1;
  assign valid_o = valid_i;
  assign c_o     = c_reg;

endmodule : oprod
