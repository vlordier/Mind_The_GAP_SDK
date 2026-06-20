// @id: RTL-GRID_SAMPLE
// @satisfies: SYS-NNA-GRID_SAMPLE
// Bilinear interpolation: takes 4 corner pixels and 2 fractional
// coordinates (u,v in 0.8 fixed-point) and produces the interpolated
// pixel value.
// Combinational (1 cycle, ready_o is always high).

import soc_top_pkg::*;

module grid_sample #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       tl_i,    // Top-left corner pixel
  input  logic [DATA_WIDTH-1:0]       tr_i,    // Top-right corner pixel
  input  logic [DATA_WIDTH-1:0]       bl_i,    // Bottom-left corner pixel
  input  logic [DATA_WIDTH-1:0]       br_i,    // Bottom-right corner pixel
  input  logic [7:0]                  u_i,     // Fractional X (0.8 fixed-point, 0..255)
  input  logic [7:0]                  v_i,     // Fractional Y (0.8 fixed-point, 0..255)
  output logic [DATA_WIDTH-1:0]       result_o,
  output logic                        valid_o
);

  // ─── Bilinear interpolation ──────────────────────────────────────────
  //
  // result = TL * (1-u) * (1-v) + TR * u * (1-v) + BL * (1-u) * v + BR * u * v
  //
  // u, v are 0.8 fixed-point (range [0, 1) represented as [0, 255] / 256).
  // Intermediate weights are in 0.16 fixed-point (16 fractional bits).
  // Final result: weighted_sum >> 16, with rounding.

  // Extend u,v to 16-bit
  logic [15:0] u_ext, v_ext;
  logic [15:0] one_minus_u, one_minus_v;

  assign u_ext = {8'b0, u_i};
  assign v_ext = {8'b0, v_i};

  // (1-u) and (1-v) in 0.8 fixed-point
  assign one_minus_u = 16'd256 - u_ext;
  assign one_minus_v = 16'd256 - v_ext;

  // Weights in 0.16 fixed-point (16 fractional bits)
  // Product of two 8-bit fractions = 16-bit fraction
  logic [31:0] w_tl, w_tr, w_bl, w_br;
  logic [31:0] sum;

  assign w_tl = one_minus_u * one_minus_v;  // (1-u)*(1-v)
  assign w_tr = u_ext * one_minus_v;        // u*(1-v)
  assign w_bl = one_minus_u * v_ext;        // (1-u)*v
  assign w_br = u_ext * v_ext;              // u*v

  // Weighted sum: each term is weight(16-bit) * pixel(16-bit) = 32-bit
  // Sum of 4 terms = up to 34 bits, then shift right by 16
  logic signed [33:0] weighted_sum;

  always_comb begin : interpolate
    weighted_sum = $signed(w_tl) * $signed(tl_i)
                 + $signed(w_tr) * $signed(tr_i)
                 + $signed(w_bl) * $signed(bl_i)
                 + $signed(w_br) * $signed(br_i);

    // Shift right by 16 (divide by 256*256), with rounding
    result_o = weighted_sum[33:16] + (weighted_sum[15] ? 1'b1 : 1'b0);
  end : interpolate

  assign ready_o = 1'b1;
  assign valid_o = valid_i;

endmodule : grid_sample
