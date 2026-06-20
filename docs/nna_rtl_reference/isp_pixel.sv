// @id: RTL-ISP_PIXEL
// @satisfies: SYS-NNA-ISP
// ISP pixel pipeline: converts RAW pixels to processed RGB values.
// Pipeline stages:
//   1. Black level correction    (subtract black level)
//   2. White balance             (multiply by per-channel gain)
//   3. Gamma correction          (piecewise linear approximation)
//   4. Color correction matrix   (3x3 matrix multiply)
// 1 cycle throughput, 4 cycle latency (fully pipelined).
// ready_o is always high.

import soc_top_pkg::*;

module isp_pixel #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  // RAW pixel inputs (R, G, B channels)
  input  logic [11:0]                 raw_r_i,
  input  logic [11:0]                 raw_g_i,
  input  logic [11:0]                 raw_b_i,
  // Black level offsets per channel
  input  logic [11:0]                 bl_r_i,
  input  logic [11:0]                 bl_g_i,
  input  logic [11:0]                 bl_b_i,
  // White balance gains (per-channel, 0.12 fixed-point: [0, 4))
  input  logic [11:0]                 wb_r_i,
  input  logic [11:0]                 wb_g_i,
  input  logic [11:0]                 wb_b_i,
  // Gamma correction enable and threshold
  input  logic                        gamma_en_i,
  // Color correction matrix (3x3, row-major, Q8.8 fixed-point)
  input  logic [DATA_WIDTH-1:0]       cc_mtx_i [9],
  // Output RGB pixel
  output logic [DATA_WIDTH-1:0]       rgb_r_o,
  output logic [DATA_WIDTH-1:0]       rgb_g_o,
  output logic [DATA_WIDTH-1:0]       rgb_b_o,
  output logic                        valid_o
);

  // ─── Pipeline registers (4 stages) ──────────────────────────────────

  // Stage 1: black level correction
  logic signed [15:0] s1_r, s1_g, s1_b;

  // Stage 2: white balance
  logic signed [31:0] s2_r, s2_g, s2_b;

  // Stage 3: gamma correction
  logic [DATA_WIDTH-1:0] s3_r, s3_g, s3_b;

  // Stage 4: color correction matrix (output)
  logic [DATA_WIDTH-1:0] s4_r, s4_g, s4_b;

  // Valid propagation through pipeline (4-stage shift register)
  logic [3:0] valid_pipe;  // s1_valid, s2_valid, s3_valid, s4_valid

  // ─── Black level computation (combinational) ────────────────────────

  logic signed [15:0] bl_sub_r;
  logic signed [15:0] bl_sub_g;
  logic signed [15:0] bl_sub_b;

  always_comb begin : bl_compute
    bl_sub_r = $signed({4'b0, raw_r_i}) - $signed({4'b0, bl_r_i});
    bl_sub_g = $signed({4'b0, raw_g_i}) - $signed({4'b0, bl_g_i});
    bl_sub_b = $signed({4'b0, raw_b_i}) - $signed({4'b0, bl_b_i});
  end : bl_compute

  // ─── Stage 1: Black level correction (registered) ───────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : stage1_bl
    if (!rst_ni) begin
      s1_r <= '0;
      s1_g <= '0;
      s1_b <= '0;
      valid_pipe[0] <= 1'b0;
    end else begin
      s1_r <= (bl_sub_r < 0) ? '0 : bl_sub_r[15:0];
      s1_g <= (bl_sub_g < 0) ? '0 : bl_sub_g[15:0];
      s1_b <= (bl_sub_b < 0) ? '0 : bl_sub_b[15:0];
      valid_pipe[0] <= valid_i;
    end
  end : stage1_bl

  // ─── Stage 2: White balance (registered) ────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : stage2_wb
    if (!rst_ni) begin
      s2_r <= '0;
      s2_g <= '0;
      s2_b <= '0;
      valid_pipe[1] <= 1'b0;
    end else begin
      s2_r <= $signed(s1_r) * $signed({4'b0, wb_r_i});
      s2_g <= $signed(s1_g) * $signed({4'b0, wb_g_i});
      s2_b <= $signed(s1_b) * $signed({4'b0, wb_b_i});
      valid_pipe[1] <= valid_pipe[0];
    end
  end : stage2_wb

  // ─── Gamma input extraction (combinational) ─────────────────────────

  logic [DATA_WIDTH-1:0] gamma_in_r;
  logic [DATA_WIDTH-1:0] gamma_in_g;
  logic [DATA_WIDTH-1:0] gamma_in_b;
  logic                   gamma_we;

  always_comb begin : gamma_input
    gamma_in_r = s2_r[27:12];
    gamma_in_g = s2_g[27:12];
    gamma_in_b = s2_b[27:12];
  end : gamma_input

  // ─── Stage 3: Gamma correction (registered) ─────────────────────────

  localparam int GAMMA_THRESHOLD = 1024;
  localparam int GAMMA_SLOPE_LO  = 2048;
  localparam int GAMMA_SLOPE_HI  = 1024;
  localparam int GAMMA_OFFSET    = 1024;

  always_ff @(posedge clk_i or negedge rst_ni) begin : stage3_gamma
    if (!rst_ni) begin
      s3_r <= '0;
      s3_g <= '0;
      s3_b <= '0;
      valid_pipe[2] <= 1'b0;
    end else if (gamma_en_i) begin
      if (gamma_in_r < GAMMA_THRESHOLD) begin
        s3_r <= (gamma_in_r * GAMMA_SLOPE_LO) >> 12;
      end else begin
        s3_r <= ((gamma_in_r - 16'(GAMMA_THRESHOLD)) * 16'(GAMMA_SLOPE_HI) >> 12) + 16'(GAMMA_OFFSET);
      end
      if (gamma_in_g < GAMMA_THRESHOLD) begin
        s3_g <= (gamma_in_g * GAMMA_SLOPE_LO) >> 12;
      end else begin
        s3_g <= ((gamma_in_g - 16'(GAMMA_THRESHOLD)) * 16'(GAMMA_SLOPE_HI) >> 12) + 16'(GAMMA_OFFSET);
      end
      if (gamma_in_b < GAMMA_THRESHOLD) begin
        s3_b <= (gamma_in_b * GAMMA_SLOPE_LO) >> 12;
      end else begin
        s3_b <= ((gamma_in_b - 16'(GAMMA_THRESHOLD)) * 16'(GAMMA_SLOPE_HI) >> 12) + 16'(GAMMA_OFFSET);
      end
      valid_pipe[2] <= valid_pipe[1];
    end else begin
      s3_r <= gamma_in_r;
      s3_g <= gamma_in_g;
      s3_b <= gamma_in_b;
      valid_pipe[2] <= valid_pipe[1];
    end
  end : stage3_gamma

  // ─── Color correction computation (combinational) ───────────────────

  logic signed [31:0] cc_acc_r;
  logic signed [31:0] cc_acc_g;
  logic signed [31:0] cc_acc_b;

  always_comb begin : cc_compute
    cc_acc_r = $signed(s3_r) * $signed(cc_mtx_i[0])
             + $signed(s3_g) * $signed(cc_mtx_i[1])
             + $signed(s3_b) * $signed(cc_mtx_i[2]);
    cc_acc_g = $signed(s3_r) * $signed(cc_mtx_i[3])
             + $signed(s3_g) * $signed(cc_mtx_i[4])
             + $signed(s3_b) * $signed(cc_mtx_i[5]);
    cc_acc_b = $signed(s3_r) * $signed(cc_mtx_i[6])
             + $signed(s3_g) * $signed(cc_mtx_i[7])
             + $signed(s3_b) * $signed(cc_mtx_i[8]);
  end : cc_compute

  // ─── Stage 4: Color correction matrix (registered) ──────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : stage4_cc
    if (!rst_ni) begin
      s4_r <= '0;
      s4_g <= '0;
      s4_b <= '0;
      valid_pipe[3] <= 1'b0;
    end else begin
      s4_r <= (cc_acc_r < 0) ? '0 : (cc_acc_r >>> 8);
      s4_g <= (cc_acc_g < 0) ? '0 : (cc_acc_g >>> 8);
      s4_b <= (cc_acc_b < 0) ? '0 : (cc_acc_b >>> 8);
      valid_pipe[3] <= valid_pipe[2];
    end
  end : stage4_cc

  // ─── Output mapping ─────────────────────────────────────────────────

  assign ready_o = 1'b1;
  assign valid_o = valid_pipe[3];
  assign rgb_r_o = s4_r;
  assign rgb_g_o = s4_g;
  assign rgb_b_o = s4_b;

  // ─── SVA: pipeline valid propagation ────────────────────────────────

  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> ##4 valid_o);

endmodule : isp_pixel
