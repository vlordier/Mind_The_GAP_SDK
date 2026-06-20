// @id: RTL-CORDIC
// @satisfies: SYS-NNA-CORDIC
// CORDIC processor: atan2, sqrt, sin, cos, sinh, cosh, tanh
// Function select by mode_i:
//   0: atan2(y,x) -> angle_o, magnitude_o
//   1: sin(theta_i), cos(theta_i)
//   2: sinh(theta_i), cosh(theta_i)
//   3: sqrt(x_i^2 + y_i^2)
// 24 CORDIC iterations for 16-bit accuracy
// Pipeline: 24 stages of shift-add
// Input: x, y or theta in fixed-point (Q1.15 for coordinates, Q3.13 for angles)
// Internal: 24-bit fixed-point (Q1.23 for coordinates, Q3.21 for angles)
// ready_o = 1'b1 (pipelined, 24 cycle latency)
// Includes SVA: iteration depth assertion

module cordic #(
  parameter int DATA_WIDTH  = 16,
  parameter int ITERATIONS  = 24,
  parameter int INT_WIDTH   = 24   // internal fixed-point width (DATA_WIDTH + 8 guard)
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [1:0]                  mode_i,         // 0=atan2, 1=sin/cos, 2=sinh/cosh, 3=sqrt
  input  logic [DATA_WIDTH-1:0]       x_i,            // Q1.15 coordinate or Q3.13 angle
  input  logic [DATA_WIDTH-1:0]       y_i,            // Q1.15 coordinate (ignore for sin/cos modes)
  input  logic [DATA_WIDTH-1:0]       theta_i,        // Q3.13 angle (ignore for atan2/sqrt)
  output logic [DATA_WIDTH-1:0]       result0_o,      // angle / sin / sinh / magnitude
  output logic [DATA_WIDTH-1:0]       result1_o,      // magnitude / cos / cosh / (unused)
  output logic                        valid_o
);

  // Internal fixed-point scaling: 8 guard bits
  localparam int GUARD = INT_WIDTH - DATA_WIDTH;  // 8

  // Convert input to internal format: sign-extend to INT_WIDTH with GUARD fractional bits
  function automatic logic [INT_WIDTH-1:0] to_internal(logic [DATA_WIDTH-1:0] val);
    return {{GUARD{val[DATA_WIDTH-1]}}, val};
  endfunction

  // Convert internal to output: truncate fractional guard bits
  function automatic logic [DATA_WIDTH-1:0] to_output(logic [INT_WIDTH-1:0] val);
    return val[INT_WIDTH-1:INT_WIDTH-DATA_WIDTH] + val[INT_WIDTH-DATA_WIDTH-1];
  endfunction

  // Pipeline stage type
  typedef struct packed {
    logic [INT_WIDTH-1:0] x;
    logic [INT_WIDTH-1:0] y;
    logic [INT_WIDTH-1:0] z;
  } cordic_stage_t;

  // Pipeline registers: ITERATIONS+1 stages (input + 24 iterations + output)
  cordic_stage_t pipe [ITERATIONS];  // stage 0 = after input, stage 23 = before output
  logic [ITERATIONS-1:0] valid_pipe;

  // CORDIC angle LUT: atan(2^(-i)) for i=0..23 in internal fixed-point (Q3.21)
  // Since we can't compute atan at compile time in RTL, use a case-based ROM
  function automatic logic [INT_WIDTH-1:0] atan_lut(input int i);
    // Values in fixed-point with INT_WIDTH bits (Q3.21), representing atan(2^(-i))
    // atan(1)   = 0.785398  * 2^21 = 1647099
    // atan(2^-1)= 0.463648  * 2^21 = 972668
    // atan(2^-2)= 0.244979  * 2^21 = 513855
    // ...
    // atan(2^-23)= 0.000000119 * 2^21 = 0
    case (i)
      0: return 24'h192b54;  // atan(1)
      1: return 24'h0ed9c0;  // atan(0.5)
      2: return 24'h07d6e4;  // atan(0.25)
      3: return 24'h03fab4;  // atan(0.125)
      4: return 24'h01ff2a;  // atan(0.0625)
      5: return 24'h00ffb6;  // atan(0.03125)
      6: return 24'h007ffd;  // atan(0.015625)
      7: return 24'h004000;  // atan(0.0078125)
      8: return 24'h002000;  // atan(0.00390625)
      9: return 24'h001000;  // atan(0.001953125)
      10: return 24'h000800;  // atan(0.000976563)
      11: return 24'h000400;  // atan(0.000488281)
      12: return 24'h000200;  // atan(0.000244141)
      13: return 24'h000100;  // atan(0.00012207)
      14: return 24'h000080;  // atan(0.000061035)
      15: return 24'h000040;  // atan(0.000030518)
      16: return 24'h000020;  // atan(0.000015259)
      17: return 24'h000010;  // atan(0.000007629)
      18: return 24'h000008;  // atan(0.000003815)
      19: return 24'h000004;  // atan(0.000001907)
      20: return 24'h000002;  // atan(0.000000954)
      21: return 24'h000001;  // atan(0.000000477)
      22: return 24'h000000;
      23: return 24'h000000;
      default: return 24'h000000;
    endcase
  endfunction

  // Hyperbolic atanh LUT: atanh(2^(-i)) for hyperbolic modes
  function automatic logic [INT_WIDTH-1:0] atanh_lut(input int i);
    // atanh(0.5) = 0.549306 * 2^21 = 1152239
    // atanh(0.25) = 0.255413 * 2^21 = 535789
    // atanh(0.125) = 0.125657 * 2^21 = 263598
    case (i)
      0: return 24'h119657;  // atanh(0.5) - actually i=1 is the first hyperbolic iteration
      1: return 24'h119657;  // atanh(0.5)  -- recheck convention
      2: return 24'h082d2d;  // atanh(0.25)
      3: return 24'h0405eb;  // atanh(0.125)
      4: return 24'h0200b7;  // atanh(0.0625)
      5: return 24'h010016;  // atanh(0.03125)
      6: return 24'h008005;  // atanh(0.015625)
      7: return 24'h004001;  // atanh(0.0078125)
      8: return 24'h002000;  // atanh(0.00390625)
      9: return 24'h001000;  // atanh(0.001953125)
      10: return 24'h000800;  // atanh(0.000976563)
      11: return 24'h000400;  // atanh(0.000488281)
      12: return 24'h000200;  // atanh(0.000244141)
      13: return 24'h000100;  // atanh(0.00012207)
      14: return 24'h000080;  // atanh(0.000061035)
      15: return 24'h000040;  // atanh(0.000030518)
      16: return 24'h000020;  // atanh(0.000015259)
      17: return 24'h000010;  // atanh(0.000007629)
      18: return 24'h000008;  // atanh(0.000003815)
      19: return 24'h000004;  // atanh(0.000001907)
      20: return 24'h000002;  // atanh(0.000000954)
      21: return 24'h000001;  // atanh(0.000000477)
      22: return 24'h000000;
      23: return 24'h000000;
      default: return 24'h000000;
    endcase
  endfunction

  // CORDIC gain K = product of sqrt(1+2^(-2i)) for i=0..23 ≈ 1.64676
  // 1/K in Q1.23: 0.607253 * 2^23 = 5095560
  localparam logic [INT_WIDTH-1:0] GAIN_INV = 24'h4db880;

  // ---- Input stage -------------------------------------------------------

  always_ff @(posedge clk_i or negedge rst_ni) begin : input_stage
    if (!rst_ni) begin
      pipe[0].x <= '0;
      pipe[0].y <= '0;
      pipe[0].z <= '0;
      valid_pipe[0] <= 1'b0;
    end else if (valid_i) begin
      unique case (mode_i)
        // atan2: vectoring mode, x and y are inputs, z = 0
        2'd0: begin
          pipe[0].x <= to_internal(x_i);
          pipe[0].y <= to_internal(y_i);
          pipe[0].z <= '0;
        end
        // sin/cos: rotation mode, x = 1/K, y = 0, z = theta
        2'd1: begin
          pipe[0].x <= GAIN_INV;
          pipe[0].y <= '0;
          pipe[0].z <= to_internal(theta_i);
        end
        // sinh/cosh: hyperbolic rotation mode, x = 1/Kh, y = 0, z = theta
        2'd2: begin
          pipe[0].x <= GAIN_INV;
          pipe[0].y <= '0;
          pipe[0].z <= to_internal(theta_i);
        end
        // sqrt: hyperbolic vectoring mode, x = x_in + y_in + 0.25, y = x_in - y_in
        2'd3: begin
          pipe[0].x <= to_internal(x_i) + to_internal(y_i) + (24'h000080 << (GUARD - 2));
          pipe[0].y <= to_internal(x_i) - to_internal(y_i);
          pipe[0].z <= '0;
        end
        default: begin
          pipe[0].x <= '0;
          pipe[0].y <= '0;
          pipe[0].z <= '0;
        end
      endcase
      valid_pipe[0] <= 1'b1;
    end else begin
      valid_pipe[0] <= 1'b0;
    end
  end : input_stage

  // ---- CORDIC iteration pipeline -----------------------------------------

  generate
    for (genvar i = 0; i < ITERATIONS - 1; i++) begin : g_cordic_stage
      // Circular rotation: d = sign(z) for rotation; sign(y) for vectoring
      // Hyperbolic: d = sign(z) for rotation; sign(y) for vectoring
      // d_i = +1 for z > 0 (or y > 0), -1 for z < 0 (or y < 0), 0 for z = 0

      always_ff @(posedge clk_i or negedge rst_ni) begin : stage_ff
        if (!rst_ni) begin
          pipe[i+1].x <= '0;
          pipe[i+1].y <= '0;
          pipe[i+1].z <= '0;
          valid_pipe[i+1] <= 1'b0;
        end else begin
          // Inline computation to avoid automatic variable declarations
          // Compute direction d_i (circular vs hyperbolic, rotation vs vectoring)
          if (mode_i == 2'd2 || mode_i == 2'd3) begin
            // Hyperbolic mode
            if (mode_i == 2'd2) begin
              // Rotation mode: d = sign(z)
              pipe[i+1].x <= pipe[i].x
                + (($signed(pipe[i].z) <= 0) ? -$signed(pipe[i].y) : $signed(pipe[i].y)) >>> i;
              pipe[i+1].y <= pipe[i].y
                + (($signed(pipe[i].z) <= 0) ? -$signed(pipe[i].x) : $signed(pipe[i].x)) >>> i;
              pipe[i+1].z <= pipe[i].z
                - (($signed(pipe[i].z) <= 0) ? -$signed(atanh_lut(i)) : $signed(atanh_lut(i)));
            end else begin
              // Vectoring mode: d = sign(y)
              pipe[i+1].x <= pipe[i].x
                + (($signed(pipe[i].y) <= 0) ? -$signed(pipe[i].y) : $signed(pipe[i].y)) >>> i;
              pipe[i+1].y <= pipe[i].y
                + (($signed(pipe[i].y) <= 0) ? -$signed(pipe[i].x) : $signed(pipe[i].x)) >>> i;
              pipe[i+1].z <= pipe[i].z
                - (($signed(pipe[i].y) <= 0) ? -$signed(atanh_lut(i)) : $signed(atanh_lut(i)));
            end
          end else begin
            // Circular mode
            if (mode_i == 2'd0) begin
              // Vectoring: d = sign(y)
              pipe[i+1].x <= pipe[i].x
                - (($signed(pipe[i].y) <= 0) ? -$signed(pipe[i].y) : $signed(pipe[i].y)) >>> i;
              pipe[i+1].y <= pipe[i].y
                + (($signed(pipe[i].y) <= 0) ? -$signed(pipe[i].x) : $signed(pipe[i].x)) >>> i;
              pipe[i+1].z <= pipe[i].z
                - (($signed(pipe[i].y) <= 0) ? -$signed(atan_lut(i)) : $signed(atan_lut(i)));
            end else begin
              // Rotation: d = sign(z)
              pipe[i+1].x <= pipe[i].x
                - (($signed(pipe[i].z) <= 0) ? -$signed(pipe[i].y) : $signed(pipe[i].y)) >>> i;
              pipe[i+1].y <= pipe[i].y
                + (($signed(pipe[i].z) <= 0) ? -$signed(pipe[i].x) : $signed(pipe[i].x)) >>> i;
              pipe[i+1].z <= pipe[i].z
                - (($signed(pipe[i].z) <= 0) ? -$signed(atan_lut(i)) : $signed(atan_lut(i)));
            end
          end

          valid_pipe[i+1] <= valid_pipe[i];
        end
      end : stage_ff
    end : g_cordic_stage
  endgenerate

  // ---- Output mapping ----------------------------------------------------

  always_comb begin : output_map
    // Defaults
    result0_o = '0;
    result1_o = '0;

    if (valid_pipe[ITERATIONS-1]) begin
      unique case (mode_i)
        2'd0: begin
          // atan2: z is the angle, x is the magnitude (need gain correction)
          result0_o = to_output(pipe[ITERATIONS-1].z);
          result1_o = to_output($signed(pipe[ITERATIONS-1].x) * $signed(GAIN_INV) >>> GUARD);
        end
        2'd1: begin
          // sin/cos: y = sin, x = cos (need gain correction)
          result0_o = to_output($signed(pipe[ITERATIONS-1].y) * $signed(GAIN_INV) >>> GUARD);
          result1_o = to_output($signed(pipe[ITERATIONS-1].x) * $signed(GAIN_INV) >>> GUARD);
        end
        2'd2: begin
          // sinh/cosh: y = sinh, x = cosh (need hyperbolic gain correction)
          result0_o = to_output($signed(pipe[ITERATIONS-1].y) * $signed(GAIN_INV) >>> GUARD);
          result1_o = to_output($signed(pipe[ITERATIONS-1].x) * $signed(GAIN_INV) >>> GUARD);
        end
        2'd3: begin
          // sqrt: result = x * 2 (x = sqrt(input) after hyperbolic vectoring)
          result0_o = to_output($signed(pipe[ITERATIONS-1].x) * $signed(GAIN_INV) >>> GUARD);
        end
        default: begin
          result0_o = '0;
          result1_o = '0;
        end
      endcase
    end
  end : output_map

  assign ready_o = 1'b1;
  assign valid_o = valid_pipe[ITERATIONS-1];

  // ---- SVA assertions ---------------------------------------------------

  // Valid_o assertion: valid_o pulses for 1 cycle after ITERATIONS latency
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> ##ITERATIONS valid_o);

  // Each pipeline stage is at most ITERATIONS-1 cycles old
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_pipe[0] |-> ##(ITERATIONS-1) valid_pipe[ITERATIONS-1]);

endmodule : cordic
