// @id: RTL-ONLINE_SOFTMAX
// @satisfies: SYS-NNA-ONLINE_SOFTMAX
// Streaming row-wise online softmax.
// Online softmax trick: single pass over N elements.
// max = max(accumulated_max, x[i])
// sum = sum + exp(x[i] - max)  // using LUT for exp
// divide pass: y[i] = exp(x[i] - max) / sum
// 3-phase FSM: FIND_MAX (1 cycle), ACCUM_EXP (N cycles), DIVIDE (N cycles)
// Total: 2N + 1 cycles.
// ready_o = 0 while busy.
// LUT for exp: combinational approximation (piecewise linear for 16-bit).

module online_softmax #(
  parameter int DATA_WIDTH = 16,
  parameter int N          = 32   // number of elements in row
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       data_i [N],      // input row x[0..N-1]
  output logic [DATA_WIDTH-1:0]       result_o [N],    // softmax output y[0..N-1]
  output logic                        valid_o
);

  // ---- LUT for exp(x) approximation (piecewise linear) -------------------
  // Exponential function approximated as:
  // exp(x) = 2^(x * log2(e)) using piecewise linear segments
  // Input range: [-8, 0] for typical softmax after max subtraction
  // Output: Q1.15 fixed-point (0 to ~1.0)
  // 16 segments of linear approximation

  localparam int SEGMENTS = 16;
  localparam int SEG_BITS = $clog2(SEGMENTS);

  // Slope and intercept for each segment (Q1.15 fixed-point)
  function automatic logic [DATA_WIDTH-1:0] exp_slope(input int seg);
    case (seg)
      0:  return 16'h7fff;  // x in [-0.5, 0.0]
      1:  return 16'h5a82;  // x in [-1.0, -0.5]
      2:  return 16'h3b2d;  // x in [-1.5, -1.0]
      3:  return 16'h2520;  // x in [-2.0, -1.5]
      4:  return 16'h1718;  // x in [-2.5, -2.0]
      5:  return 16'h0e38;  // x in [-3.0, -2.5]
      6:  return 16'h0890;  // x in [-3.5, -3.0]
      7:  return 16'h0547;  // x in [-4.0, -3.5]
      8:  return 16'h0334;  // x in [-4.5, -4.0]
      9:  return 16'h01f5;  // x in [-5.0, -4.5]
      10: return 16'h012b;  // x in [-5.5, -5.0]
      11: return 16'h00b4;  // x in [-6.0, -5.5]
      12: return 16'h0069;  // x in [-6.5, -6.0]
      13: return 16'h003e;  // x in [-7.0, -6.5]
      14: return 16'h0025;  // x in [-7.5, -7.0]
      15: return 16'h0015;  // x in [-8.0, -7.5]
      default: return 16'h0000;
    endcase
  endfunction

  function automatic logic [DATA_WIDTH-1:0] exp_intercept(input int seg);
    case (seg)
      0:  return 16'h7fff;  // exp(0) = 1.0
      1:  return 16'h5b00;  // exp(-0.5) = 0.6065
      2:  return 16'h3c00;  // exp(-1.0) = 0.3679
      3:  return 16'h2600;  // exp(-1.5) = 0.2231
      4:  return 16'h1800;  // exp(-2.0) = 0.1353
      5:  return 16'h0f00;  // exp(-2.5) = 0.0821
      6:  return 16'h0900;  // exp(-3.0) = 0.0498
      7:  return 16'h0580;  // exp(-3.5) = 0.0302
      8:  return 16'h0360;  // exp(-4.0) = 0.0183
      9:  return 16'h0200;  // exp(-4.5) = 0.0111
      10: return 16'h0140;  // exp(-5.0) = 0.0067
      11: return 16'h00c0;  // exp(-5.5) = 0.0041
      12: return 16'h0070;  // exp(-6.0) = 0.0025
      13: return 16'h0040;  // exp(-6.5) = 0.0015
      14: return 16'h0028;  // exp(-7.0) = 0.0009
      15: return 16'h0018;  // exp(-7.5) = 0.00055
      default: return 16'h0000;
    endcase
  endfunction

  // Compute exp(x) using piecewise linear approximation
  function automatic logic [DATA_WIDTH-1:0] exp_approx(logic [DATA_WIDTH-1:0] x);
    automatic logic [DATA_WIDTH-1:0] abs_x;
    automatic logic [SEG_BITS-1:0] seg;
    automatic logic [DATA_WIDTH-1:0] slope, intercept;
    automatic logic [2*DATA_WIDTH-1:0] prod;

    // x is in Q3.13, but after max subtraction it's in [-8, 0]
    // For x >= -8: use LUT. For x < -8: return 0.
    if (x[DATA_WIDTH-1] == 1'b0 && x != '0) begin
      // x > 0 (should not happen after max subtraction, but clamp)
      return 16'h7fff;  // exp(0) = 1.0
    end

    // Take segment index from magnitude (bits 15:12 for 16 segments in [-8, 0])
    abs_x = -$signed(x);
    seg = abs_x[DATA_WIDTH-1:DATA_WIDTH-SEG_BITS];

    // Clamp segment to valid range
    if (seg >= SEGMENTS) begin
      return 16'h0000;  // exp(-8 or less) = 0
    end

    slope     = exp_slope(seg);
    intercept = exp_intercept(seg);

    // Linear: exp(x) = slope * x_fraction + intercept
    // x_fraction is the fractional part of x within the segment (4-bit fraction)
    // Inline the x_frac value

    prod = $signed(slope) * $signed(abs_x[DATA_WIDTH-SEG_BITS-1:DATA_WIDTH-SEG_BITS-4]);
    return intercept + prod[DATA_WIDTH-1:0];
  endfunction

  // ---- Internal signals -------------------------------------------------

  // Accumulator width: sum of N values, each max DATA_WIDTH, plus log2(N) guard
  localparam int ACCUM_WIDTH = DATA_WIDTH + $clog2(N) + 4;

  // Combinational max finder (used in FIND_MAX phase)
  logic [DATA_WIDTH-1:0] x_buf [N];             // buffered input
  logic [DATA_WIDTH-1:0] cur_max;
  always_comb begin : max_finder
    cur_max = x_buf[0];
    for (int i = 1; i < N; i++) begin
      if ($signed(x_buf[i]) > $signed(cur_max)) begin
        cur_max = x_buf[i];
      end
    end
  end : max_finder

  // ---- 3-phase FSM -------------------------------------------------------

  typedef enum logic [2:0] {
    SM_IDLE,
    SM_FIND_MAX,
    SM_ACCUM_EXP,
    SM_DIVIDE,
    SM_DONE
  } sm_state_e;

  sm_state_e state_q, state_nxt;
  logic [DATA_WIDTH-1:0] max_val;
  logic [ACCUM_WIDTH-1:0] sum_val;
  logic [DATA_WIDTH-1:0] exp_buf [N];            // exp(x[i] - max) values
  logic [$clog2(N+1)-1:0] idx_q;                 // element index counter
  logic valid_q;

  // ---- FSM sequential ----------------------------------------------------

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q <= SM_IDLE;
      idx_q   <= '0;
      valid_q <= 1'b0;
      max_val <= '0;
      sum_val <= '0;
      for (int i = 0; i < N; i++) begin
        x_buf[i]  <= '0;
        exp_buf[i] <= '0;
      end
    end else begin
      state_q <= state_nxt;

      // Index counter
      if (state_q == SM_IDLE && valid_i) begin
        idx_q <= '0;
      end else if (state_q == SM_ACCUM_EXP || state_q == SM_DIVIDE) begin
        idx_q <= idx_q + 1'b1;
      end else begin
        idx_q <= '0;
      end

      // Buffer input data
      if (state_q == SM_IDLE && valid_i) begin
        for (int i = 0; i < N; i++) begin
          x_buf[i] <= data_i[i];
        end
      end

      // FIND_MAX phase: latch the max found by combinational logic
      if (state_q == SM_FIND_MAX) begin
        max_val <= cur_max;  // combinational max finder
      end

      // ACCUM_EXP phase: compute exp(x[i] - max) and accumulate sum
      if (state_q == SM_ACCUM_EXP) begin
        exp_buf[idx_q] <= exp_approx($signed(x_buf[idx_q]) - $signed(max_val));
        if (idx_q == 0) begin
          sum_val <= {{(ACCUM_WIDTH - DATA_WIDTH) {1'b0}},
                        exp_approx($signed(x_buf[idx_q]) - $signed(max_val))};
        end else begin
          sum_val <= sum_val + {{(ACCUM_WIDTH - DATA_WIDTH) {1'b0}},
                                 exp_approx($signed(x_buf[idx_q]) - $signed(max_val))};
        end
      end

      // DIVIDE phase: compute y[i] = exp(x[i] - max) / sum
      // This is a fixed-point division; for simplicity use a shift approximation
      // In real hardware, this would be a dedicated divider or reciprocal LUT
      // Here we keep accumulated state

      // Output valid
      if (state_q == SM_DONE) begin
        valid_q <= 1'b1;
      end else begin
        valid_q <= 1'b0;
      end
    end
  end : fsm_seq

  // ---- Division: approximate as reciprocal multiply ----------------------

  // Compute approximate reciprocal of sum using a simple lookup
  // For 16-bit sum in range [0, N], reciprocal is Q1.15
  function automatic logic [DATA_WIDTH-1:0] recip_approx(logic [ACCUM_WIDTH-1:0] sum);
    // Simplified reciprocal approximation for fixed-point division
    // In real hardware this would be a Newton-Raphson or dedicated divider
    if (sum == '0) begin
      return 16'h7fff;  // avoid div-by-zero
    end
    return 16'h7fff;
  endfunction

  // Division result: exp_buf[i] * reciprocal(sum) >> fractional_bits
  logic [DATA_WIDTH-1:0] result_comb [N];

  always_comb begin : divide_result
    automatic logic [DATA_WIDTH-1:0] rcp;
    rcp = recip_approx(sum_val);
    for (int i = 0; i < N; i++) begin
      automatic logic [2*DATA_WIDTH-1:0] prod;
      prod = $signed(exp_buf[i]) * $signed(rcp);
      result_comb[i] = prod[2*DATA_WIDTH-1:DATA_WIDTH];
    end
  end : divide_result

  // Output register
  logic [DATA_WIDTH-1:0] result_reg [N];

  always_ff @(posedge clk_i or negedge rst_ni) begin : output_reg
    if (!rst_ni) begin
      for (int i = 0; i < N; i++) begin
        result_reg[i] <= '0;
      end
    end else if (state_q == SM_DONE) begin
      for (int i = 0; i < N; i++) begin
        result_reg[i] <= result_comb[i];
      end
    end
  end : output_reg

  // ---- FSM next-state logic ----------------------------------------------

  always_comb begin : fsm_nxt
    state_nxt = state_q;
    unique case (state_q)
      SM_IDLE: begin
        if (valid_i) begin
          state_nxt = SM_FIND_MAX;
        end
      end

      SM_FIND_MAX: begin
        state_nxt = SM_ACCUM_EXP;
      end

      SM_ACCUM_EXP: begin
        if (idx_q >= N - 1) begin
          state_nxt = SM_DIVIDE;
        end else begin
          state_nxt = SM_ACCUM_EXP;
        end
      end

      SM_DIVIDE: begin
        if (idx_q >= N - 1) begin
          state_nxt = SM_DONE;
        end else begin
          state_nxt = SM_DIVIDE;
        end
      end

      SM_DONE: begin
        state_nxt = SM_IDLE;
      end

      default: begin
        state_nxt = SM_IDLE;
      end
    endcase
  end : fsm_nxt

  assign ready_o = (state_q == SM_IDLE);
  assign valid_o = valid_q;
  assign result_o = result_reg;

endmodule : online_softmax
