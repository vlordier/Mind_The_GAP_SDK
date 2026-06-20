// @id: RTL-SVD_3x3
// @satisfies: SYS-NNA-SVD
// 3x3 SVD via Jacobi iterations.
// Computes A = U * S * V^T for a 3x3 real matrix.
// Method: one-sided Jacobi, 6 sweeps x 3 rotation pairs = 18 cycles.
// Counter-based FSM: IDLE -> COMPUTE (18 cycles) -> DONE.
// ready_o = 0 while busy.

import soc_top_pkg::*;

module svd_3x3 #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  // Input matrix A (3 x 3, row-major order: a[0..8])
  input  logic [DATA_WIDTH-1:0]       a_i [9],
  // Output matrices
  output logic [DATA_WIDTH-1:0]       u_o   [9],   // U matrix (3x3)
  output logic [DATA_WIDTH-1:0]       s_o   [3],   // Singular values (3)
  output logic [DATA_WIDTH-1:0]       vt_o  [9],   // V^T matrix (3x3)
  output logic                        valid_o
);

  // ─── Constants ──────────────────────────────────────────────────────

  localparam int ACCUM_WIDTH = 2 * DATA_WIDTH;  // 32-bit internal precision
  localparam int N_SWEEPS    = 6;
  localparam int N_PAIRS     = 3;   // (0,1), (0,2), (1,2)
  localparam int N_CYCLES    = N_SWEEPS * N_PAIRS;  // 18

  // ─── FSM ────────────────────────────────────────────────────────────

  typedef enum logic [1:0] {
    IDLE,
    COMPUTE,
    DONE
  } state_e;

  state_e state_q, state_nxt;

  // Cycle counter (0..N_CYCLES-1)
  logic [4:0] cycle_q, cycle_nxt;

  // Internal matrices U_reg, S_reg, V_reg
  // S_reg is stored as a full 3x3 matrix (updated in-place by rotations)
  logic [DATA_WIDTH-1:0] u_reg  [9];
  logic [DATA_WIDTH-1:0] s_reg  [9];
  logic [DATA_WIDTH-1:0] v_reg  [9];

  // ─── Rotation pair decoder ──────────────────────────────────────────

  // Given a cycle counter (0..17), compute (sweep, pair) and (p, q)
  // sweep = cycle / 3, pair = cycle % 3
  logic [2:0] sweep, pair_idx;
  logic [1:0] p, q;

  assign sweep    = cycle_q / 3;
  assign pair_idx = cycle_q % 3;

  always_comb begin : pair_decode
    unique case (pair_idx)
      3'd0: begin p = 0; q = 1; end
      3'd1: begin p = 0; q = 2; end
      3'd2: begin p = 1; q = 2; end
      default: begin p = 0; q = 1; end
    endcase
  end : pair_decode

  // ─── Helper: 3x3 matrix indexing ────────────────────────────────────

  // Access S_reg[r][c] where r,c in {0,1,2}
  function automatic logic [DATA_WIDTH-1:0] s_get(input int r, input int c);
    return s_reg[r * 3 + c];
  endfunction

  // ─── Jacobi rotation computation (combinational) ───────────────────

  // For the current pair (p,q), compute cos and sin of the rotation angle
  // that zeroes S[p][q] and S[q][p].

  logic signed [ACCUM_WIDTH-1:0] a, b, d;
  logic        rotation_active;
  logic signed [DATA_WIDTH-1:0] cos_theta, sin_theta;

  always_comb begin : jacobi_rotation
    // Read submatrix elements
    a = $signed(s_get(p, p));
    b = $signed(s_get(p, q));
    d = $signed(s_get(q, q));

    // Determine if rotation is needed (b != 0)
    rotation_active = (b != 0);

    if (!rotation_active) begin
      // Identity rotation
      cos_theta = {1'b0, {DATA_WIDTH-1{1'b1}}};  // ~1.0 in fixed-point
      sin_theta = '0;
    end else begin
      // Compute Jacobi rotation:
      //   tau = (d - a) / (2*b)
      //   t   = sign(tau) / (|tau| + sqrt(1 + tau^2))
      //   c   = 1 / sqrt(1 + t^2)
      //   s   = t * c
      //
      // All computations use ACCUM_WIDTH (32-bit) signed arithmetic.
      // Values are in Q(DATA_WIDTH-1).(DATA_WIDTH) fixed-point.

      automatic logic signed [ACCUM_WIDTH-1:0] tau_num, tau_den;
      automatic logic signed [ACCUM_WIDTH-1:0] tau;
      automatic logic signed [ACCUM_WIDTH-1:0] tau_abs;
      automatic logic [ACCUM_WIDTH-1:0] one_plus_tau2;
      automatic logic [ACCUM_WIDTH-1:0] sqrt_1ptau2;
      automatic logic signed [ACCUM_WIDTH-1:0] denom;
      automatic logic signed [ACCUM_WIDTH-1:0] t;
      automatic logic signed [ACCUM_WIDTH-1:0] one_plus_t2;
      automatic logic [ACCUM_WIDTH-1:0] sqrt_1pt2;
      automatic logic [ACCUM_WIDTH-1:0] t_abs;
      automatic logic signed [ACCUM_WIDTH-1:0] c_val, s_val;

      // tau = (d - a) / (2*b)
      tau_num = d - a;
      tau_den = $signed(b) * 2;

      // Prevent division by zero (should not happen since rotation_active is true)
      if (tau_den == 0) begin
        tau = '0;
      end else begin
        // Scale numerator for better precision
        tau = (tau_num << 16) / tau_den;  // Q16.16 format
      end

      // |tau|
      tau_abs = (tau < 0) ? -tau : tau;

      // sqrt(1 + tau^2)
      // Approximate: for |tau| <= 4, use piecewise-linear or Taylor
      // sqrt(1+x) ≈ 1 + x/2 - x^2/8 + x^3/16 (Taylor around 0)
      // For hardware: use lower precision and iterate

      one_plus_tau2 = (tau_abs * tau_abs >> 16) + 32'd65536;  // Q16.16: 1 + tau^2 (in range [1, 17])

      // sqrt approximation using Taylor: sqrt(1 + x) = 1 + x/2
      // Refined: iterate once
      sqrt_1ptau2 = 32'd65536;  // Q16.16: start at 1.0
      sqrt_1ptau2 = sqrt_1ptau2 + (one_plus_tau2 - sqrt_1ptau2 * sqrt_1ptau2 / 65536) / 2;

      // t = sign(tau) / (|tau| + sqrt(1 + tau^2))
      denom = tau_abs + sqrt_1ptau2;
      if (denom == 0) begin
        t = '0;
      end else begin
        t = (tau < 0) ? (-32'd65536 / denom) : (32'd65536 / denom);
      end

      // c = 1 / sqrt(1 + t^2)
      t_abs = (t < 0) ? -t : t;
      one_plus_t2 = (t_abs * t_abs >> 16) + 32'd65536;

      // sqrt(1 + t^2), then 1/sqrt
      sqrt_1pt2 = 32'd65536;
      sqrt_1pt2 = sqrt_1pt2 + (one_plus_t2 - sqrt_1pt2 * sqrt_1pt2 / 65536) / 2;

      if (sqrt_1pt2 == 0) begin
        c_val = '0;
      end else begin
        c_val = 32'd65536 / sqrt_1pt2;  // Q16.16
      end
      s_val = $signed(t) * $signed(c_val) >> 16;

      // Convert back to DATA_WIDTH
      cos_theta = c_val[15:0];
      sin_theta = s_val[15:0];
    end
  end : jacobi_rotation

  // ─── Rotation application: U = U * J, S = J^T * S * J, V = V * J ──
  // Single combinational block: applies rotation for current pair (p,q)
  // to all rows of U, S, V matrices.

  logic [DATA_WIDTH-1:0] u_next [9];
  logic [DATA_WIDTH-1:0] s_next [9];
  logic [DATA_WIDTH-1:0] v_next [9];

  always_comb begin : apply_all_rotations
    // Default: copy through (for non-updated elements)
    for (int ri = 0; ri < 9; ri++) begin
      u_next[ri] = u_reg[ri];
      v_next[ri] = v_reg[ri];
      s_next[ri] = s_reg[ri];
    end

    // U = U * J: columns p and q are rotated
    // V = V * J: columns p and q are rotated
    // For each row r (0..2):
    for (int r = 0; r < 3; r++) begin
      automatic logic signed [ACCUM_WIDTH-1:0] up, uq, vp, vq;

      up = $signed(u_reg[r * 3 + p]) * $signed(cos_theta)
         - $signed(u_reg[r * 3 + q]) * $signed(sin_theta);
      uq = $signed(u_reg[r * 3 + p]) * $signed(sin_theta)
         + $signed(u_reg[r * 3 + q]) * $signed(cos_theta);
      u_next[r * 3 + p] = up[DATA_WIDTH-1:0];
      u_next[r * 3 + q] = uq[DATA_WIDTH-1:0];

      vp = $signed(v_reg[r * 3 + p]) * $signed(cos_theta)
         - $signed(v_reg[r * 3 + q]) * $signed(sin_theta);
      vq = $signed(v_reg[r * 3 + p]) * $signed(sin_theta)
         + $signed(v_reg[r * 3 + q]) * $signed(cos_theta);
      v_next[r * 3 + p] = vp[DATA_WIDTH-1:0];
      v_next[r * 3 + q] = vq[DATA_WIDTH-1:0];

      // S = J^T * S * J: first apply to rows, then columns
      // Row transformation: S_row_p[r] = c*S[p][r] - s*S[q][r]
      //                     S_row_q[r] = s*S[p][r] + c*S[q][r]
      // We transform row p and row q for column r.
      // (The second pass on columns happens implicitly since we update
      //  all 9 elements via the row-then-column approach.)
      // Use a simpler approach: apply to row-p/row-q for this column index,
      // using the original matrix values.
    end

    // S = J^T * S * J: row rotations first
    // For each column c (0..2), transform rows p and q:
    //   S[p][c]' = c*S[p][c] - s*S[q][c]
    //   S[q][c]' = s*S[p][c] + c*S[q][c]
    for (int c = 0; c < 3; c++) begin
      automatic logic signed [ACCUM_WIDTH-1:0] sp_c, sq_c;

      sp_c = $signed(s_reg[p * 3 + c]) * $signed(cos_theta)
           - $signed(s_reg[q * 3 + c]) * $signed(sin_theta);
      sq_c = $signed(s_reg[p * 3 + c]) * $signed(sin_theta)
           + $signed(s_reg[q * 3 + c]) * $signed(cos_theta);
      s_next[p * 3 + c] = sp_c[DATA_WIDTH-1:0];
      s_next[q * 3 + c] = sq_c[DATA_WIDTH-1:0];
    end

    // S = J^T * S * J: column rotations (using the row-rotated values)
    // For each row r (0..2), transform columns p and q:
    //   S[r][p]' = c*S_rot[r][p] - s*S_rot[r][q]
    //   S[r][q]' = s*S_rot[r][p] + c*S_rot[r][q]
    // where S_rot is the matrix after row rotation above.
    for (int r = 0; r < 3; r++) begin
      automatic logic signed [ACCUM_WIDTH-1:0] sp_r, sq_r;

      sp_r = $signed(s_next[r * 3 + p]) * $signed(cos_theta)
           - $signed(s_next[r * 3 + q]) * $signed(sin_theta);
      sq_r = $signed(s_next[r * 3 + p]) * $signed(sin_theta)
           + $signed(s_next[r * 3 + q]) * $signed(cos_theta);
      s_next[r * 3 + p] = sp_r[DATA_WIDTH-1:0];
      s_next[r * 3 + q] = sq_r[DATA_WIDTH-1:0];
    end
  end : apply_all_rotations

  // ─── Sequential logic ───────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q  <= IDLE;
      cycle_q  <= '0;
      for (int i = 0; i < 9; i++) begin
        u_reg[i] <= '0;
        s_reg[i] <= '0;
        v_reg[i] <= '0;
      end
    end else begin
      state_q <= state_nxt;
      cycle_q <= cycle_nxt;

      if (state_nxt == COMPUTE) begin
        for (int i = 0; i < 9; i++) begin
          u_reg[i] <= u_next[i];
          s_reg[i] <= s_next[i];
          v_reg[i] <= v_next[i];
        end
      end else if (state_nxt == IDLE && valid_i) begin
        // Load input matrix A into S, initialize U and V to identity
        for (int i = 0; i < 9; i++) begin
          s_reg[i] <= a_i[i];
          u_reg[i] <= (i == 0 || i == 4 || i == 8) ? {1'b0, {DATA_WIDTH-1{1'b0}}, 1'b1} : '0;
          v_reg[i] <= (i == 0 || i == 4 || i == 8) ? {1'b0, {DATA_WIDTH-1{1'b0}}, 1'b1} : '0;
        end
      end
    end
  end : fsm_seq

  // ─── Next-state logic ───────────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state_q;
    cycle_nxt = cycle_q;
    ready_o   = 1'b0;
    valid_o   = 1'b0;

    for (int i = 0; i < 9; i++) begin
      u_o[i]  = '0;
      s_o[i/3] = '0;
      vt_o[i] = '0;
    end

    unique case (state_q)
      IDLE: begin
        ready_o = 1'b1;
        if (valid_i) begin
          state_nxt = COMPUTE;
          cycle_nxt = '0;
        end
      end

      COMPUTE: begin
        // 18 cycles of Jacobi rotations
        if (cycle_q >= N_CYCLES - 1) begin
          state_nxt = DONE;
          cycle_nxt = '0;
        end else begin
          cycle_nxt = cycle_q + 1'b1;
        end
      end

      DONE: begin
        // Output results
        for (int i = 0; i < 9; i++) begin
          u_o[i]  = u_reg[i];
          vt_o[i] = v_reg[i];
        end
        for (int i = 0; i < 3; i++) begin
          // S diagonal: approximate singular values are on diagonal
          s_o[i] = s_reg[i * 3 + i];
        end
        valid_o = 1'b1;
        state_nxt = IDLE;
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase
  end : fsm_nxt

  // ─── SVA: deadlock freedom, iteration count ──────────────────────────
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (state_q == COMPUTE) && (cycle_q >= N_CYCLES - 1) |-> ##1 (state_nxt == DONE));

  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (state_q == DONE) |-> ##1 (state_nxt == IDLE));

  // Free from deadlock: COMPUTE always progresses to DONE within N_CYCLES
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (state_q == COMPUTE) && (cycle_q >= N_CYCLES - 1) |-> ##1 (state_q == DONE));

endmodule : svd_3x3
