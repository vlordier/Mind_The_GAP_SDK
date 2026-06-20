// @id: RTL-QP-SOLVE
// @satisfies: SYS-NNA-QP-SOLVE
// Active-set QP solver (simplified).
//   min 0.5*x^T*H*x + f^T*x   s.t.  A*x <= b
// Simplified gradient projection: N variables, M constraints.
// Sequencer: iterate over M constraints, check feasibility, project.
// Multi-cycle: iter*(N*M*10 + N^3/30) cycles.
// ready_o = 0 while busy.

module qp_solve #(
  parameter int DATA_WIDTH = 16,   // Precision
  parameter int N          = 8,    // Number of variables
  parameter int M          = 16    // Number of constraints
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,
  input  logic                          valid_i,
  output logic                          ready_o,
  // QP data (simplified: direct matrix/vector inputs)
  input  logic [DATA_WIDTH-1:0]         h_i [N][N],    // Hessian (NxN symmetric)
  input  logic [DATA_WIDTH-1:0]         f_i [N],       // Linear cost (N)
  input  logic [DATA_WIDTH-1:0]         a_i [M][N],    // Constraint matrix (MxN)
  input  logic [DATA_WIDTH-1:0]         b_i [M],       // Constraint bounds (M)
  input  logic [7:0]                    max_iter_i,     // Max iterations
  output logic [DATA_WIDTH-1:0]         x_o [N],       // Solution vector (N)
  output logic                          valid_o
);

  // Derived parameters
  localparam int ITER_BITS = 8;
  localparam int VAR_BITS  = (N > 1) ? $clog2(N + 1) : 1;  // var_cnt reaches N, not index 0..N-1
  localparam int CON_BITS  = (M > 1) ? $clog2(M + 1) : 1;  // con_cnt reaches M, not index 0..M-1

  // ─── FSM states ──────────────────────────────────────────────────

  typedef enum logic [2:0] {
    IDLE,
    GRADIENT,       // Compute gradient g = H*x + f
    CHECK_FEAS,     // Check all M constraints
    PROJECT,        // Project violated constraints
    NEXT_ITER,      // Advance iteration counter
    DONE
  } state_e;

  state_e state, state_nxt;

  // ─── Counters ─────────────────────────────────────────────────────

  logic [ITER_BITS-1:0] iter_cnt;     // outer iteration
  logic [CON_BITS-1:0]  con_cnt;     // constraint index
  logic [VAR_BITS-1:0]  var_cnt;     // variable index

  // ─── Working state ────────────────────────────────────────────────

  logic [DATA_WIDTH-1:0] x_mem [N];        // Current solution
  logic [DATA_WIDTH-1:0] grad_mem [N];     // Gradient vector
  logic [DATA_WIDTH-1:0] step_size;        // Gradient step size

  // Active set: which constraints are currently active (tight)
  logic [M-1:0] active_set;

  // ─── FSM next-state ───────────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state;
    case (state)
      IDLE: begin
        if (valid_i) begin
          state_nxt = GRADIENT;
        end
      end
      GRADIENT: begin
        if (var_cnt >= N) begin
          state_nxt = CHECK_FEAS;
        end
      end
      CHECK_FEAS: begin
        if (con_cnt >= M) begin
          state_nxt = PROJECT;
        end
      end
      PROJECT: begin
        state_nxt = NEXT_ITER;
      end
      NEXT_ITER: begin
        if (iter_cnt >= max_iter_i) begin
          state_nxt = DONE;
        end else begin
          state_nxt = GRADIENT;
        end
      end
      DONE: begin
        state_nxt = IDLE;
      end
      default: state_nxt = IDLE;
    endcase
  end : fsm_nxt

  // ─── Helper functions ──────────────────────────────────────────────

  // Compute one gradient element: g[i] = f_i[i] + sum_j H[i][j] * x[j]
  function automatic logic [2*DATA_WIDTH-1:0] compute_gradient(
    input int idx
  );
    automatic logic [2*DATA_WIDTH-1:0] g = f_i[idx];
    for (int j = 0; j < N; j++) begin
      g = g + $signed(h_i[idx][j]) * $signed(x_mem[j]);
    end
    return g;
  endfunction

  // Compute Ax product and squared norm for a constraint
  function automatic logic [2*DATA_WIDTH-1:0] compute_ax(input int c);
    automatic logic [2*DATA_WIDTH-1:0] ax = '0;
    for (int j = 0; j < N; j++) begin
      ax = ax + $signed(a_i[c][j]) * $signed(x_mem[j]);
    end
    return ax;
  endfunction

  function automatic logic [2*DATA_WIDTH-1:0] compute_a_sq(input int c);
    automatic logic [2*DATA_WIDTH-1:0] a_sq = '0;
    for (int j = 0; j < N; j++) begin
      a_sq = a_sq + $signed(a_i[c][j]) * $signed(a_i[c][j]);
    end
    return a_sq;
  endfunction

  // Compute gradient descent step for one variable
  function automatic logic [DATA_WIDTH-1:0] gradient_step(input int i);
    automatic logic [2*DATA_WIDTH-1:0] desc
      = $signed(x_mem[i])
      - $signed(step_size) * $signed(grad_mem[i]);
    return desc[DATA_WIDTH-1:0];
  endfunction

  // ─── FSM sequential ───────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state      <= IDLE;
      iter_cnt   <= '0;
      con_cnt    <= '0;
      var_cnt    <= '0;
      step_size  <= '0;
      active_set <= '0;
    end else begin
      state <= state_nxt;

      unique case (state_nxt)
        IDLE: begin
          iter_cnt   <= '0;
          con_cnt    <= '0;
          var_cnt    <= '0;
          active_set <= '0;
          step_size  <= {1'b0, {DATA_WIDTH-2{1'b1}}, 1'b1};  // ~0.5 default
          for (int i = 0; i < N; i++) begin
            x_mem[i]  <= '0;
            grad_mem[i] <= '0;
          end
        end

        GRADIENT: begin
          // Compute gradient: g = H*x + f (one element per cycle)
          if (var_cnt < N) begin
            grad_mem[var_cnt] <= compute_gradient(var_cnt)[DATA_WIDTH-1:0];
          end
          var_cnt <= var_cnt + 1;
        end

        CHECK_FEAS: begin
          // Check constraint con_cnt: A[con_cnt]*x <= b[con_cnt]
          if (con_cnt < M) begin
            // Use helper to avoid blocking assignments
            if ($signed(compute_ax(con_cnt)) > $signed(b_i[con_cnt])) begin
              active_set[con_cnt] <= 1'b1;
            end else begin
              active_set[con_cnt] <= 1'b0;
            end
          end
          con_cnt <= con_cnt + 1;
        end

        PROJECT: begin
          // Gradient projection step:
          //   x_new = x - step * g
          //   x_new = project onto feasible set (clamp violated constraints)

          // First: gradient descent step (use gradient_step helper)
          for (int i = 0; i < N; i++) begin
            x_mem[i] <= gradient_step(i);
          end

          // Then: project onto active constraints
          // For each active constraint c, project x such that A[c]*x = b[c]
          // Simplified: orthogonal projection onto hyperplane
          for (int c = 0; c < M; c++) begin
            if (active_set[c]) begin
              // Use helpers for ax and a_sq to avoid blocking assignments
              automatic logic [2*DATA_WIDTH-1:0] ax = compute_ax(c);
              automatic logic [2*DATA_WIDTH-1:0] a_sq_val = compute_a_sq(c);

              // projection_factor = (b - A*x) / ||A||^2
              // x += projection_factor * A[c]
              if (a_sq_val != '0) begin
                automatic logic [DATA_WIDTH-1:0] diff
                  = $signed(b_i[c]) - $signed(ax);
                // Simplified: divide (shift approximation)
                automatic logic [DATA_WIDTH-1:0] factor
                  = diff >>> $clog2(a_sq_val > 0 ? a_sq_val : 1);

                for (int j = 0; j < N; j++) begin
                  x_mem[j] <= $signed(x_mem[j])
                    + $signed(factor) * $signed(a_i[c][j]);
                end
              end
            end
          end
        end

        NEXT_ITER: begin
          iter_cnt <= iter_cnt + 1;
          con_cnt  <= '0;
          var_cnt  <= '0;
        end

        DONE: begin
          // Output solution
          for (int i = 0; i < N; i++) begin
            x_o[i] <= x_mem[i];
          end
        end

        default: begin
          iter_cnt <= '0;
          con_cnt  <= '0;
          var_cnt  <= '0;
        end
      endcase
    end
  end : fsm_seq

  // ─── Ready / Valid ─────────────────────────────────────────────────

  assign ready_o = (state == IDLE);
  assign valid_o = (state == DONE);

endmodule : qp_solve
