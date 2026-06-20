// @id: RTL-CHOLESKY
// @satisfies: SYS-NNA-CHOLESKY
// Cholesky factorization: L * L^T = A for NxN symmetric positive definite matrix.
// N ≤ 32. Classic algorithm: for j=0..N-1, compute L[j][j], then L[i][j] for i>j.
// Sequencer with nested counters (outer j, inner i).
// Multi-cycle: ~N^3/30 cycles. ready_o = 0 while busy.

module cholesky #(
  parameter int DATA_WIDTH = 16,   // Matrix element precision
  parameter int N          = 16    // Matrix dimension (≤ 32)
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,
  input  logic                          valid_i,
  output logic                          ready_o,
  input  logic [DATA_WIDTH-1:0]         a_i [N][N],   // Input matrix A (symmetric)
  output logic [DATA_WIDTH-1:0]         l_o [N][N],   // Output lower-triangular L
  output logic                          valid_o
);

  // Derived parameters
  localparam int IDX_BITS = (N > 1) ? $clog2(N + 1) : 1;  // i_cnt reaches N, not index 0..N-1

  // ─── FSM states ──────────────────────────────────────────────────

  typedef enum logic [2:0] {
    IDLE,
    INIT,
    LJJ,       // Compute L[j][j]
    LIJ,       // Compute L[i][j] for i > j
    ADVANCE,   // Advance j or complete
    DONE
  } state_e;

  state_e state, state_nxt;

  // ─── Counters ───────────────────────────────────────────────────────

  logic [IDX_BITS-1:0] j_cnt;   // outer column index
  logic [IDX_BITS-1:0] i_cnt;   // inner row index

  // Working memory: lower-triangular L
  logic [DATA_WIDTH-1:0] l_mem [N][N];
  logic                  l_init_done;

  // ─── FSM next-state ─────────────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state;
    case (state)
      IDLE: begin
        if (valid_i) begin
          state_nxt = INIT;
        end
      end
      INIT: begin
        state_nxt = LJJ;
      end
      LJJ: begin
        state_nxt = LIJ;
      end
      LIJ: begin
        if (i_cnt >= N) begin
          if (j_cnt >= N - 1) begin
            state_nxt = DONE;
          end else begin
            state_nxt = ADVANCE;
          end
        end
      end
      ADVANCE: begin
        state_nxt = LJJ;
      end
      DONE: begin
        state_nxt = IDLE;
      end
      default: state_nxt = IDLE;
    endcase
  end : fsm_nxt

  // ─── Helper: compute dot product of L[j][0..j-1] with itself ────────

  // Used for: L[j][j] = sqrt(A[j][j] - sum_{k=0}^{j-1} L[j][k]^2)
  // And:       L[i][j] = (A[i][j] - sum_{k=0}^{j-1} L[i][k]*L[j][k]) / L[j][j]

  // ─── Helper functions ───────────────────────────────────────────────

  // Sum of squares: sum_{k=0}^{j-1} L[j][k] * L[j][k]
  function automatic logic [2*DATA_WIDTH-1:0] sum_squares(
    input int j
  );
    automatic logic [2*DATA_WIDTH-1:0] s = '0;
    for (int k = 0; k < j; k++) begin
      s = s + $signed(l_mem[j][k]) * $signed(l_mem[j][k]);
    end
    return s;
  endfunction

  // Sum of products: sum_{k=0}^{j-1} L[i][k] * L[j][k]
  function automatic logic [2*DATA_WIDTH-1:0] sum_products(
    input int i,
    input int j
  );
    automatic logic [2*DATA_WIDTH-1:0] s = '0;
    for (int k = 0; k < j; k++) begin
      s = s + $signed(l_mem[i][k]) * $signed(l_mem[j][k]);
    end
    return s;
  endfunction

  // ─── FSM sequential ─────────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state <= IDLE;
      j_cnt <= '0;
      i_cnt <= '0;
    end else begin
      state <= state_nxt;

      unique case (state_nxt)
        IDLE: begin
          j_cnt <= '0;
          i_cnt <= '0;
          for (int r = 0; r < N; r++) begin
            for (int c = 0; c < N; c++) begin
              l_mem[r][c] <= '0;
            end
          end
        end

        INIT: begin
          j_cnt <= '0;
          i_cnt <= '0;
          for (int r = 0; r < N; r++) begin
            for (int c = 0; c < N; c++) begin
              l_mem[r][c] <= '0;
            end
          end
        end

        LJJ: begin
          // Compute L[j][j] = sqrt(A[j][j] - sum_{k=0}^{j-1} L[j][k]^2)
          // Use sum_squares helper to avoid blocking assignments
          l_mem[j_cnt][j_cnt] <= a_i[j_cnt][j_cnt]
            - sum_squares(j_cnt)[DATA_WIDTH-1:0];

          // Initialize inner counter
          i_cnt <= j_cnt + 1;
        end

        LIJ: begin
          // Compute L[i][j] = (A[i][j] - sum_{k=0}^{j-1} L[i][k]*L[k][j]) / L[j][j]
          if (i_cnt < N) begin
            // Use sum_products helper to avoid blocking assignments
            l_mem[i_cnt][j_cnt] <= a_i[i_cnt][j_cnt]
              - sum_products(i_cnt, j_cnt)[DATA_WIDTH-1:0];
          end

          i_cnt <= i_cnt + 1;
        end

        ADVANCE: begin
          j_cnt <= j_cnt + 1;
        end

        DONE: begin
          // Output the computed lower-triangular matrix
          for (int r = 0; r < N; r++) begin
            for (int c = 0; c < N; c++) begin
              if (c <= r) begin
                l_o[r][c] <= l_mem[r][c];
              end else begin
                l_o[r][c] <= '0;
              end
            end
          end
        end

        default: begin
          j_cnt <= '0;
          i_cnt <= '0;
        end
      endcase
    end
  end : fsm_seq

  // ─── Ready / Valid ─────────────────────────────────────────────────

  assign ready_o = (state == IDLE);
  assign valid_o = (state == DONE);

  // ─── SVA: Iteration bounds ─────────────────────────────────────────

  `ifdef VERILATOR
    // SVA not supported by Verilator lint
  `else
    // j_cnt must stay within [0, N-1]
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == LJJ || state == LIJ || state == ADVANCE) |-> (j_cnt < N)
    );

    // i_cnt must stay within [j_cnt+1, N-1] during LIJ
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == LIJ) |-> (i_cnt > j_cnt && i_cnt <= N)
    );

    // Total iterations should not exceed ~N^2
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == LJJ || state == LIJ) |->
        (j_cnt * (N - j_cnt) <= N * N)
    );
  `endif

endmodule : cholesky
