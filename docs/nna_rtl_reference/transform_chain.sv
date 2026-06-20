// @id: RTL-TRANSFORM-CHAIN
// @satisfies: SYS-NNA-TRANSFORM-CHAIN
// Rigid transform chain: N x 4x4 homogeneous matrix multiplies.
// Pipeline: one 4x4 multiply per cycle after 4-cycle bypass.
// Input: 16 x DATA_WIDTH matrix values per transform, loaded sequentially.
// Output: accumulated product T_N * ... * T_1.
// Pipeline valid propagation with SVA assertion.

module transform_chain #(
  parameter int DATA_WIDTH = 16,   // Matrix element precision
  parameter int N          = 8     // Number of transforms in chain
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,
  input  logic                          valid_i,
  output logic                          ready_o,
  // Matrix elements (4x4 = 16 values per transform, streamed)
  input  logic [DATA_WIDTH-1:0]         t_data_i,      // Transform matrix element
  input  logic                          t_valid_i,     // Element valid
  output logic                          t_ready_o,     // Element ready
  // Accumulated result: T = T_N * T_{N-1} * ... * T_1
  output logic [DATA_WIDTH-1:0]         result_o [4][4],  // Result matrix
  output logic                          valid_o
);

  // ─── Derived parameters ────────────────────────────────────────────

  localparam int MATRIX_ELEMS = 16;  // 4x4

  // ─── FSM states ──────────────────────────────────────────────────

  typedef enum logic [2:0] {
    IDLE,
    LOAD_MAT,     // Load transform matrices into memory
    COMPUTE,      // Pipeline multiply
    DONE
  } state_e;

  state_e state, state_nxt;

  // ─── Counters ─────────────────────────────────────────────────────

  // Which transform we're loading (0..N-1)
  logic [$clog2(N)-1:0]             mat_idx;
  // Element index within current transform (0..15)
  logic [$clog2(MATRIX_ELEMS)-1:0]  elem_idx;
  // Pipeline stage counter
  logic [2:0]                       pipe_stage;

  // ─── Matrix memory ────────────────────────────────────────────────

  // Storage for all N transforms
  logic [DATA_WIDTH-1:0] t_mem [N][4][4];

  // Accumulator: current product, starts as identity
  logic [DATA_WIDTH-1:0] accum [4][4];

  // Pipeline registers for 4-cycle multiply latency
  logic [DATA_WIDTH-1:0] pipe_a [4][4];   // Left operand (accum)
  logic [DATA_WIDTH-1:0] pipe_b [4][4];   // Right operand (next transform)
  logic [DATA_WIDTH-1:0] pipe_c [4][4];   // Intermediate partial sums

  // Valid propagation through pipeline
  logic pipe_valid [4];

  // ─── FSM next-state ───────────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state;
    case (state)
      IDLE: begin
        if (valid_i) begin
          state_nxt = LOAD_MAT;
        end
      end
      LOAD_MAT: begin
        if (mat_idx >= N) begin
          state_nxt = COMPUTE;
        end
      end
      COMPUTE: begin
        if (mat_idx >= N) begin
          state_nxt = DONE;
        end
      end
      DONE: begin
        state_nxt = IDLE;
      end
      default: state_nxt = IDLE;
    endcase
  end : fsm_nxt

  // ─── 4x4 Matrix multiply function ──────────────────────────────────

  function automatic logic [DATA_WIDTH-1:0] mat_elem_mul(
    input logic [DATA_WIDTH-1:0] a [4][4],
    input logic [DATA_WIDTH-1:0] b [4][4],
    input int row,
    input int col
  );
    automatic logic [2*DATA_WIDTH-1:0] sum = '0;
    for (int k = 0; k < 4; k++) begin
      sum = sum + $signed(a[row][k]) * $signed(b[k][col]);
    end
    return sum[DATA_WIDTH-1:0];
  endfunction

  // ─── FSM sequential ───────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state      <= IDLE;
      mat_idx    <= '0;
      elem_idx   <= '0;
      pipe_stage <= '0;

      // Initialize accumulator to identity matrix
      for (int r = 0; r < 4; r++) begin
        for (int c = 0; c < 4; c++) begin
          accum[r][c] <= (r == c) ? {1'b0, {DATA_WIDTH-1{1'b1}}} : '0;
          pipe_a[r][c] <= '0;
          pipe_b[r][c] <= '0;
          pipe_c[r][c] <= '0;
        end
      end

      for (int s = 0; s < 4; s++) begin
        pipe_valid[s] <= 1'b0;
      end
    end else begin
      state <= state_nxt;

      unique case (state_nxt)
        IDLE: begin
          mat_idx    <= '0;
          elem_idx   <= '0;
          pipe_stage <= '0;

          for (int r = 0; r < 4; r++) begin
            for (int c = 0; c < 4; c++) begin
              accum[r][c] <= (r == c) ? {1'b0, {DATA_WIDTH-1{1'b1}}} : '0;
            end
          end

          for (int s = 0; s < 4; s++) begin
            pipe_valid[s] <= 1'b0;
          end
        end

        LOAD_MAT: begin
          // Load transform matrix elements sequentially via t_data_i
          if (t_valid_i && mat_idx < N) begin
            automatic int row = elem_idx / 4;
            automatic int col = elem_idx % 4;
            t_mem[mat_idx][row][col] <= t_data_i;

            if (elem_idx >= MATRIX_ELEMS - 1) begin
              elem_idx <= '0;
              mat_idx  <= mat_idx + 1;
            end else begin
              elem_idx <= elem_idx + 1;
            end
          end
        end

        COMPUTE: begin
          // Pipeline: multiply accum * T_mat_idx
          // Stage 0: load operands
          // Stage 1-3: pipe through
          // Stage 4: accumulate result

          if (mat_idx < N) begin
            // Pipeline stages
            if (pipe_stage == 0) begin
              // Load operands: accum * t_mem[mat_idx]
              for (int r = 0; r < 4; r++) begin
                for (int c = 0; c < 4; c++) begin
                  pipe_a[r][c] <= accum[r][c];
                  pipe_b[r][c] <= t_mem[mat_idx][r][c];
                end
              end
              pipe_valid[0] <= 1'b1;
            end

            // Propagate through pipeline stages (bypass for 4-cycle latency)
            for (int s = 1; s < 4; s++) begin
              pipe_valid[s] <= pipe_valid[s-1];
            end

            // After pipeline latency, compute result
            if (pipe_valid[3]) begin
              // Compute 4x4 multiply result row by row over multiple cycles
              // Simplified: compute one row per cycle
              automatic int row = pipe_stage;
              if (row < 4) begin
                for (int col = 0; col < 4; col++) begin
                  accum[row][col] <= mat_elem_mul(pipe_a, pipe_b, row, col);
                end
              end
            end

            // Advance state
            if (pipe_stage >= 4) begin
              pipe_stage <= '0;
              mat_idx    <= mat_idx + 1;
            end else begin
              pipe_stage <= pipe_stage + 1;
            end
          end
        end

        DONE: begin
          // Output result
          for (int r = 0; r < 4; r++) begin
            for (int c = 0; c < 4; c++) begin
              result_o[r][c] <= accum[r][c];
            end
          end
        end

        default: begin
          mat_idx    <= '0;
          elem_idx   <= '0;
          pipe_stage <= '0;
        end
      endcase
    end
  end : fsm_seq

  // ─── Ready / Valid ─────────────────────────────────────────────────

  assign ready_o   = (state == IDLE);
  assign t_ready_o = (state == LOAD_MAT);
  assign valid_o   = (state == DONE);

  // ─── SVA: Pipeline valid_o assertion ──────────────────────────────

  `ifdef VERILATOR
    // SVA not supported by Verilator lint
  `else
    // After loading all N transforms, valid_o must eventually assert
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == COMPUTE && mat_idx >= N) |-> ##[1:10] valid_o
    );

    // Pipeline valid must propagate monotonically through stages
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      pipe_valid[0] |-> ##1 pipe_valid[1]
    );

    // Ready_o must deassert while busy
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state != IDLE) |-> !ready_o
    );
  `endif

endmodule : transform_chain
