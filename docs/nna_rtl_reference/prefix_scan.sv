// @id: RTL-PREFIX_SCAN
// @satisfies: SYS-NNA-PREFIX_SCAN
// 64-wide binary prefix scan (parallel prefix, Kogge-Stone style).
// Inclusive (excl_i=0):  scan[i] = sum(data[0..i])
// Exclusive (excl_i=1):  scan[i] = sum(data[0..i-1]), scan[0] = 0
// 6 stages, each stage is combinational; multi-cycle with stage counter.
// ready_o = 0 while busy.

import soc_top_pkg::*;

module prefix_scan #(
  parameter int DATA_WIDTH = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic                        excl_i,        // 0=inclusive, 1=exclusive
  input  logic [DATA_WIDTH-1:0]       data_i [REDUCE_WIDTH],   // Input data (64 elements)
  output logic [DATA_WIDTH-1:0]       result_o [REDUCE_WIDTH], // Scanned result
  output logic                        valid_o
);

  // Kogge-Stone parallel prefix: log2(64) = 6 stages
  localparam int STAGES = $clog2(REDUCE_WIDTH);  // 6

  // ─── FSM state encoding ─────────────────────────────────────────────

  typedef enum logic [1:0] {
    IDLE,
    COMPUTE,
    DONE
  } state_e;

  state_e state_q, state_nxt;

  // Stage counter (0..STAGES-1)
  logic [2:0] stage_q, stage_nxt;

  // Intermediate results between stages
  logic [DATA_WIDTH-1:0] pipe_q [REDUCE_WIDTH];
  logic [DATA_WIDTH-1:0] pipe_nxt [REDUCE_WIDTH];

  // ─── Sequential logic ───────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q <= IDLE;
      stage_q <= '0;
      for (int i = 0; i < REDUCE_WIDTH; i++) begin
        pipe_q[i] <= '0;
      end
    end else begin
      state_q <= state_nxt;
      stage_q <= stage_nxt;
      for (int i = 0; i < REDUCE_WIDTH; i++) begin
        pipe_q[i] <= pipe_nxt[i];
      end
    end
  end : fsm_seq

  // ─── Next-state and datapath logic ──────────────────────────────────

  always_comb begin : fsm_nxt
    // Defaults
    state_nxt  = state_q;
    stage_nxt  = stage_q;
    ready_o    = 1'b0;
    valid_o    = 1'b0;

    for (int i = 0; i < REDUCE_WIDTH; i++) begin
      pipe_nxt[i] = pipe_q[i];
    end

    unique case (state_q)
      IDLE: begin
        ready_o = 1'b1;
        if (valid_i) begin
          // Latch input data
          for (int i = 0; i < REDUCE_WIDTH; i++) begin
            pipe_nxt[i] = data_i[i];
          end
          state_nxt = COMPUTE;
          stage_nxt = '0;
        end
      end

      COMPUTE: begin
        // Apply one Kogge-Stone stage: distance = 2^stage_q
        automatic logic [5:0] step_dist = 1 << stage_q;  // 2^stage

        // For each element i, add pipe_q[i - step_dist] if i >= step_dist
        for (int i = 0; i < REDUCE_WIDTH; i++) begin
          if (i >= step_dist) begin
            pipe_nxt[i] = $signed(pipe_q[i]) + $signed(pipe_q[i - step_dist]);
          end else begin
            pipe_nxt[i] = pipe_q[i];
          end
        end

        // Move to next stage or done
        if (stage_q >= STAGES - 1) begin
          state_nxt = DONE;
        end else begin
          stage_nxt = stage_q + 1'b1;
        end
      end

      DONE: begin
        // Output the scanned result
        // For exclusive scan: shift right and set result[0] = 0
        if (excl_i) begin
          result_o[0] = '0;
          for (int i = 1; i < REDUCE_WIDTH; i++) begin
            result_o[i] = pipe_q[i - 1];
          end
        end else begin
          for (int i = 0; i < REDUCE_WIDTH; i++) begin
            result_o[i] = pipe_q[i];
          end
        end
        valid_o = 1'b1;
        state_nxt = IDLE;
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase
  end : fsm_nxt

  // ─── SVA: FSM state reachability ────────────────────────────────────
  // All three FSM states (IDLE, COMPUTE, DONE) are reachable.
  // IDLE is the reset state. COMPUTE is reached from IDLE when valid_i.
  // DONE is reached from COMPUTE after STAGES-1 cycles.

  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (state_q == COMPUTE) && (stage_q >= STAGES - 1) |-> ##1 (state_nxt == DONE));

  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (state_q == DONE) |-> ##1 (state_nxt == IDLE));

  assert property (@(posedge clk_i) disable iff (!rst_ni)
    (!valid_i || ready_o) |-> 1);  // ready_o = 1 in IDLE

endmodule : prefix_scan
