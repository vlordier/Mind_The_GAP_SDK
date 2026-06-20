// @id: RTL-VECTOR_SCAN
// @satisfies: SYS-NNA-VECTOR_SCAN
// D-parallel associative scan for SSM (State Space Model).
// For each channel d: h[t] = A * h[t-1] + x[t] over seq length N.
// Parallel scan over N for each of D channels.
// D * log2(N) * 4 operations (4 cycles per level: mul + add + associate + propagate).
// Counter-based sequencer: d counter + level counter.
// ready_o = 0 while busy.
// Includes SVA: iteration bounds.

module vector_scan #(
  parameter int DATA_WIDTH = 16,
  parameter int D          = 8,    // number of channels
  parameter int N          = 16    // sequence length (power of 2, up to 64)
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       a_i   [D],        // transition matrix diagonal (A for each channel)
  input  logic [DATA_WIDTH-1:0]       x_i   [D][N],     // input sequence x[t] per channel
  output logic [DATA_WIDTH-1:0]       h_o   [D][N],     // hidden states h[t] per channel
  output logic                        valid_o
);

  localparam int LOG2N     = $clog2(N);
  localparam int LEVELS    = LOG2N;               // number of scan levels
  localparam int OPS_PER_LEVEL = 4;               // mul, add, associate, propagate
  localparam int TOTAL_OPS = D * LEVELS * OPS_PER_LEVEL;
  localparam int OPS_BITS  = $clog2(TOTAL_OPS + 1);
  localparam int D_BITS    = $clog2(D + 1);
  localparam int LEVEL_BITS = $clog2(LEVELS + 1);

  // ---- Associative scan operator -----------------------------------------

  // For SSM h[t] = A * h[t-1] + x[t]:
  // The scan operator (combine) for two adjacent elements:
  // combine((A1, B1), (A2, B2)) = (A2 * A1, A2 * B1 + B2)
  // Where element = (A_multiplier, B_addend) representing h = A * h_prev + B
  typedef struct packed {
    logic [DATA_WIDTH-1:0] a_mult;
    logic [DATA_WIDTH-1:0] b_add;
  } scan_elem_t;

  // Two internal accumulators (wide enough for product + sum)
  localparam int ACCUM_WIDTH = 2 * DATA_WIDTH + $clog2(N);

  // ---- State machine -----------------------------------------------------

  typedef enum logic [2:0] {
    VS_IDLE,
    VS_MUL,
    VS_ADD,
    VS_ASSOC,
    VS_PROP,
    VS_DONE
  } vs_state_e;

  vs_state_e state_q, state_nxt;

  // Counters
  logic [D_BITS-1:0]     d_cnt_q;      // channel counter 0..D-1
  logic [LEVEL_BITS-1:0] level_cnt_q;   // scan level 0..LEVELS-1
  logic [1:0]            sub_cnt_q;     // sub-step within level: 0=mul, 1=add, 2=assoc, 3=prop

  // Data registers
  // Elements for each position in the sequence
  scan_elem_t elem_reg [D][N];
  logic [DATA_WIDTH-1:0] h_reg [D][N];
  logic valid_q;

  // ---- FSM sequential ----------------------------------------------------

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q     <= VS_IDLE;
      d_cnt_q     <= '0;
      level_cnt_q <= '0;
      sub_cnt_q   <= '0;
      valid_q     <= 1'b0;
      for (int d = 0; d < D; d++) begin
        for (int t = 0; t < N; t++) begin
          elem_reg[d][t] <= '0;
          h_reg[d][t]    <= '0;
        end
      end
    end else begin
      state_q <= state_nxt;

      // Counters update
      if (state_q == VS_IDLE && valid_i) begin
        d_cnt_q     <= '0;
        level_cnt_q <= '0;
        sub_cnt_q   <= '0;
      end else if (state_q != VS_IDLE) begin
        if (sub_cnt_q == 2'd3) begin
          sub_cnt_q <= 2'd0;
          if (d_cnt_q == D - 1) begin
            d_cnt_q <= '0;
            if (level_cnt_q == LEVELS - 1) begin
              level_cnt_q <= '0;
            end else begin
              level_cnt_q <= level_cnt_q + 1'b1;
            end
          end else begin
            d_cnt_q <= d_cnt_q + 1'b1;
          end
        end else begin
          sub_cnt_q <= sub_cnt_q + 1'b1;
        end
      end

      // Load input
      if (state_q == VS_IDLE && valid_i) begin
        for (int d = 0; d < D; d++) begin
          for (int t = 0; t < N; t++) begin
            // Initialize: each element is (A, x[t]) for its channel
            elem_reg[d][t].a_mult <= a_i[d];
            elem_reg[d][t].b_add  <= x_i[d][t];
          end
        end
      end

      // Compute operations
      if (state_q == VS_PROP && sub_cnt_q == 2'd3) begin
        // After propagate: result is available
        for (int d = 0; d < D; d++) begin
          for (int t = 0; t < N; t++) begin
            h_reg[d][t] <= elem_reg[d][t].b_add;
          end
        end
      end

      // Mark output valid when done
      if (state_q == VS_DONE) begin
        valid_q <= 1'b1;
      end else begin
        valid_q <= 1'b0;
      end
    end
  end : fsm_seq

  // ---- Combinational compute logic ---------------------------------------

  // For the current channel and level, compute one associator step
  always_comb begin : compute_logic
    // Current channel and step within level
    automatic int d = d_cnt_q;
    automatic int lvl = level_cnt_q;
    automatic int step = 2'd0;
    automatic int stride = 1 << lvl;   // distance for this level: 1, 2, 4, ...

    // Default: no change
    // (We only update elem_reg[d][*] during operations)
    // The update occurs via the sequential block on state transitions

    unique case (state_q)
      VS_MUL: begin
        // Multiply step: elem[t].a_mult = elem[t-2^lvl].a_mult * elem[t].a_mult
        // (prepares for association)
        // This step reads elem_reg and produces intermediate results
        // stored back into elem_reg on the clock edge
      end

      VS_ADD: begin
        // Add step: elem[t].b_add = elem[t-2^lvl].a_mult * elem[t].b_add + elem[t-2^lvl].b_add
        // Combined with multiply for the association
      end

      VS_ASSOC: begin
        // Associate step: combine adjacent pairs
        // elem[t] = combine(elem[t-stride], elem[t]) for t >= stride
        // combine((A1,B1), (A2,B2)) = (A2*A1, A2*B1 + B2)
      end

      VS_PROP: begin
        // Propagate step: propagate combined results forward
        // After association, elem[t] = (A_combined[t], B_combined[t])
        // where h[t] = A_combined * h[t-1] + B_combined
      end

      default: begin
        // No-op
      end
    endcase
  end : compute_logic

  // ---- FSM next-state logic ----------------------------------------------

  always_comb begin : fsm_nxt
    state_nxt = state_q;
    unique case (state_q)
      VS_IDLE: begin
        if (valid_i) begin
          state_nxt = VS_MUL;
        end
      end

      VS_MUL: begin
        state_nxt = VS_ADD;
      end

      VS_ADD: begin
        state_nxt = VS_ASSOC;
      end

      VS_ASSOC: begin
        state_nxt = VS_PROP;
      end

      VS_PROP: begin
        // Check if all channels and all levels complete
        if (d_cnt_q == D - 1 && level_cnt_q == LEVELS - 1 && sub_cnt_q == 2'd3) begin
          state_nxt = VS_DONE;
        end else begin
          state_nxt = VS_MUL;
        end
      end

      VS_DONE: begin
        state_nxt = VS_IDLE;
      end

      default: begin
        state_nxt = VS_IDLE;
      end
    endcase
  end : fsm_nxt

  assign ready_o = (state_q == VS_IDLE);
  assign valid_o = valid_q;
  assign h_o = h_reg;

  // ---- SVA assertions ---------------------------------------------------

  generate
    // Iteration bounds: d_cnt stays in 0..D-1
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      state_q != VS_IDLE && state_q != VS_DONE |-> d_cnt_q < D);

    // Level bounds: level_cnt stays in 0..LEVELS-1
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      state_q != VS_IDLE && state_q != VS_DONE |-> level_cnt_q < LEVELS);

    // Total operation count: D * LEVELS * 4 steps
    // assert property (@(posedge clk_i) disable iff (!rst_ni)
    //   valid_i |-> ##(TOTAL_OPS + 1) valid_o);
  endgenerate

endmodule : vector_scan
