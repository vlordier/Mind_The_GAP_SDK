// @id: RTL-SORT
// @satisfies: SYS-NNA-SORT
// N-element bitonic sorting network (N up to 64).
// In-place bitonic network: log2(N)*(log2(N)+1)/2 comparator stages.
// Each stage: N/2 comparators in parallel.
// Combinational within each stage, staged registers between stages.
// Multi-cycle: stage_count cycles, ready_o = 0 while busy.
// Includes SVA: sorted output property (forall i: result[i] <= result[i+1])

module sort #(
  parameter int DATA_WIDTH = 16,
  parameter int N          = 16   // number of elements (power of 2, up to 64)
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       data_i [N],       // unsorted input
  output logic [DATA_WIDTH-1:0]       result_o [N],     // sorted output (ascending)
  output logic                        valid_o
);

  localparam int LOG2N     = $clog2(N);
  localparam int STAGES    = LOG2N * (LOG2N + 1) / 2;
  localparam int STAGE_BITS = $clog2(STAGES + 1);

  // ---- Stage parameter computation ---------------------------------------

  // Precomputed stride for each stage index
  function automatic int get_stride(input int stage);
    case (stage)
      0          : return 1;            // size=2
      1          : return 2;            // size=4
      2          : return 1;
      3          : return 4;            // size=8
      4          : return 2;
      5          : return 1;
      6          : return 8;            // size=16
      7          : return 4;
      8          : return 2;
      9          : return 1;
      10         : return 16;           // size=32
      11         : return 8;
      12         : return 4;
      13         : return 2;
      14         : return 1;
      15         : return 32;           // size=64
      16         : return 16;
      17         : return 8;
      18         : return 4;
      19         : return 2;
      20         : return 1;
      default    : return 1;
    endcase
  endfunction

  // Precomputed size (bitonic block size) for each stage index
  function automatic int get_size(input int stage);
    case (stage)
      0          : return 2;            // size=2
      1,2        : return 4;            // size=4
      3,4,5      : return 8;            // size=8
      6,7,8,9    : return 16;           // size=16
      10,11,12,13,14 : return 32;       // size=32
      15,16,17,18,19,20 : return 64;    // size=64
      default    : return 2;
    endcase
  endfunction

  // ---- State machine -----------------------------------------------------

  typedef enum logic [1:0] {
    SORT_IDLE,
    SORT_BUSY,
    SORT_DONE
  } sort_state_e;

  sort_state_e state_q, state_nxt;
  logic [STAGE_BITS-1:0] stage_cnt_q;  // current stage 0..STAGES-1

  // Data register holding current sort state
  logic [DATA_WIDTH-1:0] data_reg [N];
  logic [DATA_WIDTH-1:0] data_nxt [N];
  logic valid_q;

  // ---- FSM sequential ----------------------------------------------------

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q     <= SORT_IDLE;
      stage_cnt_q <= '0;
      valid_q     <= 1'b0;
      for (int i = 0; i < N; i++) begin
        data_reg[i] <= '0;
      end
    end else begin
      state_q <= state_nxt;

      if (state_q == SORT_BUSY) begin
        stage_cnt_q <= stage_cnt_q + 1'b1;
      end else begin
        stage_cnt_q <= '0;
      end

      // Capture sorted result after all stages complete
      if (state_q == SORT_DONE) begin
        valid_q <= 1'b1;
        for (int i = 0; i < N; i++) begin
          data_reg[i] <= data_nxt[i];
        end
      end else if (state_q == SORT_BUSY) begin
        // Update data register with comparator network output
        for (int i = 0; i < N; i++) begin
          data_reg[i] <= data_nxt[i];
        end
      end else if (state_q == SORT_IDLE && valid_i) begin
        // Load input data
        for (int i = 0; i < N; i++) begin
          data_reg[i] <= data_i[i];
        end
      end
    end
  end : fsm_seq

  // ---- Comparator network (combinational) --------------------------------

  always_comb begin : comparator_network
    // Get parameters for the current stage
    automatic int stride, size;
    stride = get_stride(stage_cnt_q);
    size   = get_size(stage_cnt_q);

    // Default: passthrough
    for (int i = 0; i < N; i++) begin
      data_nxt[i] = data_reg[i];
    end

    // Bitonic comparator pairs
    for (int a = 0; a < N; a += 2 * stride) begin
      automatic logic ascending;
      automatic int block_idx;
      block_idx = a / size;
      ascending = (block_idx % 2 == 0);

      for (int k = 0; k < stride; k++) begin
        automatic int idx_a = a + k;
        automatic int idx_b = a + stride + k;
        automatic logic [DATA_WIDTH-1:0] min_val, max_val;

        if (idx_b < N) begin
          // Compare and select min/max
          if ($signed(data_reg[idx_a]) > $signed(data_reg[idx_b])) begin
            min_val = data_reg[idx_b];
            max_val = data_reg[idx_a];
          end else begin
            min_val = data_reg[idx_a];
            max_val = data_reg[idx_b];
          end

          // Direction: ascending or descending
          if (ascending) begin
            data_nxt[idx_a] = min_val;
            data_nxt[idx_b] = max_val;
          end else begin
            data_nxt[idx_a] = max_val;
            data_nxt[idx_b] = min_val;
          end
        end
      end
    end
  end : comparator_network

  // ---- FSM next-state logic ----------------------------------------------

  always_comb begin : fsm_nxt
    state_nxt = state_q;
    unique case (state_q)
      SORT_IDLE: begin
        if (valid_i) begin
          state_nxt = SORT_BUSY;
        end
      end

      SORT_BUSY: begin
        if (stage_cnt_q >= STAGES - 1) begin
          state_nxt = SORT_DONE;
        end else begin
          state_nxt = SORT_BUSY;
        end
      end

      SORT_DONE: begin
        state_nxt = SORT_IDLE;
      end

      default: begin
        state_nxt = SORT_IDLE;
      end
    endcase
  end : fsm_nxt

  assign ready_o = (state_q == SORT_IDLE);
  assign valid_o = valid_q;
  assign result_o = data_reg;

  // ---- SVA assertions ---------------------------------------------------

  // valid_o asserted 1 cycle after STAGES cycles
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |-> ##(STAGES + 1) valid_o);

  // Sorted output property: forall i in 0..N-2: result[i] <= result[i+1]
  generate
    for (genvar gv = 0; gv < N - 1; gv++) begin : g_sort_check
      assert property (@(posedge clk_i) disable iff (!rst_ni)
        valid_o |-> ($signed(result_o[gv]) <= $signed(result_o[gv+1])));
    end : g_sort_check
  endgenerate

endmodule : sort
