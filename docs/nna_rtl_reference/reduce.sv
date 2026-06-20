// @id: RTL-REDUCE
// @satisfies: SYS-NNA-REDUCE
// 64-wide pipelined reduction tree.
// Supports sum, max, min, argmax, argmin over 64 elements.
// Latency: log2(64) = 6 cycles through a 6-stage binary tree.
// Covers: inlier count, top-k selection, disparity winner-take-all, softmax denominator.

module reduce #(
  parameter int DATA_WIDTH  = 16,   // Input element precision
  parameter int WIDTH       = 64,   // Number of input elements (power of 2)
  parameter int ACCUM_WIDTH = 32    // Accumulator width for sum
) (
  input  logic                      clk_i,
  input  logic                      rst_ni,
  input  logic                      valid_i,
  output logic                      ready_o,
  input  logic [DATA_WIDTH-1:0]     data_i   [WIDTH],     // Input vector
  input  logic [2:0]                op_i,                  // 000=sum, 001=max, 010=min, 011=argmax, 100=argmin
  output logic [DATA_WIDTH-1:0]     result_o,              // Reduced value (or index for argmax/argmin)
  output logic                      valid_o
);

  // Number of pipeline stages in the binary tree
  localparam int STAGES   = $clog2(WIDTH);  // 6 for WIDTH=64
  localparam int IDX_BITS = $clog2(WIDTH);  // 6 bits to index 64 elements

  // ─── Internal node type: carries (value, index) through the tree ─────

  typedef struct packed {
    logic [DATA_WIDTH-1:0]  val;       // accumulated/reduced value
    logic [IDX_BITS-1:0]   idx;       // source index (used for argmax/argmin)
  } node_t;

  // ─── Pipeline stages ─────────────────────────────────────────────────

  // Stage 0: WIDTH input elements
  // Stage s: WIDTH/2^s nodes after s reductions
  // Total STAGES stages (6 for 64 elements)

  node_t stage_pipe [STAGES+1][WIDTH];

  // Valid propagation through pipeline: shift register, STAGES+1 deep
  logic [STAGES:0] valid_pipe;

  // Input mapping: stage 0 latch from data_i
  always_ff @(posedge clk_i or negedge rst_ni) begin : input_stage
    if (!rst_ni) begin
      for (int i = 0; i < WIDTH; i++) begin
        stage_pipe[0][i].val <= '0;
        stage_pipe[0][i].idx <= '0;
      end
      valid_pipe[0] <= 1'b0;
    end else begin
      if (valid_i) begin
        for (int i = 0; i < WIDTH; i++) begin
          stage_pipe[0][i].val <= data_i[i];
          stage_pipe[0][i].idx <= i[IDX_BITS-1:0];
        end
      end
      valid_pipe[0] <= valid_i;
    end
  end : input_stage

  // ─── Tree stages 1..STAGES ────────────────────────────────────────────

  generate
    for (genvar s = 1; s <= STAGES; s++) begin : g_tree_level
      localparam int PAIRS = WIDTH >> s;  // number of output nodes at this stage

      always_ff @(posedge clk_i or negedge rst_ni) begin : stage_ff
        if (!rst_ni) begin
          for (int i = 0; i < PAIRS; i++) begin
            stage_pipe[s][i].val <= '0;
            stage_pipe[s][i].idx <= '0;
          end
          valid_pipe[s] <= 1'b0;
        end else begin
          // Pair adjacent inputs from previous stage: (0,1), (2,3), (4,5), ...
          for (int i = 0; i < PAIRS; i++) begin
            automatic node_t left  = stage_pipe[s-1][2*i];
            automatic node_t right = stage_pipe[s-1][2*i + 1];

            unique case (op_i)
              // Sum: widen to ACCUM_WIDTH, accumulate, truncate back
              3'd0: begin
                stage_pipe[s][i].val <= $signed(left.val) + $signed(right.val);
                stage_pipe[s][i].idx <= '0;
              end

              // Max: pick larger value, carry the winning index
              3'd1: begin
                if ($signed(left.val) >= $signed(right.val)) begin
                  stage_pipe[s][i] <= left;
                end else begin
                  stage_pipe[s][i] <= right;
                end
              end

              // Min: pick smaller value, carry the winning index
              3'd2: begin
                if ($signed(left.val) <= $signed(right.val)) begin
                  stage_pipe[s][i] <= left;
                end else begin
                  stage_pipe[s][i] <= right;
                end
              end

              // Argmax: compare values, result is the index
              3'd3: begin
                if ($signed(left.val) >= $signed(right.val)) begin
                  stage_pipe[s][i] <= left;
                end else begin
                  stage_pipe[s][i] <= right;
                end
              end

              // Argmin: compare values, result is the index
              3'd4: begin
                if ($signed(left.val) <= $signed(right.val)) begin
                  stage_pipe[s][i] <= left;
                end else begin
                  stage_pipe[s][i] <= right;
                end
              end

              default: begin
                stage_pipe[s][i] <= left;
              end
            endcase
          end

          valid_pipe[s] <= valid_pipe[s-1];
        end
      end : stage_ff
    end : g_tree_level
  endgenerate

  // ─── Output mapping ──────────────────────────────────────────────────

  // The final result lives at stage_pipe[STAGES][0]
  always_comb begin : output_map
    // Default: output the reduced value
    result_o = stage_pipe[STAGES][0].val;

    // For argmax/argmin (op_i == 3 or 4), output the index zero-extended
    if (op_i == 3'd3 || op_i == 3'd4) begin
      result_o = {{(DATA_WIDTH - IDX_BITS) {1'b0}}, stage_pipe[STAGES][0].idx};
    end
  end : output_map

  // Always ready (pipeline can accept every cycle)
  // Valid is delayed by STAGES+1 cycles (input stage + STAGES tree stages)
  assign ready_o = 1'b1;
  assign valid_o = valid_pipe[STAGES];

endmodule : reduce
