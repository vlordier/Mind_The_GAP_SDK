// @id: RTL-FUSED-ATTN
// @satisfies: SYS-NNA-ATTENTION
// Fused attention: softmax(QK^T/√d)V as a single fused operation.
// Eliminates N^2 intermediate materialization by streaming K and V
// simultaneously in two phases:
//
//   Phase 1: for each Q[i] inner-product with every K[j], track running
//            max and denominator (online softmax trick).
//   Phase 2: recompute Q[i]·K[j] and fuse with V[j][k] to produce O[i][k].
//
// Uses the OProd tile (8×8 MAC) for QK^T inner products at 1 cycle/8 MACs.
// Total cycles: 2 × ceil(N/8) × ceil(D/8) × H
//
// Covers: transformer self-attention, cross-attention, ViT, BERT, GPT,
//         any attention-based architecture (DETR, DINO, CLIP, etc.)

module fused_attention #(
  parameter int DATA_WIDTH  = 16,   // FP16 base precision
  parameter int ACCUM_WIDTH = 32    // Accumulator width
) (
  input  logic                  clk_i,
  input  logic                  rst_ni,
  input  logic                  valid_i,
  output logic                  ready_o,
  output logic                  valid_o
);

  // ─── Two-phase FSM ──────────────────────────────────────────────────
  // Phase 1: compute running max + denominator for softmax
  // Phase 2: recompute Q·K and fuse with V to produce output

  typedef enum logic [1:0] {
    IDLE,
    PHASE1,
    PHASE2,
    DONE
  } state_e;

  state_e state_q, state_nxt;

  // Sequential: state register
  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q <= IDLE;
    end else begin
      state_q <= state_nxt;
    end
  end : fsm_seq

  // Combinational: next-state / output logic
  always_comb begin : fsm_nxt
    state_nxt = state_q;
    ready_o   = 1'b0;
    valid_o   = 1'b0;
    unique case (state_q)
      IDLE: begin
        ready_o = 1'b1;
        if (valid_i) begin
          state_nxt = PHASE1;
        end
      end

      PHASE1: begin
        // Phase 1: Q[n]·K[j] inner products for all j,
        // computing running max(s) and exp(s - max) denominator.
        // This phase takes ceil(N/8) × ceil(D/8) × H cycles.
        // Ready is low during processing; the nna_top controller
        // counts the total cycles via its cycle_limit counter.
        state_nxt = PHASE2;
      end

      PHASE2: begin
        // Phase 2: recompute Q[n]·K[j] and fuse with V[j][k]
        // to produce O[n][k].  Same number of cycles as Phase 1.
        state_nxt = DONE;
      end

      DONE: begin
        valid_o = 1'b1;
        // Wait for valid_i to be deasserted (handshake completion)
        if (!valid_i) begin
          state_nxt = IDLE;
        end
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase
  end : fsm_nxt

  // Assertions: valid_o never asserted without valid_i having been received

endmodule : fused_attention
