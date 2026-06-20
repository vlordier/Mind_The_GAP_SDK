// @id: RTL-NNA-DMA
// @satisfies: SYS-NNA-DMA
//
// DMA engine for the NNA accelerator.
//
// Allows primitives to read/write L1 memory directly instead of going
// through CPU MMIO.  The nna_top register file holds the DMA descriptor
// (src_addr, dst_addr, len, opcode) and issues a start pulse; this module
// executes the transfer autonomously.
//
// The DMA streams data element-by-element:
//   1. Read DATA_WIDTH bytes from L1 at src_addr
//   2. Dispatch the primitive with read data as arg0
//   3. Wait for primitive completion (dma_done_i pulse from nna_top)
//   4. Write primitive result to L1 at dst_addr
//   5. Advance src/dst by DATA_WIDTH/8 bytes
//   6. Repeat until LEN bytes transferred
//   7. Assert irq_o and deassert busy_o

module nna_dma #(
  parameter int DATA_WIDTH = 16,    // element width in bits
  parameter int ADDR_WIDTH = 32,
  parameter int LEN_WIDTH  = 16
) (
  input  logic        clk_i,
  input  logic        rst_ni,

  // ── Config (from nna_top register file) ─────────────────────────────
  input  logic        cfg_start_i,     // pulse to begin DMA transfer
  input  logic [31:0] cfg_src_i,       // L1 source byte address
  input  logic [31:0] cfg_dst_i,       // L1 destination byte address
  input  logic [31:0] cfg_len_i,       // transfer length (bytes, >= DATA_WIDTH/8)
  input  logic [5:0]  cfg_opcode_i,    // primitive opcode

  // ── L1 master read port ───────────────────────────────────────────
  output logic        rd_req_o,
  input  logic        rd_rsp_i,
  output logic [31:0] rd_addr_o,
  input  logic [31:0] rd_data_i,
  input  logic        rd_valid_i,

  // ── L1 master write port ──────────────────────────────────────────
  output logic        wr_req_o,
  input  logic        wr_rsp_i,
  output logic [31:0] wr_addr_o,
  output logic [31:0] wr_data_o,
  input  logic        wr_ready_i,

  // ── Primitive handshake (to nna_top FSM) ──────────────────────────
  output logic        dma_val_o,        // high when data ready for primitive dispatch
  output logic [5:0]  dma_opcode_o,     // opcode for dispatch
  output logic [31:0] dma_arg0_o,       // L1 read data → dispatch_arg[0]
  input  logic        dma_done_i,       // pulse: primitive completed
  input  logic [31:0] dma_result_i,     // primitive result (captured by nna_top)

  // ── Status ────────────────────────────────────────────────────────
  output logic        dma_busy_o,       // DMA is actively transferring
  output logic        dma_done_o,       // DMA finished (pulse)
  output logic        dma_irq_o         // interrupt request (high while done)
);

  // ─── Working registers (current transfer state) ────────────────────
  logic [31:0] src_cur;         // current source pointer
  logic [31:0] dst_cur;         // current destination pointer
  logic [31:0] remaining;       // bytes remaining to transfer
  logic [5:0]  opcode_latch;    // opcode latched at start
  logic [31:0] read_data_q;     // latched L1 read data
  logic [31:0] result_data_q;   // latched primitive result

  // Bytes per element (DATA_WIDTH / 8)
  localparam int BYTES_PER_ELEMENT = DATA_WIDTH / 8;

  // ─── FSM ───────────────────────────────────────────────────────────

  typedef enum logic [3:0] {
    DMA_IDLE       = 4'd0,
    DMA_READ_L1    = 4'd1,
    DMA_WAIT_L1    = 4'd2,
    DMA_WAIT_DISP  = 4'd3,
    DMA_WAIT_DONE  = 4'd4,
    DMA_WRITE_L1   = 4'd5,
    DMA_WAIT_WRITE = 4'd6,
    DMA_ADVANCE    = 4'd7,
    DMA_DONE_STATE = 4'd8
  } dma_state_e;

  dma_state_e state_q, state_nxt;

  // ─── Sequential ────────────────────────────────────────────────────
  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q       <= DMA_IDLE;
      src_cur       <= '0;
      dst_cur       <= '0;
      remaining     <= '0;
      opcode_latch  <= '0;
      read_data_q   <= '0;
      result_data_q <= '0;
    end else begin
      state_q <= state_nxt;

      // Latch config values into working registers on start pulse
      if (cfg_start_i && state_q == DMA_IDLE) begin
        src_cur      <= cfg_src_i;
        dst_cur      <= cfg_dst_i;
        remaining    <= cfg_len_i;
        opcode_latch <= cfg_opcode_i;
      end

      // Latch L1 read data when valid
      if (state_q == DMA_WAIT_L1 && rd_valid_i) begin
        read_data_q <= rd_data_i;
      end

      // Latch primitive result when done
      if (state_q == DMA_WAIT_DONE && dma_done_i) begin
        result_data_q <= dma_result_i;
      end

      // Advance pointers on state transition to ADVANCE
      if (state_nxt == DMA_ADVANCE) begin
        src_cur   <= src_cur + BYTES_PER_ELEMENT;
        dst_cur   <= dst_cur + BYTES_PER_ELEMENT;
        remaining <= remaining - BYTES_PER_ELEMENT;
      end
    end
  end : fsm_seq

  // ─── Combinational next-state and outputs ──────────────────────────
  always_comb begin : fsm_nxt
    // Default: hold current state
    state_nxt   = state_q;

    // Output defaults
    rd_req_o     = 1'b0;
    rd_addr_o    = '0;
    wr_req_o     = 1'b0;
    wr_addr_o    = '0;
    wr_data_o    = '0;
    dma_val_o    = 1'b0;
    dma_opcode_o = '0;
    dma_arg0_o   = '0;
    dma_busy_o   = 1'b0;
    dma_done_o   = 1'b0;
    dma_irq_o    = 1'b0;

    unique case (state_q)
      // ── IDLE: wait for CPU to set cfg_start_i ─────────────────
      DMA_IDLE: begin
        if (cfg_start_i) begin
          state_nxt = DMA_READ_L1;
        end
      end

      // ── READ_L1: issue read request to L1 ──────────────────────
      DMA_READ_L1: begin
        dma_busy_o  = 1'b1;
        rd_req_o    = 1'b1;
        rd_addr_o   = src_cur;
        state_nxt   = DMA_WAIT_L1;
      end

      // ── WAIT_L1: wait for L1 read response ─────────────────────
      DMA_WAIT_L1: begin
        dma_busy_o = 1'b1;
        rd_addr_o  = src_cur;
        if (rd_valid_i) begin
          state_nxt = DMA_WAIT_DISP;
        end else begin
          rd_req_o  = 1'b1;
          state_nxt = DMA_WAIT_L1;
        end
      end

      // ── WAIT_DISP: assert dma_val_o for primitive dispatch ──────
      DMA_WAIT_DISP: begin
        dma_busy_o   = 1'b1;
        dma_val_o    = 1'b1;
        dma_opcode_o = opcode_latch;
        dma_arg0_o   = read_data_q;
        state_nxt    = DMA_WAIT_DONE;
      end

      // ── WAIT_DONE: wait for primitive to complete ──────────────
      DMA_WAIT_DONE: begin
        dma_busy_o = 1'b1;
        dma_opcode_o = opcode_latch;
        dma_arg0_o   = read_data_q;
        if (dma_done_i) begin
          state_nxt = DMA_WRITE_L1;
        end
      end

      // ── WRITE_L1: issue write request to L1 ────────────────────
      DMA_WRITE_L1: begin
        dma_busy_o = 1'b1;
        wr_req_o   = 1'b1;
        wr_addr_o  = dst_cur;
        wr_data_o  = result_data_q;
        state_nxt  = DMA_WAIT_WRITE;
      end

      // ── WAIT_WRITE: wait for L1 write completion ───────────────
      DMA_WAIT_WRITE: begin
        dma_busy_o = 1'b1;
        wr_addr_o  = dst_cur;
        wr_data_o  = result_data_q;
        if (wr_ready_i) begin
          state_nxt = DMA_ADVANCE;
        end else begin
          wr_req_o   = 1'b1;
          state_nxt  = DMA_WAIT_WRITE;
        end
      end

      // ── ADVANCE: check remaining bytes, loop or finish ─────────
      DMA_ADVANCE: begin
        if (remaining == 0) begin
          state_nxt = DMA_DONE_STATE;
        end else begin
          dma_busy_o = 1'b1;
          state_nxt = DMA_READ_L1;
        end
      end

      // ── DONE_STATE: assert irq, deassert busy ──────────────────
      DMA_DONE_STATE: begin
        dma_done_o = 1'b1;
        dma_irq_o  = 1'b1;
        state_nxt  = DMA_IDLE;
      end

      default: begin
        state_nxt = DMA_IDLE;
      end
    endcase
  end : fsm_nxt

endmodule : nna_dma
