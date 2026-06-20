// @id: RTL-USEQ
// @satisfies: SYS-NNA-USEQ
//
// µseq sequencer for the NNA accelerator.
//
// Reads µseq bytecode from a local 512-byte SRAM, decodes 32-byte ops,
// and dispatches to the primitive mux via val_o/rdy_i handshake.
// Accumulates an internal 64-bit cycle count. CPU accesses via
// a simple AXI-lite-style write-only slave port.
//
// Bytecode layout (little-endian):
//   Bytes  0-3: "MTG0" magic (0x3054474d)
//   Bytes  4-7: num_ops  (uint32, lower 16 bits used)
//   Bytes  8+:  Ops, each 32 bytes = 8 × 32-bit words:
//     Word 0:  opcode[5:0]
//     Word 1-6: arg0-arg5
//     Word 7:  reserved
//
// Register map (write-only slave):
//   Offset 0x00: Control  (write 1 → start, write 0 → reset/done-ack)
//   Offset 0x04: Status   (write only — use busy_o/done_o ports)
//   Offset 0x08: Cycles low (write only — use cycles_o port)
//   Offset 0x0C: Cycles high (write only — use cycles_o port)
//   Offset 0x40: Bytecode SRAM bytes  0–255 (4-byte aligned writes)
//   Offset 0x80: Bytecode SRAM bytes 256–511

module useq_sequencer #(
  parameter int USEQ_DEPTH = 512,   // bytecode SRAM depth in bytes
  parameter int NUM_PRIMS  = 24,    // number of primitives (0-23)
  parameter int NUM_ARGS   = 6      // args per op
) (
  input  logic        clk_i,
  input  logic        rst_ni,

  // CPU slave interface (AXI-lite style, write-only)
  input  logic        s_valid_i,
  output logic        s_ready_o,
  input  logic [31:0] s_addr_i,
  input  logic [31:0] s_wdata_i,
  input  logic        s_wstrb_i,    // write strobe

  // Primitive dispatch (to nna_top primitive mux)
  output logic        val_o,        // valid to primitive
  input  logic        rdy_i,        // ready from primitive
  output logic [5:0]  opcode_o,     // primitive opcode
  output logic [31:0] arg0_o,
  output logic [31:0] arg1_o,
  output logic [31:0] arg2_o,
  output logic [31:0] arg3_o,
  output logic [31:0] arg4_o,
  output logic [31:0] arg5_o,
  input  logic        prim_done_i,  // primitive done

  // Cycle count (total cycles the sequencer was busy across all ops)
  output logic [63:0] cycles_o,

  // Status
  output logic        busy_o,
  output logic        done_o
);

  // ─── Bytecode SRAM ─────────────────────────────────────────────────
  // 512 bytes = 128 × 32-bit words
  logic [31:0] sram [128];

  // ─── CPU write to SRAM ────────────────────────────────────────────
  // Byte addresses 0x40..0xBF map to SRAM words 0..127.
  always_ff @(posedge clk_i) begin : sram_write
    if (s_valid_i && s_ready_o && s_wstrb_i) begin
      if (s_addr_i >= 32'h40 && s_addr_i < 32'hC0) begin
        automatic int word_addr = (s_addr_i - 32'h40) >> 2;
        sram[word_addr] <= s_wdata_i;
      end
    end
  end : sram_write

  // ─── FSM state encoding ────────────────────────────────────────────
  typedef enum logic [2:0] {
    IDLE       = 3'd0,
    FETCH      = 3'd1,
    DISPATCH   = 3'd2,
    WAIT_DONE  = 3'd3,
    DONE_STATE = 3'd4
  } state_e;

  state_e state_q, state_nxt;

  // PC: byte offset into SRAM (0..511)
  logic [8:0] pc_q, pc_nxt;

  // Opcount from bytecode header
  logic [15:0] num_ops_q;

  // Header-read flag: high one cycle after header is read
  logic header_done_q;

  // Internal opcode/args registers (latched from SRAM decode)
  logic [5:0]  opcode_q;
  logic [31:0] args_q [NUM_ARGS];

  // Cycle accumulator
  logic [63:0] cycles_q, cycles_nxt;

  // ─── FSM sequential ───────────────────────────────────────────────
  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q   <= IDLE;
      pc_q      <= '0;
      num_ops_q <= '0;
      header_done_q <= 1'b0;
      opcode_q  <= '0;
      cycles_q  <= '0;
      for (int i = 0; i < NUM_ARGS; i++) begin
          args_q[i] <= '0;
        end
    end else begin
      state_q  <= state_nxt;
      pc_q     <= pc_nxt;
      cycles_q <= cycles_nxt;

      // Track header-read completion (one cycle delay for num_ops_q)
      if (state_q == FETCH && pc_q == 0) begin
        header_done_q <= 1'b1;
      end else if (state_q == IDLE) begin
        header_done_q <= 1'b0;
      end

      // Read SRAM during FETCH state
      if (state_q == FETCH) begin
        if (pc_q == 0) begin
          // Header fetch: read num_ops from bytes 4-5 (SRAM word 1, bits 15:0)
          num_ops_q <= sram[1][15:0];
        end else begin
          // Op fetch: read 8 words starting at pc_q byte offset
          automatic int op_word = pc_q >> 2;  // word-aligned byte offset
          opcode_q  <= sram[op_word][5:0];
          args_q[0] <= sram[op_word + 1];
          args_q[1] <= sram[op_word + 2];
          args_q[2] <= sram[op_word + 3];
          args_q[3] <= sram[op_word + 4];
          args_q[4] <= sram[op_word + 5];
          args_q[5] <= sram[op_word + 6];
        end
      end
    end
  end : fsm_seq

  // ─── FSM combinational ─────────────────────────────────────────────
  always_comb begin : fsm_nxt
    // Op index helper (computed from PC)
    int op_idx;
    op_idx = 0;

    // Defaults: hold state
    state_nxt  = state_q;
    pc_nxt     = pc_q;
    cycles_nxt = cycles_q;

    // Output defaults
    s_ready_o  = 1'b0;
    val_o      = 1'b0;
    opcode_o   = '0;
    arg0_o     = '0;
    arg1_o     = '0;
    arg2_o     = '0;
    arg3_o     = '0;
    arg4_o     = '0;
    arg5_o     = '0;
    busy_o     = 1'b0;
    done_o     = 1'b0;

    unique case (state_q)
      // ── IDLE: wait for CPU to write control=1 at addr 0x00 ─────────
      IDLE: begin
        s_ready_o = 1'b1;
        if (s_valid_i && s_addr_i == 32'h0 && s_wstrb_i && s_wdata_i == 1) begin
          state_nxt = FETCH;
          pc_nxt    = 0;
        end
      end

      // ── FETCH: read from SRAM, advance PC ──────────────────────────
      FETCH: begin
        busy_o = 1'b1;
        if (pc_q == 0) begin
          // Just read header. After one cycle, header_done_q is set.
          // Stay in FETCH with pc=0 until header_done_q, then advance.
          if (header_done_q) begin
            // num_ops_q now reflects the header's num_ops value
            if (num_ops_q == 0) begin
              state_nxt = DONE_STATE;
            end else begin
              pc_nxt    = 8;
              state_nxt = FETCH;
            end
          end else begin
            // First cycle of header read — stay
            state_nxt = FETCH;
          end
        end else begin
          // Just read the op at pc_q. Proceed to DISPATCH.
          state_nxt = DISPATCH;
        end
      end

      // ── DISPATCH: assert val_o with opcode/args, wait for rdy_i ───
      DISPATCH: begin
        busy_o   = 1'b1;
        val_o    = 1'b1;
        opcode_o = opcode_q;
        arg0_o   = args_q[0];
        arg1_o   = args_q[1];
        arg2_o   = args_q[2];
        arg3_o   = args_q[3];
        arg4_o   = args_q[4];
        arg5_o   = args_q[5];

        if (rdy_i) begin
          state_nxt = WAIT_DONE;
        end
      end

      // ── WAIT_DONE: wait for prim_done_i, keep args stable ─────────
      WAIT_DONE: begin
        busy_o   = 1'b1;
        // Keep args visible for nna_top (same as DISPATCH)
        opcode_o = opcode_q;
        arg0_o   = args_q[0];
        arg1_o   = args_q[1];
        arg2_o   = args_q[2];
        arg3_o   = args_q[3];
        arg4_o   = args_q[4];
        arg5_o   = args_q[5];
        if (prim_done_i) begin
          // Accumulate cycle count (one increment per primitive completion)
          cycles_nxt = cycles_q + 1;

          // Compute op_index = (pc_q - 8) / 32
          op_idx = (pc_q - 8) >> 5;

          if (op_idx + 1 >= num_ops_q) begin
            // All ops done
            state_nxt = DONE_STATE;
          end else begin
            // Advance to next op (32 bytes per op)
            pc_nxt    = pc_q + 32;
            state_nxt = FETCH;
          end
        end
      end

      // ── DONE_STATE: assert done_o, wait for CPU acknowledge ────────
      DONE_STATE: begin
        done_o    = 1'b1;
        s_ready_o = 1'b1;
        // CPU writes control=0 at addr 0x00 to acknowledge
        if (s_valid_i && s_addr_i == 32'h0 && s_wstrb_i && s_wdata_i == 0) begin
          state_nxt  = IDLE;
          cycles_nxt = 0;
        end
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase
  end : fsm_nxt

  // ─── Cycle count output ───────────────────────────────────────────
  assign cycles_o = cycles_q;

endmodule : useq_sequencer
