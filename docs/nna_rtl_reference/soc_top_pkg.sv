// @id: RTL-PKG
// @satisfies: SYS-NNA-TYPES
// Package with all project-wide parameters and type definitions.
// All tier-specific constants come from here; modules import via `import soc_top_pkg::*;`.

package soc_top_pkg;

  // ─── Top-level configuration ────────────────────────────────────────────

  // Number of irreducible hardware primitives
  parameter int NNA_NUM_PRIMITIVES = 24;  // 23 + 1 (OPROD_TERNARY=24)

  // MAC tile configuration (outer-product tile dimensions)
  parameter int OPROD_TILE_M = 8;
  parameter int OPROD_TILE_K = 8;
  parameter int OPROD_TILE_N = 8;

  // Vector unit width (elements per cycle)
  parameter int VECTOR_WIDTH = 64;

  // Reduction tree width (elements)
  parameter int REDUCE_WIDTH = 64;

  // Data widths
  parameter int DATA_WIDTH  = 16;  // FP16 base precision
  parameter int ACCUM_WIDTH = 32;  // Accumulator width (widens to avoid overflow)

  // Register file width
  parameter int REG_WIDTH = 32;

  // ─── Primitive opcodes (1..22, matching nna-model/src/lib.rs) ──────────

  typedef enum logic [5:0] {
    OPROD          = 6'd1,
    REDUCE         = 6'd2,
    VECTOR         = 6'd3,
    LUT            = 6'd4,
    GRID_SAMPLE    = 6'd5,
    SCATTER_GATHER = 6'd6,
    PREFIX_SCAN    = 6'd7,
    SVD_3x3        = 6'd8,
    ISP_PIXEL      = 6'd9,
    FFT            = 6'd10,
    COST_VOLUME    = 6'd11,
    COST_FILTER    = 6'd12,
    CHOLESKY       = 6'd13,
    QP_SOLVE       = 6'd14,
    TRANSFORM_CHAIN= 6'd15,
    JACOBIAN       = 6'd16,
    FIR            = 6'd17,
    CORDIC         = 6'd18,
    DCT            = 6'd19,
    SORT           = 6'd20,
    ONLINE_SOFTMAX = 6'd21,
    VECTOR_SCAN    = 6'd22,
    FUSED_ATTENTION= 6'd23,
    OPROD_TERNARY  = 6'd24
  } primitive_e;

  // ─── Reduction operations ───────────────────────────────────────────────

  typedef enum logic [2:0] {
    REDUCE_SUM     = 3'd0,
    REDUCE_MAX     = 3'd1,
    REDUCE_MIN     = 3'd2,
    REDUCE_ARGMAX  = 3'd3,
    REDUCE_ARGMIN  = 3'd4
  } reduce_op_e;

  // ─── NNA register map ──────────────────────────────────────────────────

  // Register addresses for the sequencer register file
  // Expanded from 4-bit to 8-bit to accommodate µseq control/status/SRAM.
  typedef enum logic [7:0] {
    REG_OPCODE   = 8'd0,   // [5:0] = primitive opcode
    REG_ARG0     = 8'd1,   // argument 0 (e.g. M dimension)
    REG_ARG1     = 8'd2,   // argument 1 (e.g. K dimension)
    REG_ARG2     = 8'd3,   // argument 2 (e.g. N dimension)
    REG_ARG3     = 8'd4,   // argument 3
    REG_ARG4     = 8'd5,   // argument 4
    REG_ARG5     = 8'd6,   // argument 5
    REG_CTRL     = 8'd7,   // [0] = start, [1] = busy (read-only)
    REG_RESULT0  = 8'd8,   // result word 0
    REG_RESULT1  = 8'd9,   // result word 1
    REG_STATUS   = 8'd10,  // [0]=busy, [1]=done, [9:2]=error, [10]=bank_sel
    // µsequencer control registers (word-aligned offsets within MMIO space)
    USEQ_CTRL    = 8'h30,  // write 1 → start sequencer, write 0 → reset/ack
    USEQ_STATUS  = 8'h34,  // read {cycles, busy, done}
    USEQ_BASE    = 8'h40,  // µseq SRAM writes (0x40–0x4F = 4 words / 16 bytes)
    // DMA control registers (after USEQ SRAM region at 0x40–0x4F)
    DMA_CTRL     = 8'h50,  // write 1 → start DMA, read [0]=busy [1]=done
    DMA_SRC      = 8'h54,  // source address (L1 byte address)
    DMA_DST      = 8'h58,  // destination address (L1 byte address)
    DMA_LEN      = 8'h5C,  // transfer length (bytes)
    DMA_OPCODE   = 8'h60,  // primitive opcode
    DMA_STATUS   = 8'h64   // read [0]=busy [1]=done [2]=irq
  } reg_addr_e;

endpackage : soc_top_pkg
