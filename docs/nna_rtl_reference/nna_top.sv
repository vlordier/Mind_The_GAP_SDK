// @id: RTL-NNA-TOP
// @satisfies: SYS-NNA
// Top-level NNA controller: decodes opcodes from the register interface
// and dispatches to the appropriate primitive.  Supports two dispatch
// modes: MMIO (CPU writes opcode + args + start) and µseq (useq_sequencer
// reads bytecode from internal SRAM and dispatches ops autonomously).
// In µseq mode the FSM enters USEQ_WAIT, routing sequencer outputs to the
// same primitive mux as the MMIO path via a dispatch_opcode/args mux.
// Currently instantiates oprod and reduce primitives; additional primitives
// are wired in as they are implemented.
//
// Register interface (wishbone-like, single-cycle):
//   reg_addr_i  [7:0]  -- register address (see reg_addr_e)
//   reg_wdata_i [31:0] -- write data
//   reg_we_i           -- write enable
//   reg_rdata_o [31:0] -- read data
//   reg_valid_i        -- strobe signal
//   reg_ready_o        -- response ready

import soc_top_pkg::*;

module nna_top (
  input  logic        clk_i,
  input  logic        rst_ni,

  // ---- Register interface ---------------------------------------------
  // Expanded from [3:0] to [7:0] to accommodate µseq control/status/SRAM registers.
  input  logic [7:0]  reg_addr_i,
  input  logic [31:0] reg_wdata_i,
  input  logic        reg_we_i,
  input  logic        reg_valid_i,
  output logic [31:0] reg_rdata_o,
  output logic        reg_ready_o,

  // ---- L1 memory interface (DMA) --------------------------------------
  output logic        l1_rd_req_o,
  input  logic        l1_rd_rsp_i,
  output logic [31:0] l1_rd_addr_o,
  input  logic [31:0] l1_rd_data_i,
  input  logic        l1_rd_valid_i,
  output logic        l1_wr_req_o,
  input  logic        l1_wr_rsp_i,
  output logic [31:0] l1_wr_addr_o,
  output logic [31:0] l1_wr_data_o,
  input  logic        l1_wr_ready_i,

  // ---- Primitive dispatch ---------------------------------------------
  output logic        busy_o,
  output logic        done_o,
  output logic [7:0]  error_o
);

  // ---- Register file --------------------------------------------------

  logic [5:0]  opcode_reg;
  logic [31:0] arg_reg [6];
  logic        start_reg;
  logic        busy_q;
  // Dual-banked result registers: CPU reads the active (complete) bank
  // while the accelerator writes to the inactive bank, eliminating
  // read-after-write stalls between primitives.
  logic [31:0] result_bank_a_q, result_bank_b_q;
  logic        bank_sel_q;  // 0 = accelerator writes to bank A (CPU reads bank B)

  // Combinational result value: computed by result_capture_comb, captured by
  // fsm_seq into the inactive bank on WAIT_DONE.
  logic [31:0] result_nxt;

  // ---- µsequencer signals -----------------------------------------------

  // @id: RTL-NNA-USEQ-SIGS
  // @satisfies: SYS-NNA-USEQ

  // Sequencer control: set by USEQ_CTRL write, cleared by sequencer done
  logic        useq_start_q;

  // Dispatch mux select: when high, the FSM uses sequencer outputs instead of
  // the MMIO register file for primitive selection.
  logic        useq_running;

  // Sequencer output bus (combinational from sequencer instance)
  logic [5:0]  useq_opcode;
  logic [31:0] useq_arg0, useq_arg1, useq_arg2;
  logic [31:0] useq_arg3, useq_arg4, useq_arg5;
  logic        useq_val;
  logic        useq_rdy;     // → sequencer.rdy_i
  logic        useq_done;
  logic        useq_busy;
  logic [63:0] useq_cycles;

  // Registered prim_done fed to the sequencer (breaks combinational loop)
  logic        prim_done_from_seq_q;

  // USEQ SRAM bridge: converted from register-interface write pulses
  // to the sequencer's byte-addressable slave port.
  logic        useq_s_valid, useq_s_ready;
  logic [31:0] useq_s_addr, useq_s_wdata;
  logic [3:0]  useq_s_wstrb;

  // Dispatched opcode/args mux: useq_running ? useq_opcode/useq_arg : opcode_reg/arg_reg
  logic [5:0]  dispatch_opcode;
  logic [31:0] dispatch_arg [6];

  // Capture sequencer cycle count on completion
  logic [63:0] useq_cycles_q;

  // ---- DMA signals -----------------------------------------------------

  // @id: RTL-NNA-DMA-SIGS
  // @satisfies: SYS-NNA-DMA

  // DMA registers: written by CPU config, used by DMA engine
  logic        dma_ctrl_q;       // write 1 = start DMA
  logic [31:0] dma_src_q;        // source address
  logic [31:0] dma_dst_q;        // destination address
  logic [31:0] dma_len_q;        // transfer length (bytes)
  logic [5:0]  dma_opcode_q;     // primitive opcode

  // DMA engine signals
  logic        dma_busy;         // DMA is active (drives dispatch mux)
  logic        dma_done;         // DMA completed all transfers
  logic        dma_irq;          // DMA interrupt request
  logic        dma_val;          // DMA requests primitive dispatch
  logic [5:0]  dma_opcode;       // DMA's current opcode
  logic [31:0] dma_arg0;         // DMA's current arg0 (L1 read data)

  // nna_top → DMA handshake: pulsed when primitive completes
  logic        dma_done_to_dma_q;
  // Result data for the DMA to write back to L1
  logic [31:0] dma_result_to_dma;
  // DMA start pulse (one cycle, from reg_write ctrl=1)
  logic        dma_start_q;

  // Register write
  always_ff @(posedge clk_i or negedge rst_ni) begin : reg_write
    if (!rst_ni) begin
      opcode_reg <= '0;
      for (int i = 0; i < 6; i++) begin
        arg_reg[i] <= '0;
      end
      start_reg   <= 1'b0;
      useq_start_q <= 1'b0;
      dma_start_q  <= 1'b0;
    end else if (reg_valid_i && reg_we_i) begin
      unique case (reg_addr_i)
        REG_OPCODE: opcode_reg <= reg_wdata_i[5:0];
        REG_ARG0:   arg_reg[0] <= reg_wdata_i;
        REG_ARG1:   arg_reg[1] <= reg_wdata_i;
        REG_ARG2:   arg_reg[2] <= reg_wdata_i;
        REG_ARG3:   arg_reg[3] <= reg_wdata_i;
        REG_ARG4:   arg_reg[4] <= reg_wdata_i;
        REG_ARG5:   arg_reg[5] <= reg_wdata_i;
        REG_CTRL:   start_reg  <= reg_wdata_i[0];
        // @id: RTL-NNA-USEQ-REG
        // @satisfies: SYS-NNA-USEQ
        USEQ_CTRL:  useq_start_q <= reg_wdata_i[0];
        // @id: RTL-NNA-DMA-REG
        // @satisfies: SYS-NNA-DMA
        DMA_CTRL:   dma_start_q  <= reg_wdata_i[0];
        DMA_SRC:    dma_src_q    <= reg_wdata_i;
        DMA_DST:    dma_dst_q    <= reg_wdata_i;
        DMA_LEN:    dma_len_q    <= reg_wdata_i;
        DMA_OPCODE: dma_opcode_q <= reg_wdata_i[5:0];
        // USEQ_BASE writes are routed to the sequencer SRAM bridge below
        default:    /* no-op */;
      endcase
    end else begin
      // Clear start signals after one cycle (edge-triggered)
      start_reg   <= 1'b0;
      useq_start_q <= 1'b0;
      dma_start_q  <= 1'b0;
    end
  end : reg_write

  // Register read (combinational)
  always_comb begin : reg_read
    unique case (reg_addr_i)
      REG_OPCODE:   reg_rdata_o = {26'b0, opcode_reg};
      REG_ARG0:     reg_rdata_o = arg_reg[0];
      REG_ARG1:     reg_rdata_o = arg_reg[1];
      REG_ARG2:     reg_rdata_o = arg_reg[2];
      REG_ARG3:     reg_rdata_o = arg_reg[3];
      REG_ARG4:     reg_rdata_o = arg_reg[4];
      REG_ARG5:     reg_rdata_o = arg_reg[5];
      REG_CTRL:     reg_rdata_o = {30'b0, busy_q, start_reg};
      REG_RESULT0:  reg_rdata_o = bank_sel_q ? result_bank_a_q : result_bank_b_q;
      REG_RESULT1:  reg_rdata_o = '0;  // reserved — single result word for now
      REG_STATUS:   reg_rdata_o = {21'b0, bank_sel_q, error_o, done_o, busy_q};
                     // bit 10: bank_sel_q (0 = CPU reads bank B, 1 = CPU reads bank A)
                     // bit  1: done_o, bit 0: busy_q
      // @id: RTL-NNA-USEQ-REG
      // @satisfies: SYS-NNA-USEQ
      USEQ_STATUS:  reg_rdata_o = {30'b0, useq_done, useq_busy};
      USEQ_STATUS + 8'd2: reg_rdata_o = useq_cycles_q[63:32];
      USEQ_STATUS + 8'd3: reg_rdata_o = useq_cycles_q[31:0];
      // DMA register reads
      DMA_CTRL:     reg_rdata_o = {31'b0, dma_ctrl_q};
      DMA_SRC:      reg_rdata_o = dma_src_q;
      DMA_DST:      reg_rdata_o = dma_dst_q;
      DMA_LEN:      reg_rdata_o = dma_len_q;
      DMA_OPCODE:   reg_rdata_o = {26'b0, dma_opcode_q};
      DMA_STATUS:   reg_rdata_o = {29'b0, dma_irq, dma_done, dma_busy};
      default:      reg_rdata_o = '0;
    endcase
  end : reg_read

  assign reg_ready_o = 1'b1;  // single-cycle register access
  assign busy_o      = busy_q;

  // @id: RTL-NNA-DMA-DISPATCH-MUX
  // @satisfies: SYS-NNA-DMA
  // Dispatch mux: three sources — DMA (highest priority), USEQ, MMIO.
  // When dma_busy is high (DMA engine active), the DMA's opcode and arg0
  // (L1 read data) drive the primitive mux.  When useq_running is high
  // (µseq sequencer active), sequencer outputs drive it.  Otherwise the
  // MMIO register file is used.  This allows the existing DISPATCH/WAIT_DONE
  // state logic to operate on all three sources without code duplication.
  always_comb begin : dispatch_mux
    if (dma_busy) begin
      dispatch_opcode = dma_opcode;
      dispatch_arg[0] = dma_arg0;
      dispatch_arg[1] = '0;
      dispatch_arg[2] = '0;
      dispatch_arg[3] = '0;
      dispatch_arg[4] = '0;
      dispatch_arg[5] = '0;
    end else if (useq_running) begin
      dispatch_opcode = useq_opcode;
      dispatch_arg[0] = useq_arg0;
      dispatch_arg[1] = useq_arg1;
      dispatch_arg[2] = useq_arg2;
      dispatch_arg[3] = useq_arg3;
      dispatch_arg[4] = useq_arg4;
      dispatch_arg[5] = useq_arg5;
    end else begin
      dispatch_opcode = opcode_reg;
      for (int i = 0; i < 6; i++) begin
        dispatch_arg[i] = arg_reg[i];
      end
    end
  end : dispatch_mux

  // ---- Primitive dispatcher FSM ---------------------------------------

  typedef enum logic [2:0] {
    IDLE,
    DISPATCH,
    WAIT_DONE,
    WRITE_RESULT,
    USEQ_WAIT,        // µseq sequencer mode: idle-loop until useq_done
    DMA_WAIT          // DMA engine mode: idle-loop until dma_done
  } state_e;

  state_e state_q, state_nxt;

  // Primitive handshake signals (all 23 primitives + ternary)
  logic        oprod_valid, oprod_ready;       logic [31:0] oprod_result [8][8];
  logic        reduce_valid, reduce_ready;     logic [15:0] reduce_result;
  logic        vector_valid, vector_ready;     logic [15:0] vector_result [64];
  logic        lut_valid, lut_ready;           logic [15:0] lut_result;
  logic        grid_sample_valid, grid_sample_ready;
  logic        scatter_gather_valid, scatter_gather_ready;
  logic        prefix_scan_valid, prefix_scan_ready;
  logic        svd_3x3_valid, svd_3x3_ready;
  logic        isp_pixel_valid, isp_pixel_ready;
  logic        fft_valid, fft_ready;
  logic        cost_volume_valid, cost_volume_ready;
  logic        cost_filter_valid, cost_filter_ready;
  logic        cholesky_valid, cholesky_ready;
  logic        qp_solve_valid, qp_solve_ready;
  logic        transform_chain_valid, transform_chain_ready;
  logic        jacobian_valid, jacobian_ready;
  logic        fir_valid, fir_ready;
  logic        cordic_valid, cordic_ready;
  logic        dct_valid, dct_ready;
  logic        sort_valid, sort_ready;
  logic        online_softmax_valid, online_softmax_ready;
  logic        vector_scan_valid, vector_scan_ready;
  logic        fused_attention_valid, fused_attention_ready;
  logic [2:0]  reduce_op;

  // Argument registers decoded for primitives
  logic [31:0] arg_a, arg_b, arg_c;

  // Counters for multi-cycle operations (cycle-accurate stall loops)
  logic [31:0] cycle_cnt;
  logic [31:0] cycle_limit_q;  // registered from IDLE computation
  logic        cycle_done;
  logic [7:0]  error_nxt;
  logic [31:0] cycle_limit_nxt;

  // FSM sequential: state, busy, done, cycle counter, result capture, error,
// µseq control flags
  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state_q      <= IDLE;
      done_o       <= 1'b0;
      error_o      <= '0;
      cycle_cnt    <= '0;
      cycle_limit_q <= '0;
      result_bank_a_q <= '0;
      result_bank_b_q <= '0;
      bank_sel_q      <= 1'b0;
      useq_running <= 1'b0;
      prim_done_from_seq_q <= 1'b0;
      useq_cycles_q <= '0;
      dma_done_to_dma_q <= 1'b0;
    end else begin
      state_q <= state_nxt;

      // Sticky done_o: set when entering WRITE_RESULT, cleared by next start
      if (state_q == WRITE_RESULT) begin
        done_o <= 1'b1;
      end else if ((start_reg && state_q == IDLE) ||
                   (useq_start_q && state_q == IDLE) ||
                   (dma_start_q && state_q == IDLE)) begin
        done_o <= 1'b0;
      end

      // Sticky error_o: cleared by any start (MMIO, USEQ, or DMA)
      if ((state_q == IDLE && start_reg) ||
          (state_q == IDLE && useq_start_q) ||
          (state_q == IDLE && dma_start_q)) begin
        error_o <= '0;
      end else if (state_nxt == WRITE_RESULT) begin
        // Capture error from combinational dispatch logic
        if (error_nxt != 0) begin
          error_o <= error_nxt;
        end
      end

      // Cycle counter increments only in DISPATCH state
      if (state_q == DISPATCH) begin
        cycle_cnt <= cycle_cnt + 1'b1;
      end else begin
        cycle_cnt <= '0;
      end

      // Latch cycle limit on IDLE→DISPATCH, IDLE→USEQ_WAIT,
      // IDLE→DMA_WAIT, or DMA_WAIT→DISPATCH transitions
      if ((state_q == IDLE && (state_nxt == DISPATCH || state_nxt == USEQ_WAIT || state_nxt == DMA_WAIT)) ||
          (state_q == DMA_WAIT && state_nxt == DISPATCH)) begin
        cycle_limit_q <= cycle_limit_nxt;
      end

      // @id: RTL-NNA-USEQ-FSM
      // @satisfies: SYS-NNA-USEQ
      // useq_running: set when IDLE transitions to USEQ_WAIT, cleared on
      // completion.  useq_start_q is a single-cycle pulse (from reg_write)
      // and does not need clearing here.
      if (state_q == IDLE && state_nxt == USEQ_WAIT) begin
        useq_running <= 1'b1;
      end else if (state_q == USEQ_WAIT && useq_done) begin
        useq_running <= 1'b0;
      end

      // Registered prim_done_from_seq: feeds the sequencer's prim_done_i.
      // Asserted one cycle after WAIT_DONE enters for both MMIO and USEQ modes.
      prim_done_from_seq_q <= (state_q == WAIT_DONE);

      // @id: RTL-NNA-DMA-FSM
      // @satisfies: SYS-NNA-DMA
      // dma_done_to_dma_q: asserted when WAIT_DONE is entered in DMA mode,
      // telling the DMA engine the primitive completed and result is valid.
      // Registered to avoid combinational loop with the DMA FSM.
      dma_done_to_dma_q <= prim_done_from_seq_q && dma_busy;

      // Capture sequencer cycle count when the sequencer finishes
      if (useq_done) begin
        useq_cycles_q <= useq_cycles;
      end

      // Capture result from the primitive when done (dual-banked)
      // WAIT_DONE is a single-cycle state entered after DISPATCH completes.
      // Write result_nxt (computed by result_capture_comb) to the bank
      // indicated by current bank_sel_q, then toggle so the CPU sees the
      // new result on the next cycle — zero bubble between primitives.
      // In DMA mode, also capture result_nxt into dma_result_to_dma.
      if (state_q == WAIT_DONE) begin
        if (dma_busy) begin
          dma_result_to_dma <= result_nxt;
        end
        if (!bank_sel_q) begin
          result_bank_b_q <= result_nxt;
        end else begin
          result_bank_a_q <= result_nxt;
        end
        bank_sel_q <= ~bank_sel_q;
      end
    end
  end : fsm_seq

  // Cycle limit computation (combinational, latched on dispatch transitions)
  always_comb begin : cycle_limit_comb
    cycle_limit_nxt = 1;  // default: 1 cycle
    if ((state_q == IDLE && start_reg) ||
        (state_q == IDLE && useq_start_q) ||
        (state_q == IDLE && dma_start_q) ||
        (state_q == DMA_WAIT && dma_val)) begin
      unique case (dispatch_opcode)
        OPROD:          cycle_limit_nxt = 1;
        OPROD_TERNARY:  cycle_limit_nxt = 1;
        REDUCE:         cycle_limit_nxt = $clog2(dispatch_arg[3]);
        VECTOR:         cycle_limit_nxt = (dispatch_arg[0] + 63) / 64;
        LUT:            cycle_limit_nxt = dispatch_arg[0];
        GRID_SAMPLE:    cycle_limit_nxt = dispatch_arg[0];
        SCATTER_GATHER: cycle_limit_nxt = dispatch_arg[0];
        PREFIX_SCAN:    cycle_limit_nxt = 2 * $clog2(dispatch_arg[0]);
        SVD_3x3:        cycle_limit_nxt = 100;
        ISP_PIXEL:      cycle_limit_nxt = dispatch_arg[0];
        FFT:            cycle_limit_nxt = dispatch_arg[0] * $clog2(dispatch_arg[0]);
        COST_VOLUME:    cycle_limit_nxt = dispatch_arg[0] * dispatch_arg[1] * ((dispatch_arg[2] + 15) / 16);
        COST_FILTER:    cycle_limit_nxt = dispatch_arg[1] * dispatch_arg[2] * dispatch_arg[3];
        CHOLESKY:       cycle_limit_nxt = dispatch_arg[0] * dispatch_arg[0] * dispatch_arg[0] / 30 + 1;
        QP_SOLVE:       cycle_limit_nxt = dispatch_arg[2]
                          * (dispatch_arg[0] * dispatch_arg[1] * 10
                          + dispatch_arg[0] * dispatch_arg[0] * dispatch_arg[0] / 30) + 1;
        TRANSFORM_CHAIN: cycle_limit_nxt = dispatch_arg[0] + 4;
        JACOBIAN:       cycle_limit_nxt = dispatch_arg[0] * 10;
        FIR:            cycle_limit_nxt = dispatch_arg[0] * ((dispatch_arg[1] + 63) / 64);
        CORDIC:         cycle_limit_nxt = dispatch_arg[0] + 24;
        DCT:            cycle_limit_nxt = dispatch_arg[0] * $clog2(dispatch_arg[0]) / 2;
        SORT:           cycle_limit_nxt = $clog2(dispatch_arg[0]) * ($clog2(dispatch_arg[0]) + 1) / 2;
        ONLINE_SOFTMAX: cycle_limit_nxt = 2 * dispatch_arg[0] + 1;
        VECTOR_SCAN:    cycle_limit_nxt = dispatch_arg[0] * $clog2(dispatch_arg[1]) * 4;
        FUSED_ATTENTION: cycle_limit_nxt = 2 * ((dispatch_arg[0] + 7) / 8)
                                          * ((dispatch_arg[1] + 7) / 8)
                                          * dispatch_arg[2];
        default:        cycle_limit_nxt = 1;
      endcase
    end
  end

  // FSM next-state and output logic (combinational)
  always_comb begin : fsm_nxt
    // Defaults
    state_nxt     = state_q;
    oprod_valid   = 1'b0;
    reduce_valid  = 1'b0;
    vector_valid  = 1'b0;
    lut_valid     = 1'b0;
    grid_sample_valid   = 1'b0;
    scatter_gather_valid = 1'b0;
    prefix_scan_valid   = 1'b0;
    svd_3x3_valid = 1'b0;
    isp_pixel_valid     = 1'b0;
    fft_valid     = 1'b0;
    cost_volume_valid   = 1'b0;
    cost_filter_valid   = 1'b0;
    cholesky_valid      = 1'b0;
    qp_solve_valid      = 1'b0;
    transform_chain_valid = 1'b0;
    jacobian_valid      = 1'b0;
    fir_valid     = 1'b0;
    cordic_valid  = 1'b0;
    dct_valid     = 1'b0;
    sort_valid    = 1'b0;
    online_softmax_valid = 1'b0;
    vector_scan_valid   = 1'b0;
    fused_attention_valid = 1'b0;
    useq_rdy      = 1'b0;
    cycle_done    = 1'b0;
    error_nxt     = '0;
    busy_q        = 1'b0;

    // Decode argument registers into primitive parameters
    arg_a = dispatch_arg[0];
    arg_b = dispatch_arg[1];
    arg_c = dispatch_arg[2];
    reduce_op = dispatch_arg[3][2:0];

    unique case (state_q)
      IDLE: begin
        busy_q = 1'b0;
        if (dma_start_q) begin
          // DMA engine mode has priority
          busy_q = 1'b1;
          state_nxt = DMA_WAIT;
        end else if (useq_start_q) begin
          // µseq sequencer mode
          busy_q = 1'b1;
          state_nxt = USEQ_WAIT;
        end else if (start_reg) begin
          busy_q = 1'b1;
          state_nxt = DISPATCH;
          // Compute cycle limit (handled by cycle_limit_comb + latch)
        end
      end

      DISPATCH: begin
        busy_q = 1'b1;
        // Assert valid to the selected primitive
        // dispatch_opcode mux: MMIO (opcode_reg) or USEQ (useq_opcode)
        unique case (dispatch_opcode)
          OPROD, OPROD_TERNARY: begin
            oprod_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          REDUCE: begin
            reduce_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          VECTOR: begin
            vector_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          LUT: begin
            lut_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          GRID_SAMPLE: begin
            grid_sample_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          SCATTER_GATHER: begin
            scatter_gather_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          PREFIX_SCAN: begin
            prefix_scan_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          SVD_3x3: begin
            svd_3x3_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          ISP_PIXEL: begin
            isp_pixel_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          FFT: begin
            fft_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          COST_VOLUME: begin
            cost_volume_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          COST_FILTER: begin
            cost_filter_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          CHOLESKY: begin
            cholesky_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          QP_SOLVE: begin
            qp_solve_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          TRANSFORM_CHAIN: begin
            transform_chain_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          JACOBIAN: begin
            jacobian_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          FIR: begin
            fir_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          CORDIC: begin
            cordic_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          DCT: begin
            dct_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          SORT: begin
            sort_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          ONLINE_SOFTMAX: begin
            online_softmax_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          VECTOR_SCAN: begin
            vector_scan_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          FUSED_ATTENTION: begin
            fused_attention_valid = 1'b1;
            if (cycle_cnt >= cycle_limit_q - 1) begin
              cycle_done = 1'b1;
            end else begin
              state_nxt = DISPATCH;
            end
          end
          default: begin
            // Unknown opcode: skip directly
            error_nxt = 8'd1;  // unknown opcode
            cycle_done = 1'b1;
          end
        endcase

        if (cycle_done) begin
          state_nxt = WAIT_DONE;
        end
      end

      // @id: RTL-NNA-USEQ-FSM
      // @satisfies: SYS-NNA-USEQ
      USEQ_WAIT: begin
        busy_q = 1'b1;
        // When the sequencer has an op ready, dispatch to the primitive.
        // The sequencer holds val_o, opcode_o, args stable while waiting.
        if (useq_val) begin
          useq_rdy = 1'b1;  // always ready to accept the sequencer's request
          // Dispatch to the selected primitive based on useq_opcode
          unique case (useq_opcode)
            OPROD, OPROD_TERNARY: begin
              oprod_valid = 1'b1;
            end
            REDUCE: begin
              reduce_valid = 1'b1;
            end
            VECTOR: begin
              vector_valid = 1'b1;
            end
            LUT: begin
              lut_valid = 1'b1;
            end
            GRID_SAMPLE: begin
              grid_sample_valid = 1'b1;
            end
            SCATTER_GATHER: begin
              scatter_gather_valid = 1'b1;
            end
            PREFIX_SCAN: begin
              prefix_scan_valid = 1'b1;
            end
            SVD_3x3: begin
              svd_3x3_valid = 1'b1;
            end
            ISP_PIXEL: begin
              isp_pixel_valid = 1'b1;
            end
            FFT: begin
              fft_valid = 1'b1;
            end
            COST_VOLUME: begin
              cost_volume_valid = 1'b1;
            end
            COST_FILTER: begin
              cost_filter_valid = 1'b1;
            end
            CHOLESKY: begin
              cholesky_valid = 1'b1;
            end
            QP_SOLVE: begin
              qp_solve_valid = 1'b1;
            end
            TRANSFORM_CHAIN: begin
              transform_chain_valid = 1'b1;
            end
            JACOBIAN: begin
              jacobian_valid = 1'b1;
            end
            FIR: begin
              fir_valid = 1'b1;
            end
            CORDIC: begin
              cordic_valid = 1'b1;
            end
            DCT: begin
              dct_valid = 1'b1;
            end
            SORT: begin
              sort_valid = 1'b1;
            end
            ONLINE_SOFTMAX: begin
              online_softmax_valid = 1'b1;
            end
            VECTOR_SCAN: begin
              vector_scan_valid = 1'b1;
            end
            FUSED_ATTENTION: begin
              fused_attention_valid = 1'b1;
            end
            default: begin
              // Unknown opcode from sequencer: skip
            end
          endcase
        end

        // The primitive executes for cycle_limit_q cycles, then WAIT_DONE
        // captures the result.  Go to DISPATCH when the sequencer asserts val_o
        // to start the cycle-counted dispatch.
        if (useq_val && useq_done) begin
          // Sequencer finished while asserting val for the last op —
          // dispatch that last op, then exit.
          state_nxt = DISPATCH;
        end else if (useq_done) begin
          // Sequencer finished between ops — exit.
          state_nxt = WRITE_RESULT;
        end else if (useq_val) begin
          // Dispatch this op through the standard pipeline
          state_nxt = DISPATCH;
        end
      end

      // @id: RTL-NNA-DMA-FSM
      // @satisfies: SYS-NNA-DMA
      DMA_WAIT: begin
        busy_q = 1'b1;
        // When the DMA engine has data ready, dispatch to the primitive.
        // The DMA engine holds dma_val high until the primitive accepts.
        if (dma_val) begin
          // Dispatch to the selected primitive based on dma_opcode
          unique case (dma_opcode)
            OPROD, OPROD_TERNARY: begin
              oprod_valid = 1'b1;
            end
            REDUCE: begin
              reduce_valid = 1'b1;
            end
            VECTOR: begin
              vector_valid = 1'b1;
            end
            LUT: begin
              lut_valid = 1'b1;
            end
            GRID_SAMPLE: begin
              grid_sample_valid = 1'b1;
            end
            SCATTER_GATHER: begin
              scatter_gather_valid = 1'b1;
            end
            PREFIX_SCAN: begin
              prefix_scan_valid = 1'b1;
            end
            SVD_3x3: begin
              svd_3x3_valid = 1'b1;
            end
            ISP_PIXEL: begin
              isp_pixel_valid = 1'b1;
            end
            FFT: begin
              fft_valid = 1'b1;
            end
            COST_VOLUME: begin
              cost_volume_valid = 1'b1;
            end
            COST_FILTER: begin
              cost_filter_valid = 1'b1;
            end
            CHOLESKY: begin
              cholesky_valid = 1'b1;
            end
            QP_SOLVE: begin
              qp_solve_valid = 1'b1;
            end
            TRANSFORM_CHAIN: begin
              transform_chain_valid = 1'b1;
            end
            JACOBIAN: begin
              jacobian_valid = 1'b1;
            end
            FIR: begin
              fir_valid = 1'b1;
            end
            CORDIC: begin
              cordic_valid = 1'b1;
            end
            DCT: begin
              dct_valid = 1'b1;
            end
            SORT: begin
              sort_valid = 1'b1;
            end
            ONLINE_SOFTMAX: begin
              online_softmax_valid = 1'b1;
            end
            VECTOR_SCAN: begin
              vector_scan_valid = 1'b1;
            end
            FUSED_ATTENTION: begin
              fused_attention_valid = 1'b1;
            end
            default: begin
              // Unknown opcode from DMA: skip
            end
          endcase
        end

        // If DMA finished, exit to WRITE_RESULT
        if (!dma_busy) begin
          state_nxt = WRITE_RESULT;
        end else if (dma_val) begin
          // Dispatch this op through the standard pipeline
          state_nxt = DISPATCH;
        end
      end

      WAIT_DONE: begin
        busy_q = 1'b1;
        // One cycle to capture result (captured in fsm_seq)
        if (dma_busy) begin
          // DMA mode: go back to DMA_WAIT for next element
          state_nxt = DMA_WAIT;
        end else if (useq_running) begin
          state_nxt = USEQ_WAIT;
        end else begin
          state_nxt = WRITE_RESULT;
        end
      end

      WRITE_RESULT: begin
        state_nxt = IDLE;
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase
  end : fsm_nxt

  // ---- Dual-banked result computation ----------------------------------
  //
  // Combinational result value for the currently-active primitive.
  // Captured by fsm_seq into the inactive result bank on WAIT_DONE.
  // This block is factored out of the always_ff block to comply with the
  // always-ff-non-blocking lint rule (waive_for_locals = false), which
  // forbids blocking assignments inside sequential logic.
  always_comb begin : result_capture_comb
    result_nxt = '0;
    unique case (dispatch_opcode)
      OPROD, OPROD_TERNARY: begin
        // Sum all 64 accumulator entries
        for (int i = 0; i < 8; i++) begin
          for (int j = 0; j < 8; j++) begin
            result_nxt = result_nxt + $signed(oprod_result[i][j]);
          end
        end
      end
      REDUCE:           result_nxt = {16'b0, reduce_result};
      VECTOR:           result_nxt = {16'b0, vector_result[0]};
      LUT:              result_nxt = {16'b0, lut_result};
      GRID_SAMPLE,
      SCATTER_GATHER,
      PREFIX_SCAN,
      SVD_3x3,
      ISP_PIXEL,
      FFT,
      COST_VOLUME,
      COST_FILTER,
      CHOLESKY,
      QP_SOLVE,
      TRANSFORM_CHAIN,
      JACOBIAN,
      FIR,
      CORDIC,
      DCT,
      SORT,
      ONLINE_SOFTMAX,
      VECTOR_SCAN,
      FUSED_ATTENTION:  result_nxt = '0;
      default:          result_nxt = '0;
    endcase
  end : result_capture_comb

  // @id: RTL-NNA-USEQ-SRAM
  // @satisfies: SYS-NNA-USEQ
  // ---- USEQ SRAM write bridge -----------------------------------------
  //
  // Converts register-interface writes to the USEQ_BASE (0x40–0x4F) window
  // into the sequencer's byte-addressable slave port.  The sequencer's sram
  // write logic expects s_valid_i & s_ready_o & s_wstrb_i with addr in
  // 0x40–0xBF.  We generate a one-cycle pulse per register write.
  //
  // The CPU must only write SRAM when the sequencer is idle (useq_busy=0
  // read from USEQ_STATUS).  The bridge uses a registered pulse to avoid
  // combinational loops with the sequencer's ready path.
  always_ff @(posedge clk_i or negedge rst_ni) begin : useq_sram_bridge
    if (!rst_ni) begin
      useq_s_valid <= 1'b0;
    end else begin
      useq_s_valid <= 1'b0;  // default: single-cycle pulse
      if (reg_valid_i && reg_we_i &&
          reg_addr_i >= USEQ_BASE && reg_addr_i < USEQ_BASE + 8'h10) begin
        useq_s_valid <= 1'b1;
        useq_s_addr   <= {24'b0, reg_addr_i};
        useq_s_wdata  <= reg_wdata_i;
        useq_s_wstrb  <= 4'hF;  // full 32-bit word write
      end
    end
  end : useq_sram_bridge

  // The sequencer's s_ready_o (only high in IDLE/DONE_STATE) tells the bridge
  // whether the write was accepted.  If the sequencer is busy the bridge pulse
  // is dropped; software must poll USEQ_STATUS before writing SRAM.

  // ---- µsequencer instantiation ----------------------------------------

  // @id: RTL-NNA-USEQ-INST
  // @satisfies: SYS-NNA-USEQ

  useq_sequencer useq_seq_i (
    .clk_i        (clk_i),
    .rst_ni       (rst_ni),
    // CPU slave interface — driven by the SRAM bridge above
    .s_valid_i    (useq_s_valid),
    .s_ready_o    (useq_s_ready),
    .s_addr_i     (useq_s_addr),
    .s_wdata_i    (useq_s_wdata),
    .s_wstrb_i    (useq_s_wstrb),
    // Primitive dispatch — feeds the DISPATCH mux
    .val_o        (useq_val),
    .rdy_i        (useq_rdy),
    .opcode_o     (useq_opcode),
    .arg0_o       (useq_arg0),
    .arg1_o       (useq_arg1),
    .arg2_o       (useq_arg2),
    .arg3_o       (useq_arg3),
    .arg4_o       (useq_arg4),
    .arg5_o       (useq_arg5),
    .prim_done_i  (prim_done_from_seq_q),
    // Cycle count and status
    .cycles_o     (useq_cycles),
    .busy_o       (useq_busy),
    .done_o       (useq_done)
  );

  // ---- Primitive instances --------------------------------------------

  // Outer-product tile: 8x8 MAC array
  // Input vectors: pack 8 × 16-bit values from arg registers (2 lanes per 32-bit reg)
  //   a_lane[0:1] = dispatch_arg[0], a_lane[2:3] = dispatch_arg[1],
  //   a_lane[4:5] = dispatch_arg[2], a_lane[6:7] = dispatch_arg[3]
  //   b_lane[0:1] = dispatch_arg[4], b_lane[2:3] = dispatch_arg[5],
  //   b_lane[4:5] = dispatch_arg[4], b_lane[6:7] = dispatch_arg[5]
  logic [15:0] oprod_a_vec [8];
  logic [15:0] oprod_b_vec [8];
  generate
    for (genvar gv = 0; gv < 8; gv++) begin : gen_lane_assign
      assign oprod_a_vec[gv] = dispatch_arg[gv / 2][16 * (gv % 2) +: 16];
      assign oprod_b_vec[gv] = dispatch_arg[4 + (gv % 4) / 2][16 * (gv % 2) +: 16];
    end
  endgenerate

  // Ternary mode select: 1 when dispatching OPROD_TERNARY
  logic oprod_mode_i;
  assign oprod_mode_i = (dispatch_opcode == OPROD_TERNARY);

  oprod #(
    .DATA_WIDTH  (16),
    .ACCUM_WIDTH (32)
  ) u_oprod (
    .clk_i    (clk_i),
    .rst_ni   (rst_ni),
    .valid_i  (oprod_valid),
    .mode_i   (oprod_mode_i),
    .ready_o  (oprod_ready),
    .a_i      (oprod_a_vec),
    .b_i      (oprod_b_vec),
    .c_o      (oprod_result),
    .valid_o  (/* open */)
  );

  // Reduction tree: 64-wide binary reduction
  reduce #(
    .DATA_WIDTH  (16),
    .WIDTH       (64),
    .ACCUM_WIDTH (32)
  ) u_reduce (
    .clk_i    (clk_i),
    .rst_ni   (rst_ni),
    .valid_i  (reduce_valid),
    .ready_o  (reduce_ready),
    .data_i   (/* open */),   // connected in full implementation
    .op_i     (reduce_op),
    .result_o (reduce_result),
    .valid_o  (/* open */)
  );

  // Fused attention: softmax(QK^T/√d)V in one fused operation
  fused_attention #(
    .DATA_WIDTH  (16),
    .ACCUM_WIDTH (32)
  ) u_fused_attention (
    .clk_i    (clk_i),
    .rst_ni   (rst_ni),
    .valid_i  (fused_attention_valid),
    .ready_o  (fused_attention_ready),
    .valid_o  (/* open */)
  );

  // ---- DMA engine -------------------------------------------------------

  // @id: RTL-NNA-DMA-INST
  // @satisfies: SYS-NNA-DMA
  //
  // DMA engine for autonomous L1→primitive→L1 transfers.
  // Config is written to nna_top's DMA registers (DMA_SRC, DMA_DST, DMA_LEN,
  // DMA_OPCODE) and started by writing DMA_CTRL=1.  The DMA reads DATA_WIDTH
  // bits from L1, dispatches the primitive with the data as arg0, waits for
  // primitive completion, then writes the result back to L1.

  nna_dma #(
    .DATA_WIDTH (16),
    .ADDR_WIDTH (32),
    .LEN_WIDTH  (16)
  ) u_nna_dma (
    .clk_i          (clk_i),
    .rst_ni         (rst_ni),

    // Config from nna_top register file
    .cfg_start_i    (dma_start_q),
    .cfg_src_i      (dma_src_q),
    .cfg_dst_i      (dma_dst_q),
    .cfg_len_i      (dma_len_q),
    .cfg_opcode_i   (dma_opcode_q),

    // L1 master read port — passed through to top-level
    .rd_req_o       (l1_rd_req_o),
    .rd_rsp_i       (l1_rd_rsp_i),
    .rd_addr_o      (l1_rd_addr_o),
    .rd_data_i      (l1_rd_data_i),
    .rd_valid_i     (l1_rd_valid_i),

    // L1 master write port — passed through to top-level
    .wr_req_o       (l1_wr_req_o),
    .wr_rsp_i       (l1_wr_rsp_i),
    .wr_addr_o      (l1_wr_addr_o),
    .wr_data_o      (l1_wr_data_o),
    .wr_ready_i     (l1_wr_ready_i),

    // Primitive handshake — feeds the dispatch mux
    .dma_val_o      (dma_val),
    .dma_opcode_o   (dma_opcode),
    .dma_arg0_o     (dma_arg0),
    .dma_done_i     (dma_done_to_dma_q),
    .dma_result_i   (dma_result_to_dma),

    // Status
    .dma_busy_o     (dma_busy),
    .dma_done_o     (dma_done),
    .dma_irq_o      (dma_irq)
  );

endmodule : nna_top
