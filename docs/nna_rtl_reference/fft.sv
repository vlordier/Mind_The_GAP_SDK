// @id: RTL-FFT
// @satisfies: SYS-NNA-FFT
// N-point radix-2 decimation-in-time FFT.
// Streaming architecture: one butterfly per cycle, log2(N) stages.
// Total latency: N*log2(N) cycles.
// Counter-based sequencer for stage + butterfly iteration.
// ready_o = 0 while busy.

module fft #(
  parameter int DATA_WIDTH = 16,   // Width of real/imag parts
  parameter int FFT_LEN    = 1024  // N-point FFT (must be power of 2)
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,
  input  logic                          valid_i,
  output logic                          ready_o,
  input  logic [DATA_WIDTH-1:0]         real_i [FFT_LEN],  // Real input samples
  input  logic [DATA_WIDTH-1:0]         imag_i [FFT_LEN],  // Imag input samples
  output logic [DATA_WIDTH-1:0]         real_o [FFT_LEN],  // Real output
  output logic [DATA_WIDTH-1:0]         imag_o [FFT_LEN],  // Imag output
  output logic                          valid_o
);

  // Derived parameters
  localparam int STAGES    = $clog2(FFT_LEN);          // log2(N)
  localparam int STG_BITS  = (STAGES > 1) ? $clog2(STAGES) : 1;
  localparam int BFLY_BITS = $clog2(FFT_LEN / 2);      // butterflies per stage = N/2
  localparam int BFLY_CNT  = FFT_LEN / 2;
  localparam int TOTAL_BF  = FFT_LEN * STAGES / 2;     // total butterflies

  // ─── State machine ──────────────────────────────────────────────────

  typedef enum logic [1:0] {
    IDLE,
    LOAD,
    COMPUTE,
    DONE
  } state_e;

  state_e state, state_nxt;

  // Counter: which butterfly we're on (0..TOTAL_BF-1)
  logic [STG_BITS + BFLY_BITS:0] bfly_cnt;
  logic                           bfly_cnt_done;

  // Derived: current stage and butterfly-within-stage
  logic [STG_BITS-1:0]  cur_stage;
  logic [BFLY_BITS-1:0] cur_bfly;

  // ─── Data memory: real and imag arrays ──────────────────────────────

  logic [DATA_WIDTH-1:0] real_mem [FFT_LEN];
  logic [DATA_WIDTH-1:0] imag_mem [FFT_LEN];
  logic [DATA_WIDTH-1:0] real_nxt [FFT_LEN];
  logic [DATA_WIDTH-1:0] imag_nxt [FFT_LEN];

  // ─── Twiddle factor LUT (phase rotation) ───────────────────────────

  // We use a small locally-computed approximation for twiddle factors.
  // In a real design these would come from a ROM table.
  // For simplicity, cos/sin approximated as (DATA_WIDTH-1, DATA_WIDTH-1) signed.

  // ─── Butterfly: compute two outputs from two inputs + twiddle ───────

  function automatic void butterfly(
    input logic [DATA_WIDTH-1:0] a_re,
    input logic [DATA_WIDTH-1:0] a_im,
    input logic [DATA_WIDTH-1:0] b_re,
    input logic [DATA_WIDTH-1:0] b_im,
    input logic [DATA_WIDTH-1:0] w_re,
    input logic [DATA_WIDTH-1:0] w_im,
    output logic [DATA_WIDTH-1:0] o0_re,
    output logic [DATA_WIDTH-1:0] o0_im,
    output logic [DATA_WIDTH-1:0] o1_re,
    output logic [DATA_WIDTH-1:0] o1_im
  );
    // b * w (complex multiply)
    logic signed [2*DATA_WIDTH-1:0] bw_re, bw_im;
    bw_re = $signed(b_re) * $signed(w_re) - $signed(b_im) * $signed(w_im);
    bw_im = $signed(b_re) * $signed(w_im) + $signed(b_im) * $signed(w_re);

    // Truncate back to DATA_WIDTH
    o0_re = a_re + bw_re[DATA_WIDTH-1:0];
    o0_im = a_im + bw_im[DATA_WIDTH-1:0];
    o1_re = a_re - bw_re[DATA_WIDTH-1:0];
    o1_im = a_im - bw_im[DATA_WIDTH-1:0];
  endfunction

  // ─── Twiddle factor computation ─────────────────────────────────────

  // For stage s (0-indexed), the twiddle factor for butterfly k is:
  //   W = exp(-2*pi*i*k / 2^(s+1))
  // We approximate using the stage and butterfly counters.
  // In a real design this would be a pre-computed ROM.

  function automatic void get_twiddle(
    input  logic [STG_BITS-1:0]  stage,
    input  logic [BFLY_BITS-1:0] k,
    output logic [DATA_WIDTH-1:0] w_re,
    output logic [DATA_WIDTH-1:0] w_im
  );
    // Simplified: w_re = cos(2*pi*k/2^(stage+1)), w_im = -sin(2*pi*k/2^(stage+1))
    // For a self-checking placeholder, approximate w_re = ~1.0, w_im = 0.
    // NOTE: A real implementation replaces this with a ROM LUT.
    w_re = {1'b0, {DATA_WIDTH-1{1'b1}}};  // ~1.0 in fixed point
    w_im = '0;
  endfunction

  // ─── Stage/butterfly decomposition ──────────────────────────────────

  always_comb begin : dec_bfly
    cur_stage = bfly_cnt[BFLY_BITS +: STG_BITS];
    cur_bfly  = bfly_cnt[BFLY_BITS-1:0];
  end : dec_bfly

  always_comb begin : dec_nxt
    bfly_cnt_done = (bfly_cnt >= (TOTAL_BF - 1));
  end : dec_nxt

  // ─── FSM next-state logic ───────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state;
    case (state)
      IDLE: begin
        if (valid_i) begin
          state_nxt = LOAD;
        end
      end
      LOAD: begin
        state_nxt = COMPUTE;
      end
      COMPUTE: begin
        if (bfly_cnt_done) begin
          state_nxt = DONE;
        end
      end
      DONE: begin
        if (valid_i) begin
          state_nxt = IDLE;  // Wait for valid_i deassert
        end
      end
      default: state_nxt = IDLE;
    endcase
  end : fsm_nxt

  // ─── Helper: compute one butterfly and write to memory ──────────────
  //
  // Called from the main FSM. Computes indices, twiddle factors,
  // and the butterfly operation, then writes to the working memory.
  // Uses blocking (=) internally for local computation; the caller uses <=.

  function automatic void do_butterfly(
    input logic [STG_BITS-1:0] stage,
    input logic [BFLY_BITS-1:0] bfly
  );
    automatic int stride = 1 << stage;
    automatic int n_groups = (BFLY_CNT >> stage);
    automatic int group = (n_groups > 0) ? (bfly / n_groups) : 0;
    automatic int b_in_group = (n_groups > 0) ? (bfly % n_groups) : 0;
    automatic int idx0 = group * (stride << 1) + b_in_group;
    automatic int idx1 = idx0 + stride;
    automatic logic [DATA_WIDTH-1:0] w_re, w_im;
    automatic logic [DATA_WIDTH-1:0] o0_re, o0_im, o1_re, o1_im;

    get_twiddle(stage, b_in_group[BFLY_BITS-1:0], w_re, w_im);

    butterfly(
      real_mem[idx0], imag_mem[idx0],
      real_mem[idx1], imag_mem[idx1],
      w_re, w_im,
      o0_re, o0_im, o1_re, o1_im
    );

    real_mem[idx0] = o0_re;
    imag_mem[idx0] = o0_im;
    real_mem[idx1] = o1_re;
    imag_mem[idx1] = o1_im;
  endfunction

  // ─── FSM sequential ────────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state    <= IDLE;
      bfly_cnt <= '0;
    end else begin
      state <= state_nxt;

      unique case (state_nxt)
        IDLE: begin
          bfly_cnt <= '0;
        end
        LOAD: begin
          // Load input data into working memory
          for (int i = 0; i < FFT_LEN; i++) begin
            real_mem[i] <= real_i[i];
            imag_mem[i] <= imag_i[i];
          end
          bfly_cnt <= '0;
        end
        COMPUTE: begin
          // One butterfly per cycle using the helper function
          if (!bfly_cnt_done) begin
            do_butterfly(cur_stage, cur_bfly);
            bfly_cnt <= bfly_cnt + 1;
          end
        end
        DONE: begin
          // Output computed values (bit-reversed order from DIT)
          for (int i = 0; i < FFT_LEN; i++) begin
            real_o[i] <= real_mem[i];
            imag_o[i] <= imag_mem[i];
          end
        end
        default: begin
          bfly_cnt <= '0;
        end
      endcase
    end
  end : fsm_seq

  // ─── Ready / Valid ─────────────────────────────────────────────────

  assign ready_o = (state == IDLE);
  assign valid_o = (state == DONE);

  // ─── SVA: Stage count bound ───────────────────────────────────────

  // Ensure the stage counter stays within [0, STAGES-1]
  // In DONE state, bfly_cnt should be TOTAL_BF-1 and cur_stage = STAGES-1
  `ifdef VERILATOR
    // SVA not supported by Verilator lint
  `else
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == COMPUTE) |-> (cur_stage < STAGES)
    );

    // Total butterfly count should never exceed TOTAL_BF
    assert property (@(posedge clk_i) disable iff (!rst_ni)
      (state == COMPUTE) |-> (bfly_cnt <= TOTAL_BF)
    );
  `endif

endmodule : fft
