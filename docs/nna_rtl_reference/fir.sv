// @id: RTL-FIR
// @satisfies: SYS-NNA-FIR
// Streaming FIR filter: y[n] = sum(b[i] * x[n-i]) for i in 0..TAPS-1
// Parametric: TAPS (up to 64), DATA_WIDTH
// Shift register of input samples (TAPS deep)
// MAC tree: parallel multiply-accumulate (multipliers for each tap)
// ready_o = 1'b1 (streaming, 1 output per cycle after TAPS-1 cycle latency)
// Includes SVA: valid_o assertion

module fir #(
  parameter int DATA_WIDTH = 16,
  parameter int TAPS       = 16
) (
  input  logic                        clk_i,
  input  logic                        rst_ni,
  input  logic                        valid_i,
  output logic                        ready_o,
  input  logic [DATA_WIDTH-1:0]       data_i,
  input  logic [DATA_WIDTH-1:0]       coeff_i [TAPS],
  output logic [DATA_WIDTH-1:0]       data_o,
  output logic                        valid_o
);

  // Accumulator width: sum of products needs guard bits
  // Each product is 2*DATA_WIDTH wide; sum of TAPS terms adds log2(TAPS) bits
  localparam int ACCUM_WIDTH = 2 * DATA_WIDTH + $clog2(TAPS);

  // Shift register of input samples (TAPS deep)
  logic [DATA_WIDTH-1:0] shift_reg [TAPS];

  // Combinational MAC tree output
  logic [ACCUM_WIDTH-1:0] mac_sum;

  // Saturated output
  logic [DATA_WIDTH-1:0] result_val;

  // ---- Shift register ----------------------------------------------------

  always_ff @(posedge clk_i or negedge rst_ni) begin : shift_reg_proc
    if (!rst_ni) begin
      for (int i = 0; i < TAPS; i++) begin
        shift_reg[i] <= '0;
      end
    end else if (valid_i) begin
      shift_reg[0] <= data_i;
      for (int i = 1; i < TAPS; i++) begin
        shift_reg[i] <= shift_reg[i-1];
      end
    end
  end : shift_reg_proc

  // ---- MAC tree (combinational) ------------------------------------------

  // Sum of products: b[0]*x[n] + b[1]*x[n-1] + ... + b[TAPS-1]*x[n-TAPS+1]
  // Uses current data_i (before shift) and TAPS-1 previous values
  always_comb begin : mac_tree
    automatic logic [ACCUM_WIDTH-1:0] sum;
    sum = $signed(data_i) * $signed(coeff_i[0]);
    for (int i = 1; i < TAPS; i++) begin
      sum = sum + $signed(shift_reg[i-1]) * $signed(coeff_i[i]);
    end
    mac_sum = sum;
  end : mac_tree

  // ---- Saturation logic (combinational) ----------------------------------

  always_comb begin : saturation
    // Check if the high bits (above DATA_WIDTH) indicate overflow
    if ((mac_sum[ACCUM_WIDTH-1:DATA_WIDTH-1] != '0) &&
        (mac_sum[ACCUM_WIDTH-1:DATA_WIDTH-1] != {ACCUM_WIDTH-DATA_WIDTH+1{1'b1}})) begin
      // Overflow: saturate to min or max
      if (mac_sum[ACCUM_WIDTH-1]) begin
        result_val = {1'b1, {DATA_WIDTH-1{1'b0}}};  // MININT (negative)
      end else begin
        result_val = {1'b0, {DATA_WIDTH-1{1'b1}}};  // MAXINT (positive)
      end
    end else begin
      result_val = mac_sum[DATA_WIDTH-1:0];
    end
  end : saturation

  // ---- Output pipeline ---------------------------------------------------

  // Pipeline delay for valid_o (1 cycle latency)
  logic valid_dly;

  always_ff @(posedge clk_i or negedge rst_ni) begin : output_pipe
    if (!rst_ni) begin
      valid_dly <= 1'b0;
      data_o    <= '0;
    end else begin
      valid_dly <= valid_i;
      data_o    <= result_val;
    end
  end : output_pipe

  assign ready_o = 1'b1;
  assign valid_o = valid_dly;

  // ---- SVA assertions ---------------------------------------------------

  // When valid_i is asserted, valid_o follows after 1 cycle latency
  assert property (@(posedge clk_i) disable iff (!rst_ni)
    valid_i |=> valid_o);

endmodule : fir
