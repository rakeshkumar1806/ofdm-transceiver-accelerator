// ============================================================================
// sdf_stage.sv — Single-Path Delay Feedback FFT Stage
// Structurally instantiates: Delay FIFO → Butterfly → Twiddle Mult → Scaler
// Each stage processes one complex sample per clock
// ============================================================================
module sdf_stage
  import pkg_ofdm::*;
#(
  parameter int STAGE       = 0,
  parameter int DELAY_DEPTH = FFT_N / (2**(STAGE+1))  // 32,16,8,4,2,1
)(
  input  logic                       clk,
  input  logic                       rst_n,
  input  logic                       en,
  input  logic [FFT_STAGES-1:0]      cnt,       // global sample counter
  input  logic                       ifft_mode, // 1=IFFT (conjugate twiddles)

  // Input stream
  input  logic signed [INTER_W-1:0]  din_re,
  input  logic signed [INTER_W-1:0]  din_im,

  // Output stream
  output logic signed [INTER_W-1:0]  dout_re,
  output logic signed [INTER_W-1:0]  dout_im,
  output logic                       dout_valid
);

  localparam int NUM_TW = (DELAY_DEPTH > 0) ? DELAY_DEPTH : 1;
  localparam int TW_ADDR_W = $clog2(NUM_TW > 1 ? NUM_TW : 2);

  // ---- Delay Line (Shift Register FIFO) ----
  logic signed [INTER_W-1:0] delay_re [0:DELAY_DEPTH-1];
  logic signed [INTER_W-1:0] delay_im [0:DELAY_DEPTH-1];
  logic signed [INTER_W-1:0] delay_out_re, delay_out_im;

  // Commutator control: upper bit of counter for this stage
  logic commutator;
  assign commutator = cnt[FFT_STAGES-1-STAGE];

  // Delay line read (oldest sample)
  assign delay_out_re = delay_re[DELAY_DEPTH-1];
  assign delay_out_im = delay_im[DELAY_DEPTH-1];

  // ---- Butterfly Instance ----
  logic signed [INTER_W-1:0] bfly_x_re, bfly_x_im;
  logic signed [INTER_W-1:0] bfly_y_re, bfly_y_im;
  logic                      bfly_valid;

  butterfly u_butterfly (
    .clk       (clk),
    .rst_n     (rst_n),
    .en        (en),
    .sel       (commutator),
    .a_re      (din_re),
    .a_im      (din_im),
    .b_re      (delay_out_re),
    .b_im      (delay_out_im),
    .x_re      (bfly_x_re),
    .x_im      (bfly_x_im),
    .y_re      (bfly_y_re),
    .y_im      (bfly_y_im),
    .valid_out (bfly_valid)
  );

  // Delay line write (butterfly sum feeds back)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int i = 0; i < DELAY_DEPTH; i++) begin
        delay_re[i] <= '0;
        delay_im[i] <= '0;
      end
    end else if (en) begin
      // Shift register
      delay_re[0] <= commutator ? bfly_x_re : din_re;
      delay_im[0] <= commutator ? bfly_x_im : din_im;
      for (int i = 1; i < DELAY_DEPTH; i++) begin
        delay_re[i] <= delay_re[i-1];
        delay_im[i] <= delay_im[i-1];
      end
    end
  end

  // ---- Twiddle Factor ROM ----
  logic [TW_ADDR_W-1:0]         tw_addr;
  logic signed [TWIDDLE_W-1:0]  tw_re, tw_im;
  logic signed [TWIDDLE_W-1:0]  tw_re_eff, tw_im_eff;

  // Twiddle address: lower bits of counter for this stage
  generate
    if (DELAY_DEPTH > 1) begin : gen_tw_addr
      assign tw_addr = cnt[FFT_STAGES-2-STAGE:0];
    end else begin : gen_tw_addr_trivial
      assign tw_addr = '0;
    end
  endgenerate

  twiddle_rom #(
    .STAGE        (STAGE),
    .NUM_TWIDDLES (NUM_TW)
  ) u_twiddle_rom (
    .addr  (tw_addr[TW_ADDR_W-1:0]),
    .tw_re (tw_re),
    .tw_im (tw_im)
  );

  // IFFT mode: conjugate twiddle (negate imaginary)
  assign tw_re_eff = tw_re;
  assign tw_im_eff = ifft_mode ? -tw_im : tw_im;

  // ---- Valid Signal Pipeline Chain ----
  logic val_r1, val_r2, val_r3;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      val_r1 <= 1'b0;
      val_r2 <= 1'b0;
      val_r3 <= 1'b0;
    end else begin
      val_r1 <= en;
      val_r2 <= val_r1;
      val_r3 <= val_r2;
    end
  end

  // ---- Pipeline Stage 1 Registers (Inputs registered) ----
  logic signed [INTER_W-1:0]   bfly_y_re_dsp, bfly_y_im_dsp;
  logic signed [TWIDDLE_W-1:0]  tw_re_dsp, tw_im_dsp;
  logic signed [INTER_W-1:0]   bfly_y_re_bypass_r1, bfly_y_im_bypass_r1;
  logic                        commutator_r1;

  // Multiplier inputs have NO reset to allow DSP internal register (AREG/BREG) mapping
  always_ff @(posedge clk) begin
    if (en) begin
      bfly_y_re_dsp       <= bfly_y_re;
      bfly_y_im_dsp       <= bfly_y_im;
      tw_re_dsp           <= tw_re_eff;
      tw_im_dsp           <= tw_im_eff;
      bfly_y_re_bypass_r1 <= bfly_y_re;
      bfly_y_im_bypass_r1 <= bfly_y_im;
    end
  end

  // Control registers retain asynchronous reset
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      commutator_r1  <= 1'b0;
    end else if (en) begin
      commutator_r1  <= commutator;
    end
  end

  // ---- Pipeline Stage 2 Registers (Multiplier products registered) ----
  logic signed [PROD_W-1:0]    prod_ac, prod_bd, prod_ad, prod_bc;
  logic signed [INTER_W-1:0]   bfly_y_re_bypass_r2, bfly_y_im_bypass_r2;
  logic                        commutator_r2;

  // Multiplier product registers have NO reset to allow DSP internal register (MREG/PREG) mapping
  always_ff @(posedge clk) begin
    if (val_r1) begin
      prod_ac             <= bfly_y_re_dsp * tw_re_dsp;
      prod_bd             <= bfly_y_im_dsp * tw_im_dsp;
      prod_ad             <= bfly_y_re_dsp * tw_im_dsp;
      prod_bc             <= bfly_y_im_dsp * tw_re_dsp;
      bfly_y_re_bypass_r2 <= bfly_y_re_bypass_r1;
      bfly_y_im_bypass_r2 <= bfly_y_im_bypass_r1;
    end
  end

  // Control registers retain asynchronous reset
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      commutator_r2  <= 1'b0;
    end else if (val_r1) begin
      commutator_r2  <= commutator_r1;
    end
  end

  // ---- Pipeline Stage 3: Register multiply results + MUX ----
  // Breaks the prod→shift→mux→barrel_shifter combinational chain
  logic signed [INTER_W-1:0] mult_re_comb, mult_im_comb;
  assign mult_re_comb = (prod_ac - prod_bd) >>> 10;
  assign mult_im_comb = (prod_ad + prod_bc) >>> 10;

  logic signed [INTER_W-1:0] stage3_re, stage3_im;
  
  // No reset — allows retiming by Vivado
  always_ff @(posedge clk) begin
    if (val_r2) begin
      stage3_re <= commutator_r2 ? mult_re_comb : bfly_y_re_bypass_r2;
      stage3_im <= commutator_r2 ? mult_im_comb : bfly_y_im_bypass_r2;
    end
  end

  // ---- Barrel Shifter (Bit-Growth Control) ----
  logic signed [INTER_W-1:0] scaled_re, scaled_im;
  logic                      was_shifted;

  barrel_shifter u_scaler (
    .clk        (clk),
    .rst_n      (rst_n),
    .en         (val_r3),
    .data_re_in (stage3_re),
    .data_im_in (stage3_im),
    .data_re_out(scaled_re),
    .data_im_out(scaled_im),
    .shifted    (was_shifted)
  );

  // ---- Valid pipeline needs one more stage to match ----
  logic val_r4;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      val_r4 <= 1'b0;
    else
      val_r4 <= val_r3;
  end

  // ---- Output ----
  assign dout_re    = scaled_re;
  assign dout_im    = scaled_im;
  assign dout_valid = val_r4;

endmodule
