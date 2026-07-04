// ============================================================================
// barrel_shifter.sv — Conditional Bit-Growth Scaling Engine
// Monitors MSB overflow and applies arithmetic right shift
// Reduces multiplier area by maintaining bounded precision
// ============================================================================
module barrel_shifter
  import pkg_ofdm::*;
(
  input  logic                       clk,
  input  logic                       rst_n,
  input  logic                       en,
  input  logic signed [INTER_W-1:0]  data_re_in,
  input  logic signed [INTER_W-1:0]  data_im_in,
  output logic signed [INTER_W-1:0]  data_re_out,
  output logic signed [INTER_W-1:0]  data_im_out,
  output logic                       shifted   // indicates if scaling occurred
);

  // Overflow detection: check if MSB bits are not sign-extension
  // If bits [11:10] are not all same, overflow risk exists
  logic overflow_re, overflow_im, do_shift;

  assign overflow_re = (data_re_in[INTER_W-1] != data_re_in[INTER_W-2]);
  assign overflow_im = (data_im_in[INTER_W-1] != data_im_in[INTER_W-2]);
  assign do_shift    = overflow_re | overflow_im;

  // Conditional arithmetic right shift by 1
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      data_re_out <= '0;
      data_im_out <= '0;
      shifted     <= 1'b0;
    end else if (en) begin
      if (do_shift) begin
        // Arithmetic right shift (sign-preserving)
        data_re_out <= data_re_in >>> 1;
        data_im_out <= data_im_in >>> 1;
        shifted     <= 1'b1;
      end else begin
        data_re_out <= data_re_in;
        data_im_out <= data_im_in;
        shifted     <= 1'b0;
      end
    end
  end

endmodule
