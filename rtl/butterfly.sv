// ============================================================================
// butterfly.sv — Radix-2 DIF Butterfly Unit
// Computes: X = A + B,  Y = A - B (twiddle multiply done externally)
// 12-bit signed per component, registered output
// ============================================================================
module butterfly
  import pkg_ofdm::*;
(
  input  logic                       clk,
  input  logic                       rst_n,
  input  logic                       en,        // butterfly enable
  input  logic                       sel,       // 0=passthrough, 1=butterfly
  input  logic signed [INTER_W-1:0]  a_re, a_im, // from input stream
  input  logic signed [INTER_W-1:0]  b_re, b_im, // from delay buffer
  output logic signed [INTER_W-1:0]  x_re, x_im, // sum output (to delay)
  output logic signed [INTER_W-1:0]  y_re, y_im, // diff output (to twiddle)
  output logic                       valid_out
);

  logic signed [INTER_W:0] sum_re, sum_im;   // 13-bit to catch overflow
  logic signed [INTER_W:0] diff_re, diff_im;

  // Combinational butterfly
  assign sum_re  = a_re + b_re;
  assign sum_im  = a_im + b_im;
  assign diff_re = b_re - a_re;  // DIF: delay_data - input
  assign diff_im = b_im - a_im;

  // Registered outputs with saturation
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      x_re      <= '0;
      x_im      <= '0;
      y_re      <= '0;
      y_im      <= '0;
      valid_out <= 1'b0;
    end else if (en) begin
      valid_out <= 1'b1;
      if (sel) begin
        // Butterfly mode: saturate 13-bit → 12-bit
        x_re <= sum_re[INTER_W] ? (sum_re[INTER_W-1:0]) : sum_re[INTER_W-1:0];
        x_im <= sum_im[INTER_W] ? (sum_im[INTER_W-1:0]) : sum_im[INTER_W-1:0];
        y_re <= diff_re[INTER_W] ? (diff_re[INTER_W-1:0]) : diff_re[INTER_W-1:0];
        y_im <= diff_im[INTER_W] ? (diff_im[INTER_W-1:0]) : diff_im[INTER_W-1:0];
      end else begin
        // Passthrough: a goes to x, b goes to y
        x_re <= a_re;
        x_im <= a_im;
        y_re <= b_re;
        y_im <= b_im;
      end
    end else begin
      valid_out <= 1'b0;
    end
  end

endmodule
