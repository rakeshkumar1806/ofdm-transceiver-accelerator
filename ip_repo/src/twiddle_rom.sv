// ============================================================================
// twiddle_rom.sv — Parameterized Twiddle Factor ROM
// Each stage uses a subset of the master W_64 table
// Stage s uses W_64^(k * 2^s) for k = 0..N/2^(s+1)-1
// ============================================================================
module twiddle_rom
  import pkg_ofdm::*;
#(
  parameter int STAGE     = 0,
  parameter int NUM_TWIDDLES = FFT_N / (2**(STAGE+1))  // entries needed
)(
  input  logic [$clog2(NUM_TWIDDLES > 1 ? NUM_TWIDDLES : 2)-1:0] addr,
  output logic signed [TWIDDLE_W-1:0] tw_re,
  output logic signed [TWIDDLE_W-1:0] tw_im
);

  // Stride for this stage: 2^STAGE
  localparam int STRIDE = 2**STAGE;

  // ROM content
  logic signed [TWIDDLE_W-1:0] rom_re [0:NUM_TWIDDLES-1];
  logic signed [TWIDDLE_W-1:0] rom_im [0:NUM_TWIDDLES-1];

  // Initialize from master table
  genvar i;
  generate
    for (i = 0; i < NUM_TWIDDLES; i++) begin : gen_rom
      assign rom_re[i] = TW_RE[i * STRIDE];
      assign rom_im[i] = TW_IM[i * STRIDE];
    end
  endgenerate

  assign tw_re = rom_re[addr];
  assign tw_im = rom_im[addr];

endmodule
