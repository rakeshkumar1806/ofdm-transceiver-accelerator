// ============================================================================
// pkg_ofdm.sv — Global Parameters, Types, and Constants
// 8-Bit OFDM Baseband Accelerator
// ============================================================================
package pkg_ofdm;

  // ---- Data Path Widths ----
  parameter int DATA_W     = 8;   // Input: 4-bit real + 4-bit imag
  parameter int COMP_W     = 4;   // Per-component input width (Q1.3)
  parameter int INTER_W    = 12;  // Intermediate processing width per component
  parameter int TWIDDLE_W  = 12;  // Twiddle factor width (Q1.10)
  parameter int AXIS_IN_W  = 8;   // AXI-Stream input data width
  parameter int AXIS_CORE_W= 24;  // AXI-Stream internal data width (12R+12I)
  parameter int PROD_W     = 24;  // Multiplier product width

  // ---- FFT Configuration ----
  parameter int FFT_N      = 64;
  parameter int FFT_STAGES = 6;   // log2(64)

  // ---- FIR Configuration ----
  parameter int FIR_TAPS   = 16;
  parameter int FIR_COEFF_W= 8;   // Coefficient width for CSD

  // ---- CDC FIFO ----
  parameter int CDC_DEPTH  = 16;  // Must be power of 2
  parameter int CDC_ADDR_W = 4;   // log2(CDC_DEPTH)

  // ---- Complex Number Types ----
  typedef struct packed {
    logic signed [INTER_W-1:0] re;
    logic signed [INTER_W-1:0] im;
  } complex_t;

  typedef struct packed {
    logic signed [COMP_W-1:0] re;
    logic signed [COMP_W-1:0] im;
  } complex_in_t;

  typedef struct packed {
    logic signed [TWIDDLE_W-1:0] re;
    logic signed [TWIDDLE_W-1:0] im;
  } twiddle_t;

  // ---- Modulation Select ----
  typedef enum logic [1:0] {
    MOD_BPSK  = 2'b00,
    MOD_QPSK  = 2'b01,
    MOD_16QAM = 2'b10
  } mod_sel_t;

  // ---- CP Select ----
  typedef enum logic [1:0] {
    CP_4  = 2'b00,
    CP_8  = 2'b01,
    CP_16 = 2'b10
  } cp_sel_t;

  // ---- FIR Coefficient Set Select ----
  typedef enum logic [1:0] {
    FIR_SET_A = 2'b00,  // Narrow-band (aggressive)
    FIR_SET_B = 2'b01,  // Medium-band (balanced)
    FIR_SET_C = 2'b10   // Wide-band (mild)
  } fir_sel_t;

  // ---- CSD FIR Coefficient Sets (symmetric, 16-tap) ----
  // Set A: Narrow-band aggressive low-pass
  parameter logic signed [FIR_COEFF_W-1:0] FIR_COEFFS_A [0:FIR_TAPS-1] = '{
    8'sd1,  8'sd4,  8'sd10, 8'sd20,
    8'sd36, 8'sd56, 8'sd72, 8'sd80,
    8'sd80, 8'sd72, 8'sd56, 8'sd36,
    8'sd20, 8'sd10, 8'sd4,  8'sd1
  };

  // Set B: Medium-band balanced
  parameter logic signed [FIR_COEFF_W-1:0] FIR_COEFFS_B [0:FIR_TAPS-1] = '{
    8'sd2,  8'sd5,  8'sd9,  8'sd17,
    8'sd32, 8'sd48, 8'sd64, 8'sd80,
    8'sd80, 8'sd64, 8'sd48, 8'sd32,
    8'sd17, 8'sd9,  8'sd5,  8'sd2
  };

  // Set C: Wide-band mild
  parameter logic signed [FIR_COEFF_W-1:0] FIR_COEFFS_C [0:FIR_TAPS-1] = '{
    8'sd4,  8'sd8,  8'sd16, 8'sd24,
    8'sd33, 8'sd40, 8'sd56, 8'sd64,
    8'sd64, 8'sd56, 8'sd40, 8'sd33,
    8'sd24, 8'sd16, 8'sd8,  8'sd4
  };

  // ---- Twiddle Factor ROM (Q1.10, scale=1024) ----
  // W_64^k = cos(2*pi*k/64) - j*sin(2*pi*k/64)
  // Stage 0 needs 32 entries, Stage 1 needs 16, etc.
  // Master table: W_64^k for k=0..31
  parameter logic signed [TWIDDLE_W-1:0] TW_RE [0:31] = '{
    12'sd1024, 12'sd1020, 12'sd1004, 12'sd980,
    12'sd946,  12'sd903,  12'sd851,  12'sd791,
    12'sd724,  12'sd650,  12'sd569,  12'sd483,
    12'sd392,  12'sd297,  12'sd200,  12'sd100,
    12'sd0,    -12'sd100, -12'sd200, -12'sd297,
    -12'sd392, -12'sd483, -12'sd569, -12'sd650,
    -12'sd724, -12'sd791, -12'sd851, -12'sd903,
    -12'sd946, -12'sd980, -12'sd1004,-12'sd1020
  };

  parameter logic signed [TWIDDLE_W-1:0] TW_IM [0:31] = '{
    12'sd0,    -12'sd100, -12'sd200, -12'sd297,
    -12'sd392, -12'sd483, -12'sd569, -12'sd650,
    -12'sd724, -12'sd791, -12'sd851, -12'sd903,
    -12'sd946, -12'sd980, -12'sd1004,-12'sd1020,
    -12'sd1024,-12'sd1020,-12'sd1004,-12'sd980,
    -12'sd946, -12'sd903, -12'sd851, -12'sd791,
    -12'sd724, -12'sd650, -12'sd569, -12'sd483,
    -12'sd392, -12'sd297, -12'sd200, -12'sd100
  };

  // ---- Helper function: CSD multiply (shift-and-add, no DSP) ----
  function automatic logic signed [INTER_W+FIR_COEFF_W-1:0] csd_mult(
    input logic signed [INTER_W-1:0] data,
    input logic signed [FIR_COEFF_W-1:0] coeff
  );
    // Synthesis will implement as shift-add for constant coeffs
    // Adding attribute in module instantiation to prevent DSP inference
    return data * coeff;
  endfunction

endpackage
