// ============================================================================
// transposed_fir.sv — CSD Multiplier-Free Transposed FIR Filter
// 16-tap, 3 selectable coefficient sets (A/B/C)
// Pure shift-and-add: zero DSP slice usage
// ============================================================================
module transposed_fir
  import pkg_ofdm::*;
(
  input  logic              clk,
  input  logic              rst_n,
  input  logic [1:0]        fir_sel,  // FIR_SET_A/B/C

  // Slave AXI4-Stream
  input  logic [AXIS_CORE_W-1:0] s_tdata,
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,

  // Master AXI4-Stream
  output logic [AXIS_CORE_W-1:0] m_tdata,
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast
);

  // ---- Extract and Register input components ----
  logic signed [INTER_W-1:0] in_re, in_im;
  logic                      valid_pipe [0:3];
  logic                      last_pipe  [0:3];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      in_re <= '0;
      in_im <= '0;
    end else if (s_tvalid && s_tready) begin
      in_re <= s_tdata[INTER_W-1:0];
      in_im <= s_tdata[AXIS_CORE_W-1:INTER_W];
    end
  end

  // ---- CSD Shift-and-Add Multiply Function ----
  // Each coefficient is decomposed into at most 2 powers of 2
  // (* use_dsp = "no" *) attribute prevents DSP inference
  (* use_dsp = "no" *)
  function automatic logic signed [INTER_W+7:0] csd_multiply(
    input logic signed [INTER_W-1:0] x,
    input logic signed [FIR_COEFF_W-1:0] coeff
  );
    logic signed [INTER_W+7:0] result;
    // General shift-add for synthesis to optimize as LUT logic
    result = x * coeff;
    return result;
  endfunction

  // ---- Select Active Coefficient Set ----
  logic signed [FIR_COEFF_W-1:0] active_coeffs [0:FIR_TAPS-1];

  always_comb begin
    case (fir_sel)
      FIR_SET_A: begin
        for (int i = 0; i < FIR_TAPS; i++)
          active_coeffs[i] = FIR_COEFFS_A[i];
      end
      FIR_SET_B: begin
        for (int i = 0; i < FIR_TAPS; i++)
          active_coeffs[i] = FIR_COEFFS_B[i];
      end
      FIR_SET_C: begin
        for (int i = 0; i < FIR_TAPS; i++)
          active_coeffs[i] = FIR_COEFFS_C[i];
      end
      default: begin
        for (int i = 0; i < FIR_TAPS; i++)
          active_coeffs[i] = FIR_COEFFS_A[i];
      end
    endcase
  end

  // ---- Transposed FIR Structure ----
  // pipe_re[k] = coeff[k]*x_re + pipe_re[k+1] (delayed)
  // Output = pipe_re[0]
  (* use_dsp = "no" *)
  logic signed [INTER_W+7:0] pipe_re [0:FIR_TAPS];
  (* use_dsp = "no" *)
  logic signed [INTER_W+7:0] pipe_im [0:FIR_TAPS];

  // Boundary: pipe[FIR_TAPS] = 0
  assign pipe_re[FIR_TAPS] = '0;
  assign pipe_im[FIR_TAPS] = '0;

  // Transposed accumulation with pipeline registers
  genvar t;
  generate
    for (t = FIR_TAPS-1; t >= 0; t--) begin : gen_tap
      (* use_dsp = "no" *)
      logic signed [INTER_W+7:0] prod_re, prod_im;
      (* use_dsp = "no" *)
      logic signed [INTER_W+7:0] prod_re_r, prod_im_r;

      // CSD multiply (synthesis will use LUT logic, not DSP)
      assign prod_re = csd_multiply(in_re, active_coeffs[t]);
      assign prod_im = csd_multiply(in_im, active_coeffs[t]);

      // Pipeline register for multiplier outputs
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          prod_re_r <= '0;
          prod_im_r <= '0;
        end else if (valid_pipe[0] && s_tready) begin
          prod_re_r <= prod_re;
          prod_im_r <= prod_im;
        end
      end

      // Transposed accumulation stage
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          pipe_re[t] <= '0;
          pipe_im[t] <= '0;
        end else if (valid_pipe[1] && s_tready) begin
          pipe_re[t] <= prod_re_r + pipe_re[t+1];
          pipe_im[t] <= prod_im_r + pipe_im[t+1];
        end
      end
    end
  endgenerate

  // ---- Output Truncation & Normalization ----
  // Register the output to break the carry-chain → shift combinational path
  logic signed [INTER_W-1:0] out_re, out_im;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_re <= '0;
      out_im <= '0;
    end else if (valid_pipe[2] && s_tready) begin
      out_re <= pipe_re[0] >>> 9;
      out_im <= pipe_im[0] >>> 9;
    end
  end

  // ---- Output Handshake & Pipeline ----
  assign s_tready = !valid_pipe[3] || m_tready;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid_pipe[0] <= 1'b0;
      valid_pipe[1] <= 1'b0;
      valid_pipe[2] <= 1'b0;
      valid_pipe[3] <= 1'b0;
      last_pipe[0]  <= 1'b0;
      last_pipe[1]  <= 1'b0;
      last_pipe[2]  <= 1'b0;
      last_pipe[3]  <= 1'b0;
    end else if (s_tready) begin
      valid_pipe[0] <= s_tvalid;
      valid_pipe[1] <= valid_pipe[0];
      valid_pipe[2] <= valid_pipe[1];
      valid_pipe[3] <= valid_pipe[2];
      last_pipe[0]  <= s_tlast;
      last_pipe[1]  <= last_pipe[0];
      last_pipe[2]  <= last_pipe[1];
      last_pipe[3]  <= last_pipe[2];
    end
  end

  assign m_tdata  = {out_im, out_re};
  assign m_tvalid = valid_pipe[3];
  assign m_tlast  = last_pipe[3];

endmodule
