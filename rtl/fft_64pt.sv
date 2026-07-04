// ============================================================================
// fft_64pt.sv — 64-Point Radix-2 SDF FFT/IFFT Core
// 6-stage pipeline, one complex sample per clock cycle
// Structural instantiation of sdf_stage modules
// ============================================================================
module fft_64pt
  import pkg_ofdm::*;
(
  input  logic              clk,
  input  logic              rst_n,
  input  logic              ifft_mode,  // 0=FFT, 1=IFFT

  // Slave AXI4-Stream input
  input  logic [AXIS_CORE_W-1:0] s_tdata,   // {im[11:0], re[11:0]}
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,

  // Master AXI4-Stream output
  output logic [AXIS_CORE_W-1:0] m_tdata,
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast
);

  // ---- Global Counter ----
  logic [FFT_STAGES-1:0] sample_cnt;
  logic                   cnt_en;
  logic                   pipeline_en;

  assign cnt_en = s_tvalid & s_tready;
  assign pipeline_en = cnt_en;
  assign s_tready = m_tready; // simple flow-through for now

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      sample_cnt <= '0;
    else if (cnt_en)
      sample_cnt <= sample_cnt + 1;
  end

  // ---- Delayed sample counters for each stage (to match data latency of 4 cycles per stage) ----
  logic [FFT_STAGES-1:0] sample_cnt_stage [0:FFT_STAGES-1];
  logic [FFT_STAGES-1:0] sample_cnt_reg1 [1:FFT_STAGES-1];
  logic [FFT_STAGES-1:0] sample_cnt_reg2 [1:FFT_STAGES-1];

  assign sample_cnt_stage[0] = sample_cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int i = 1; i < FFT_STAGES; i++) begin
        sample_cnt_reg1[i] <= '0;
        sample_cnt_reg2[i] <= '0;
      end
    end else if (cnt_en) begin
      for (int i = 1; i < FFT_STAGES; i++) begin
        sample_cnt_reg1[i] <= sample_cnt_stage[i-1];
        sample_cnt_reg2[i] <= sample_cnt_reg1[i];
      end
    end
  end

  genvar cs;
  generate
    for (cs = 1; cs < FFT_STAGES; cs++) begin : gen_sample_cnt_stage
      assign sample_cnt_stage[cs] = sample_cnt_reg2[cs];
    end
  endgenerate

  // ---- Extract input components ----
  logic signed [INTER_W-1:0] in_re, in_im;
  assign in_re = s_tdata[INTER_W-1:0];
  assign in_im = s_tdata[AXIS_CORE_W-1:INTER_W];

  // ---- Inter-stage wires ----
  logic signed [INTER_W-1:0] stage_re [0:FFT_STAGES];
  logic signed [INTER_W-1:0] stage_im [0:FFT_STAGES];
  logic                      stage_valid [0:FFT_STAGES];

  assign stage_re[0]    = in_re;
  assign stage_im[0]    = in_im;
  assign stage_valid[0] = pipeline_en;

  // ---- Structurally Instantiate 6 SDF Stages ----
  genvar s;
  generate
    for (s = 0; s < FFT_STAGES; s++) begin : gen_sdf_stage
      sdf_stage #(
        .STAGE       (s),
        .DELAY_DEPTH (FFT_N / (2**(s+1)))
      ) u_stage (
        .clk       (clk),
        .rst_n     (rst_n),
        .en        (stage_valid[s]),
        .cnt       (sample_cnt_stage[s]),
        .ifft_mode (ifft_mode),
        .din_re    (stage_re[s]),
        .din_im    (stage_im[s]),
        .dout_re   (stage_re[s+1]),
        .dout_im   (stage_im[s+1]),
        .dout_valid(stage_valid[s+1])
      );
    end
  endgenerate

  // ---- IFFT scaling: divide by N (right shift by 6) ----
  // Register the shift output to break the combinational path
  logic signed [INTER_W-1:0] out_re, out_im;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_re <= '0;
      out_im <= '0;
    end else begin
      out_re <= ifft_mode ? (stage_re[FFT_STAGES] >>> FFT_STAGES) : stage_re[FFT_STAGES];
      out_im <= ifft_mode ? (stage_im[FFT_STAGES] >>> FFT_STAGES) : stage_im[FFT_STAGES];
    end
  end

  // ---- Output registration ----
  logic [AXIS_CORE_W-1:0] out_data_r;
  logic                    out_valid_r;
  logic                    out_last_r;

  // TLAST pipeline delay (match IFFT latency: 6 stages * 5 cycles + 2 output regs = 32 cycles)
  logic [31:0] tlast_pipe;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_data_r  <= '0;
      out_valid_r <= 1'b0;
      tlast_pipe  <= '0;
    end else begin
      out_data_r  <= {out_im, out_re};
      out_valid_r <= stage_valid[FFT_STAGES];
      // Shift TLAST through pipeline
      tlast_pipe  <= {tlast_pipe[30:0], s_tlast & cnt_en};
    end
  end

  assign out_last_r = tlast_pipe[31];

  assign m_tdata  = out_data_r;
  assign m_tvalid = out_valid_r;
  assign m_tlast  = out_last_r;

endmodule
