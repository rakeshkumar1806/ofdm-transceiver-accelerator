// ============================================================================
// ofdm_tx_top.sv — Top-Level OFDM Transmitter
// Dual-clock: clk_sys (100 MHz bus) ↔ clk_core (300 MHz DSP)
// Structural instantiation of full pipeline with CDC FIFOs
// ============================================================================
module ofdm_tx_top
  import pkg_ofdm::*;
(
  // ---- Clocks & Reset ----
  input  logic              clk_sys,       // System bus clock (100 MHz)
  input  logic              clk_core,      // DSP core clock (300 MHz)
  input  logic              rst_sys_n,     // Async reset (sys domain)
  input  logic              rst_core_n,    // Async reset (core domain)

  // ---- Configuration (static, synchronized externally) ----
  input  logic [1:0]        mod_sel,       // Modulation: BPSK/QPSK/16QAM
  input  logic [1:0]        cp_sel,        // CP length: 4/8/16
  input  logic              ifft_mode,     // Should be 1 for TX (IFFT)
  input  logic [1:0]        fir_sel,       // FIR coefficient set A/B/C

  // ---- Slave AXI4-Stream (clk_sys domain) ----
  input  logic [AXIS_IN_W-1:0]  s_axis_tdata,
  input  logic              s_axis_tvalid,
  output logic              s_axis_tready,
  input  logic              s_axis_tlast,

  // ---- Master AXI4-Stream (clk_sys domain) ----
  output logic [AXIS_IN_W-1:0]  m_axis_tdata,
  output logic              m_axis_tvalid,
  input  logic              m_axis_tready,
  output logic              m_axis_tlast
);

  // ========================================================================
  // Stage 0: Input Skid Buffer (clk_sys domain)
  // Fully registers inputs/outputs to guarantee boundary timing closure
  // ========================================================================
  logic [AXIS_IN_W-1:0] skid_in_tdata;
  logic                 skid_in_tvalid;
  logic                 skid_in_tready;
  logic                 skid_in_tlast;
  logic                 skid_in_sready_w;  // internal wire, NOT driving port

  skid_buffer #(
    .DATA_W (AXIS_IN_W)
  ) u_skid_in (
    .clk     (clk_sys),
    .rst_n   (rst_sys_n),
    .s_tdata (s_axis_tdata),
    .s_tvalid(s_axis_tvalid),
    .s_tready(skid_in_sready_w),  // intermediate wire, NOT the port
    .s_tlast (s_axis_tlast),
    .m_tdata (skid_in_tdata),
    .m_tvalid(skid_in_tvalid),
    .m_tready(skid_in_tready),
    .m_tlast (skid_in_tlast)
  );

  // ========================================================================
  // Stage 1: Input CDC FIFO (clk_sys → clk_core)
  // ========================================================================
  logic [AXIS_IN_W-1:0] cdc_in_data;
  logic                  cdc_in_valid;
  logic                  cdc_in_ready;
  logic                  cdc_in_tlast;

  async_fifo_cdc #(
    .DATA_W (AXIS_IN_W + 1),  // data + tlast
    .DEPTH  (CDC_DEPTH)
  ) u_cdc_input (
    .clk_wr   (clk_sys),
    .rst_wr_n (rst_sys_n),
    .wr_data  ({skid_in_tlast, skid_in_tdata}),
    .wr_valid (skid_in_tvalid),
    .wr_ready (skid_in_tready),
    .clk_rd   (clk_core),
    .rst_rd_n (rst_core_n),
    .rd_data  ({cdc_in_tlast, cdc_in_data}),
    .rd_valid (cdc_in_valid),
    .rd_ready (cdc_in_ready)
  );

  // ========================================================================
  // Stage 2: QAM Mapper (clk_core)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] qam_tdata;
  logic                    qam_tvalid;
  logic                    qam_tready;
  logic                    qam_tlast;

  qam_mapper u_qam_mapper (
    .clk       (clk_core),
    .rst_n     (rst_core_n),
    .mod_sel   (mod_sel),
    .s_tdata   (cdc_in_data[3:0]),
    .s_tvalid  (cdc_in_valid),
    .s_tready  (cdc_in_ready),
    .s_tlast   (cdc_in_tlast),
    .m_tdata   (qam_tdata),
    .m_tvalid  (qam_tvalid),
    .m_tready  (qam_tready),
    .m_tlast   (qam_tlast)
  );

  // ========================================================================
  // Stage 2.5: TX Framer (Preamble Insertion)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] framer_tdata;
  logic                    framer_tvalid;
  logic                    framer_tready;
  logic                    framer_tlast;

  tx_framer u_tx_framer (
    .clk       (clk_core),
    .reset_n   (rst_core_n),
    .s_axis_tdata   (qam_tdata),
    .s_axis_tvalid  (qam_tvalid),
    .s_axis_tready  (qam_tready),
    .s_axis_tlast   (qam_tlast),
    .m_axis_tdata   (framer_tdata),
    .m_axis_tvalid  (framer_tvalid),
    .m_axis_tready  (framer_tready),
    .m_axis_tlast   (framer_tlast)
  );

  // ========================================================================
  // Stage 3: Skid Buffer (pipeline isolation before IFFT)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] skid1_tdata;
  logic                    skid1_tvalid;
  logic                    skid1_tready;
  logic                    skid1_tlast;

  skid_buffer #(.DATA_W(AXIS_CORE_W)) u_skid_pre_fft (
    .clk       (clk_core),
    .rst_n     (rst_core_n),
    .s_tdata   (framer_tdata),
    .s_tvalid  (framer_tvalid),
    .s_tready  (framer_tready),
    .s_tlast   (framer_tlast),
    .m_tdata   (skid1_tdata),
    .m_tvalid  (skid1_tvalid),
    .m_tready  (skid1_tready),
    .m_tlast   (skid1_tlast)
  );

  // ========================================================================
  // Stage 4: 64-Point IFFT Core (clk_core)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] fft_tdata;
  logic                    fft_tvalid;
  logic                    fft_tready;
  logic                    fft_tlast;

  fft_64pt u_ifft (
    .clk       (clk_core),
    .rst_n     (rst_core_n),
    .ifft_mode (ifft_mode),
    .s_tdata   (skid1_tdata),
    .s_tvalid  (skid1_tvalid),
    .s_tready  (skid1_tready),
    .s_tlast   (skid1_tlast),
    .m_tdata   (fft_tdata),
    .m_tvalid  (fft_tvalid),
    .m_tready  (fft_tready),
    .m_tlast   (fft_tlast)
  );

  // ========================================================================
  // Stage 5: Cyclic Prefix Insertion (clk_core)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] cp_tdata;
  logic                    cp_tvalid;
  logic                    cp_tready;
  logic                    cp_tlast;

  cp_insertion u_cp (
    .clk       (clk_core),
    .rst_n     (rst_core_n),
    .cp_sel    (cp_sel),
    .s_tdata   (fft_tdata),
    .s_tvalid  (fft_tvalid),
    .s_tready  (fft_tready),
    .s_tlast   (fft_tlast),
    .m_tdata   (cp_tdata),
    .m_tvalid  (cp_tvalid),
    .m_tready  (cp_tready),
    .m_tlast   (cp_tlast)
  );

  logic [AXIS_CORE_W-1:0] cp_skid_tdata;
  logic                   cp_skid_tvalid;
  logic                   cp_skid_tready;
  logic                   cp_skid_tlast;

  skid_buffer #(.DATA_W(AXIS_CORE_W)) u_cp_skid (
    .clk     (clk_core),
    .rst_n   (rst_core_n),
    .s_tdata (cp_tdata),
    .s_tvalid(cp_tvalid),
    .s_tready(cp_tready),
    .s_tlast (cp_tlast),
    .m_tdata (cp_skid_tdata),
    .m_tvalid(cp_skid_tvalid),
    .m_tready(cp_skid_tready),
    .m_tlast (cp_skid_tlast)
  );

  // ========================================================================
  // Stage 6: Transposed FIR Pulse Shaping (clk_core)
  // ========================================================================
  logic [AXIS_CORE_W-1:0] fir_tdata;
  logic                    fir_tvalid;
  logic                    fir_tready;
  logic                    fir_tlast;

  transposed_fir u_fir (
    .clk       (clk_core),
    .rst_n     (rst_core_n),
    .fir_sel   (fir_sel),
    .s_tdata   (cp_skid_tdata),
    .s_tvalid  (cp_skid_tvalid),
    .s_tready  (cp_skid_tready),
    .s_tlast   (cp_skid_tlast),
    .m_tdata   (fir_tdata),
    .m_tvalid  (fir_tvalid),
    .m_tready  (fir_tready),
    .m_tlast   (fir_tlast)
  );

  // ========================================================================
  // Stage 7: Output Truncation (24-bit → 8-bit) + Skid Buffer
  // ========================================================================
  logic signed [INTER_W-1:0] trunc_re, trunc_im;
  logic [AXIS_IN_W-1:0]      trunc_data;

  assign trunc_re = fir_tdata[INTER_W-1:0];
  assign trunc_im = fir_tdata[AXIS_CORE_W-1:INTER_W];

  // Saturate 12-bit → 4-bit (Q1.3)
  logic signed [COMP_W-1:0] sat_re, sat_im;

  always_comb begin
    // Saturate real component
    if (trunc_re > 12'sd7)
      sat_re = 4'sd7;
    else if (trunc_re < -12'sd8)
      sat_re = -4'sd8;
    else
      sat_re = trunc_re[COMP_W-1:0];

    // Saturate imaginary component
    if (trunc_im > 12'sd7)
      sat_im = 4'sd7;
    else if (trunc_im < -12'sd8)
      sat_im = -4'sd8;
    else
      sat_im = trunc_im[COMP_W-1:0];
  end

  assign trunc_data = {sat_im, sat_re};

  // ========================================================================
  // Stage 7.5: Truncation Skid Buffer (clk_core domain)
  // Decouples the combinational backpressure path between CDC FIFO and FIR filter
  // ========================================================================
  logic [AXIS_IN_W-1:0] trunc_skid_tdata;
  logic                 trunc_skid_tvalid;
  logic                 trunc_skid_tready;
  logic                 trunc_skid_tlast;

  skid_buffer #(
    .DATA_W (AXIS_IN_W)
  ) u_trunc_skid (
    .clk     (clk_core),
    .rst_n   (rst_core_n),
    .s_tdata (trunc_data),
    .s_tvalid(fir_tvalid),
    .s_tready(fir_tready),
    .s_tlast (fir_tlast),
    .m_tdata (trunc_skid_tdata),
    .m_tvalid(trunc_skid_tvalid),
    .m_tready(trunc_skid_tready),
    .m_tlast (trunc_skid_tlast)
  );

  // ========================================================================
  // Stage 8: Output CDC FIFO (clk_core → clk_sys)
  // ========================================================================
  logic [AXIS_IN_W-1:0] fifo_rd_data;
  logic                 fifo_rd_valid;
  logic                 fifo_rd_ready;
  logic                 fifo_rd_last;

  async_fifo_cdc #(
    .DATA_W (AXIS_IN_W + 1),  // data + tlast
    .DEPTH  (CDC_DEPTH)
  ) u_cdc_output (
    .clk_wr   (clk_core),
    .rst_wr_n (rst_core_n),
    .wr_data  ({trunc_skid_tlast, trunc_skid_tdata}),
    .wr_valid (trunc_skid_tvalid),
    .wr_ready (trunc_skid_tready),
    .clk_rd   (clk_sys),
    .rst_rd_n (rst_sys_n),
    .rd_data  ({fifo_rd_last, fifo_rd_data}),
    .rd_valid (fifo_rd_valid),
    .rd_ready (fifo_rd_ready)
  );

  // ========================================================================
  // Stage 9: Output Skid Buffer for CDC decoupling
  // ========================================================================
  logic [AXIS_IN_W-1:0] skid_out_tdata_w;
  logic                 skid_out_tvalid_w;
  logic                 skid_out_tlast_w;

  skid_buffer #(
    .DATA_W (AXIS_IN_W)
  ) u_skid_out (
    .clk     (clk_sys),
    .rst_n   (rst_sys_n),
    .s_tdata (fifo_rd_data),
    .s_tvalid(fifo_rd_valid),
    .s_tready(fifo_rd_ready),
    .s_tlast (fifo_rd_last),
    .m_tdata (skid_out_tdata_w),   // intermediate wire, NOT the port
    .m_tvalid(skid_out_tvalid_w),  // intermediate wire, NOT the port
    .m_tready(m_axis_tready),
    .m_tlast (skid_out_tlast_w)    // intermediate wire, NOT the port
  );

  // ========================================================================
  // Stage 10: Dedicated IOB Output Registers (clk_sys domain)
  // These registers have EXACTLY ONE fanout — the I/O pad.
  // This guarantees Vivado can pack them into the IOB cell.
  // Pure wire assigns to ports — zero combinational logic.
  // ========================================================================
  logic [AXIS_IN_W-1:0] iob_tdata_r;
  logic                 iob_tvalid_r;
  logic                 iob_tlast_r;
  logic                 iob_sready_r;

  always_ff @(posedge clk_sys or negedge rst_sys_n) begin
    if (!rst_sys_n) begin
      iob_tdata_r  <= '0;
      iob_tvalid_r <= 1'b0;
      iob_tlast_r  <= 1'b0;
      iob_sready_r <= 1'b1;
    end else begin
      iob_tdata_r  <= skid_out_tdata_w;
      iob_tvalid_r <= skid_out_tvalid_w;
      iob_tlast_r  <= skid_out_tlast_w;
      iob_sready_r <= skid_in_sready_w;
    end
  end

  // Pure wire assigns — no LUTs, no muxes, no gates
  assign m_axis_tdata  = iob_tdata_r;
  assign m_axis_tvalid = iob_tvalid_r;
  assign m_axis_tlast  = iob_tlast_r;
  assign s_axis_tready = iob_sready_r;

endmodule
