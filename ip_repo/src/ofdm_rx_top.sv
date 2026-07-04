`timescale 1ns / 1ps

module ofdm_rx_top (
    // 100 MHz System Clock Domain (AXI-Stream Bus)
    input  logic        clk_sys,
    input  logic        reset_sys_n,
    
    // Config Interface (Synchronized externally or static)
    input  logic [1:0]  mod_type,    // 00: BPSK, 01: QPSK, 10: 16-QAM
    input  logic [1:0]  cp_len,      // 00: 4, 01: 8, 10: 16
    
    // AXI-Stream Input (From Channel/ADC)
    input  logic [7:0]  s_axis_tdata,
    input  logic        s_axis_tvalid,
    output logic        s_axis_tready,
    
    // 300 MHz DSP Clock Domain
    input  logic        clk_dsp,
    input  logic        reset_dsp_n,
    
    // AXI-Stream Output (To MAC/CPU)
    output logic [7:0]  m_axis_tdata,
    output logic        m_axis_tvalid,
    input  logic        m_axis_tready
);

    // ==========================================
    // 1. Input Skid Buffer & CDC (100MHz -> 300MHz)
    // ==========================================
    logic [7:0] skid_in_tdata;
    logic       skid_in_tvalid;
    logic       skid_in_tready;
    
    skid_buffer #(.DATA_W(8)) u_skid_in (
        .clk(clk_sys),
        .rst_n(reset_sys_n),
        .s_tdata(s_axis_tdata),
        .s_tvalid(s_axis_tvalid),
        .s_tready(s_axis_tready),
        .s_tlast(1'b0),
        .m_tdata(skid_in_tdata),
        .m_tvalid(skid_in_tvalid),
        .m_tready(skid_in_tready),
        .m_tlast()
    );

    logic [7:0] dsp_in_tdata;
    logic       dsp_in_tvalid;
    logic       dsp_in_tready;

    logic cdc_in_valid;
    logic cdc_in_ready;

    async_fifo_cdc #(.DATA_W(8), .DEPTH(16)) u_cdc_in (
        .clk_wr(clk_sys),
        .rst_wr_n(reset_sys_n),
        .wr_valid(skid_in_tvalid),
        .wr_ready(skid_in_tready),
        .wr_data(skid_in_tdata),
        .clk_rd(clk_dsp),
        .rst_rd_n(reset_dsp_n),
        .rd_valid(cdc_in_valid),
        .rd_ready(cdc_in_ready),
        .rd_data(dsp_in_tdata)
    );
    
    assign dsp_in_tvalid = cdc_in_valid;
    assign cdc_in_ready = dsp_in_tready;

    // Expand 8-bit input to 24-bit (12-bit I, 12-bit Q)
    logic [23:0] expanded_tdata;
    assign expanded_tdata = {dsp_in_tdata[7:4], 8'd0, dsp_in_tdata[3:0], 8'd0};

    // ==========================================
    // 2. RX FIR Filter (Matched Filter)
    // ==========================================
    logic [23:0] fir_tdata;
    logic        fir_tvalid;
    logic        fir_tready;

    transposed_fir u_rx_fir (
        .clk(clk_dsp),
        .rst_n(reset_dsp_n),
        .fir_sel(2'b00), // Default RX filter
        .s_tdata(expanded_tdata),
        .s_tvalid(dsp_in_tvalid),
        .s_tready(dsp_in_tready),
        .s_tlast(1'b0),
        .m_tdata(fir_tdata),
        .m_tvalid(fir_tvalid),
        .m_tready(fir_tready),
        .m_tlast()
    );

    // ==========================================
    // 3. Packet Detection & Synchronization
    // ==========================================
    logic        packet_detected;
    logic        symbol_boundary;
    logic [23:0] cfo_phase_est;

    rx_schmidl_cox u_sync (
        .clk(clk_dsp),
        .reset_n(reset_dsp_n),
        .detection_threshold(32'd100000), // Configurable threshold
        .s_axis_tdata(fir_tdata),
        .s_axis_tvalid(fir_tvalid),
        .packet_detected(packet_detected),
        .symbol_boundary(symbol_boundary),
        .cfo_phase_est(cfo_phase_est)
    );

    // ==========================================
    // 3.5 CFO Phase Rotator
    // ==========================================
    logic [23:0] rot_tdata;
    logic        rot_tvalid;
    logic        rot_tready;

    rx_cfo_rotator u_rotator (
        .clk(clk_dsp),
        .reset_n(reset_dsp_n),
        .cfo_phase_est(cfo_phase_est),
        .s_axis_tdata(fir_tdata),
        .s_axis_tvalid(fir_tvalid),
        .s_axis_tready(fir_tready),
        .m_axis_tdata(rot_tdata),
        .m_axis_tvalid(rot_tvalid),
        .m_axis_tready(rot_tready)
    );

    // ==========================================
    // 4. Cyclic Prefix Removal
    // ==========================================
    logic [23:0] cp_tdata;
    logic        cp_tvalid;
    logic        cp_tlast;
    logic        cp_tready;

    cp_removal u_cp_removal (
        .clk(clk_dsp),
        .reset_n(reset_dsp_n),
        .cp_len(cp_len),
        .s_axis_tdata(rot_tdata),
        .s_axis_tvalid(rot_tvalid && packet_detected), // Gated by packet detect
        .s_axis_tlast(1'b0), 
        .s_axis_tready(rot_tready),
        .m_axis_tdata(cp_tdata),
        .m_axis_tvalid(cp_tvalid),
        .m_axis_tlast(cp_tlast),
        .m_axis_tready(cp_tready)
    );

    // ==========================================
    // 5. 64-Point FFT (ifft_mode = 0)
    // ==========================================
    logic [23:0] fft_tdata;
    logic        fft_tvalid;
    logic        fft_tlast;
    logic        fft_tready;

    fft_64pt u_fft (
        .clk(clk_dsp),
        .rst_n(reset_dsp_n),
        .ifft_mode(1'b0),  // 0 = FFT mode for Receiver
        .s_tdata(cp_tdata),
        .s_tvalid(cp_tvalid),
        .s_tlast(cp_tlast),
        .s_tready(cp_tready),
        .m_tdata(fft_tdata),
        .m_tvalid(fft_tvalid),
        .m_tlast(fft_tlast),
        .m_tready(fft_tready)
    );

    // ==========================================
    // 5.5 Channel Equalizer
    // ==========================================
    logic [23:0] eq_tdata;
    logic        eq_tvalid;
    logic        eq_tlast;
    logic        eq_tready;
    
    // We assume the first symbol out of the FFT is the LTF
    logic is_ltf_symbol;
    always_ff @(posedge clk_dsp or negedge reset_dsp_n) begin
        if (!reset_dsp_n) begin
            is_ltf_symbol <= 1'b0;
        end else if (symbol_boundary) begin
            is_ltf_symbol <= 1'b1;
        end else if (fft_tlast && fft_tvalid) begin
            is_ltf_symbol <= 1'b0;
        end
    end

    rx_channel_equalizer u_equalizer (
        .clk(clk_dsp),
        .reset_n(reset_dsp_n),
        .s_axis_tdata(fft_tdata),
        .s_axis_tvalid(fft_tvalid),
        .s_axis_tlast(fft_tlast),
        .s_axis_tready(fft_tready),
        .is_ltf_symbol(is_ltf_symbol),
        .m_axis_tdata(eq_tdata),
        .m_axis_tvalid(eq_tvalid),
        .m_axis_tlast(eq_tlast),
        .m_axis_tready(eq_tready)
    );

    // ==========================================
    // 6. QAM Demapper
    // ==========================================
    logic [7:0] demapper_tdata;
    logic       demapper_tvalid;
    logic       demapper_tready;

    qam_demapper u_demapper (
        .clk(clk_dsp),
        .reset_n(reset_dsp_n),
        .mod_type(mod_type),
        .s_axis_tdata_real(eq_tdata[23:12]),
        .s_axis_tdata_imag(eq_tdata[11:0]),
        .s_axis_tvalid(eq_tvalid),
        .s_axis_tready(eq_tready),
        .m_axis_tdata(demapper_tdata),
        .m_axis_tvalid(demapper_tvalid),
        .m_axis_tready(demapper_tready)
    );

    // ==========================================
    // 6. Output CDC (300MHz -> 100MHz) & Skid
    // ==========================================
    logic [7:0] sys_out_tdata;
    logic       sys_out_tvalid;
    logic       sys_out_tready;

    logic cdc_out_valid;
    logic cdc_out_ready;

    async_fifo_cdc #(.DATA_W(8), .DEPTH(16)) u_cdc_out (
        .clk_wr(clk_dsp),
        .rst_wr_n(reset_dsp_n),
        .wr_valid(demapper_tvalid),
        .wr_ready(demapper_tready),
        .wr_data(demapper_tdata),
        .clk_rd(clk_sys),
        .rst_rd_n(reset_sys_n),
        .rd_valid(cdc_out_valid),
        .rd_ready(cdc_out_ready),
        .rd_data(sys_out_tdata)
    );
    
    assign sys_out_tvalid = cdc_out_valid;
    assign cdc_out_ready = sys_out_tready;

    skid_buffer #(.DATA_W(8)) u_skid_out (
        .clk(clk_sys),
        .rst_n(reset_sys_n),
        .s_tdata(sys_out_tdata),
        .s_tvalid(sys_out_tvalid),
        .s_tready(sys_out_tready),
        .s_tlast(1'b0),
        .m_tdata(m_axis_tdata),
        .m_tvalid(m_axis_tvalid),
        .m_tready(m_axis_tready)
    );

endmodule
