`timescale 1ns / 1ps

// ============================================================================
// ofdm_transceiver_top.sv — Complete Real-World OFDM Transceiver
// Instantiates the Transmitter (TX) and Receiver (RX) cores.
// Supports loopback testing and real-world deployment.
// ============================================================================
module ofdm_transceiver_top (
    // ---- Clocks & Reset ----
    input  logic        clk_sys,       // System bus clock (100 MHz)
    input  logic        clk_core,      // DSP core clock (300 MHz)
    input  logic        rst_sys_n,     // Async reset (sys domain)
    input  logic        rst_core_n,    // Async reset (core domain)

    // ---- Configuration (static, synchronized externally) ----
    input  logic [1:0]  mod_sel,       // Modulation: 00=BPSK, 01=QPSK, 10=16QAM
    input  logic [1:0]  cp_sel,        // CP length: 00=4, 01=8, 10=16
    input  logic [1:0]  fir_sel,       // FIR coefficient set

    // ==========================================
    // TRANSMITTER INTERFACE
    // ==========================================
    // Raw Data In (100 MHz)
    input  logic [7:0]  tx_s_axis_tdata,
    input  logic        tx_s_axis_tvalid,
    output logic        tx_s_axis_tready,
    input  logic        tx_s_axis_tlast,

    // Radio Wave Out (100 MHz)
    output logic [7:0]  tx_m_axis_tdata,
    output logic        tx_m_axis_tvalid,
    input  logic        tx_m_axis_tready,
    output logic        tx_m_axis_tlast,

    // ==========================================
    // RECEIVER INTERFACE
    // ==========================================
    // Radio Wave In (100 MHz)
    input  logic [7:0]  rx_s_axis_tdata,
    input  logic        rx_s_axis_tvalid,
    output logic        rx_s_axis_tready,

    // Raw Data Out (100 MHz)
    output logic [7:0]  rx_m_axis_tdata,
    output logic        rx_m_axis_tvalid,
    input  logic        rx_m_axis_tready
);

    // ==========================================
    // Transmitter Core
    // ==========================================
    ofdm_tx_top u_tx (
        .clk_sys(clk_sys),
        .clk_core(clk_core),
        .rst_sys_n(rst_sys_n),
        .rst_core_n(rst_core_n),
        
        .mod_sel(mod_sel),
        .cp_sel(cp_sel),
        .ifft_mode(1'b1), // 1 = TX mode
        .fir_sel(fir_sel),
        
        .s_axis_tdata(tx_s_axis_tdata),
        .s_axis_tvalid(tx_s_axis_tvalid),
        .s_axis_tready(tx_s_axis_tready),
        .s_axis_tlast(tx_s_axis_tlast),
        
        .m_axis_tdata(tx_m_axis_tdata),
        .m_axis_tvalid(tx_m_axis_tvalid),
        .m_axis_tready(tx_m_axis_tready),
        .m_axis_tlast(tx_m_axis_tlast)
    );

    // ==========================================
    // Receiver Core
    // ==========================================
    ofdm_rx_top u_rx (
        .clk_sys(clk_sys),
        .reset_sys_n(rst_sys_n),
        .clk_dsp(clk_core),
        .reset_dsp_n(rst_core_n),
        
        .mod_type(mod_sel),
        .cp_len(cp_sel),
        
        .s_axis_tdata(rx_s_axis_tdata),
        .s_axis_tvalid(rx_s_axis_tvalid),
        .s_axis_tready(rx_s_axis_tready),
        
        .m_axis_tdata(rx_m_axis_tdata),
        .m_axis_tvalid(rx_m_axis_tvalid),
        .m_axis_tready(rx_m_axis_tready)
    );

endmodule
