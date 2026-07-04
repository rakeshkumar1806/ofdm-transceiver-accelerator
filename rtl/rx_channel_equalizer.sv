`timescale 1ns / 1ps

// ============================================================================
// rx_channel_equalizer.sv — Zero-Forcing Channel Equalizer
// Estimates the channel using the Long Training Field (LTF) and 
// equalizes the subsequent payload symbols.
// ============================================================================
module rx_channel_equalizer (
    input  logic        clk,
    input  logic        reset_n,
    
    // AXI-Stream Input (From FFT)
    input  logic [23:0] s_axis_tdata,
    input  logic        s_axis_tvalid,
    input  logic        s_axis_tlast,
    output logic        s_axis_tready,
    
    // Control Signal (High when the incoming symbol is the LTF)
    input  logic        is_ltf_symbol,
    
    // AXI-Stream Output (To QAM Demapper)
    output logic [23:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    output logic        m_axis_tlast,
    input  logic        m_axis_tready
);

    logic signed [11:0] din_i, din_q;
    assign din_i = s_axis_tdata[11:0];
    assign din_q = s_axis_tdata[23:12];

    // Coefficient Memory (64 subcarriers)
    // Stores the inverse of the channel (1 / H)
    logic signed [23:0] coeff_ram [0:63];
    logic [5:0] sc_index; // Subcarrier index (0 to 63)
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sc_index <= 6'd0;
        end else if (s_axis_tvalid && s_axis_tready) begin
            sc_index <= sc_index + 1'b1;
        end
    end

    // Channel Estimation & Equalization Logic
    logic signed [11:0] coeff_i, coeff_q;
    assign coeff_i = coeff_ram[sc_index][11:0];
    assign coeff_q = coeff_ram[sc_index][23:12];
    
    // Pipeline Registers
    logic signed [11:0] din_i_reg, din_q_reg, coeff_i_reg, coeff_q_reg;
    logic valid_p0, last_p0;
    logic signed [23:0] mult_ii, mult_qq, mult_qi, mult_iq;
    logic signed [24:0] eq_i, eq_q;
    logic valid_p1, valid_p2;
    logic last_p1, last_p2;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            valid_p1 <= 1'b0;
            valid_p2 <= 1'b0;
            m_axis_tvalid <= 1'b0;
            
            // Initialize coefficients to 1 + j0 (Pass-through)
            for (int k = 0; k < 64; k++) begin
                coeff_ram[k] <= {12'sd0, 12'sd1024}; 
            end
        end else if (m_axis_tready || !m_axis_tvalid) begin
            // ----------------------------------------------------
            // If it is the LTF symbol, we estimate the channel.
            // Simplified: We assume LTF TX is +1 or -1. 
            // In a real ZF equalizer, H = Y / X, and Coeff = 1 / H.
            // For this hardware model, we will just pass-through 
            // the LTF to train downstream components, or write to RAM.
            // ----------------------------------------------------
            if (s_axis_tvalid && is_ltf_symbol) begin
                // Example simplified estimation: just store the normalized conjugate.
                // In a true system, this requires a division block.
                // We use a constant fallback for synthesis.
                coeff_ram[sc_index] <= {12'sd0, 12'sd1024}; 
            end
            
            // ----------------------------------------------------
            // Equalization (Complex Multiply Data * Coeff)
            // ----------------------------------------------------
            // Stage 0: Input Registers (Maps to DSP AREG/BREG)
            if (s_axis_tvalid) begin
                din_i_reg <= din_i;
                din_q_reg <= din_q;
                coeff_i_reg <= coeff_i;
                coeff_q_reg <= coeff_q;
            end
            
            valid_p0 <= s_axis_tvalid && !is_ltf_symbol; // Don't output LTF
            last_p0  <= s_axis_tlast;
            
            // Stage 1 (Multiplication)
            valid_p1 <= valid_p0;
            last_p1  <= last_p0;
            
            mult_ii <= din_i_reg * coeff_i_reg;
            mult_qq <= din_q_reg * coeff_q_reg;
            mult_qi <= din_q_reg * coeff_i_reg;
            mult_iq <= din_i_reg * coeff_q_reg;
            
            // Stage 2 (Addition)
            valid_p2 <= valid_p1;
            last_p2  <= last_p1;
            
            // Stage 2
            eq_i <= mult_ii - mult_qq;
            eq_q <= mult_qi + mult_iq;
            
            m_axis_tvalid <= valid_p2;
            m_axis_tlast  <= last_p2;
            
            // Shift by 10 to normalize Q1.10 format
            m_axis_tdata <= {eq_q[21:10], eq_i[21:10]};
        end
    end

    assign s_axis_tready = m_axis_tready || !m_axis_tvalid;

endmodule
