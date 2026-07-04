`timescale 1ns / 1ps

module qam_demapper (
    input  logic        clk,
    input  logic        reset_n,
    
    // Control interface
    input  logic [1:0]  mod_type,      // 00: BPSK, 01: QPSK, 10: 16-QAM
    
    // AXI-Stream Input (From FFT)
    input  logic [11:0] s_axis_tdata_real,
    input  logic [11:0] s_axis_tdata_imag,
    input  logic        s_axis_tvalid,
    output logic        s_axis_tready,
    
    // AXI-Stream Output (Demapped Bits)
    output logic [7:0]  m_axis_tdata,
    output logic        m_axis_tvalid,
    input  logic        m_axis_tready
);

    // Hard-decision thresholds (Assuming normalized inputs from FFT)
    // In a real system, an equalizer would normalize the constellation 
    // before it reaches this demapper.
    
    logic [7:0] demapped_bits;
    logic       valid_out;
    
    // Slicing logic
    always_comb begin
        demapped_bits = 8'h00;
        
        case (mod_type)
            2'b00: begin // BPSK
                // MSB is the sign bit. If positive (MSB=0), bit is 1. If negative (MSB=1), bit is 0.
                demapped_bits[0] = ~s_axis_tdata_real[11]; 
            end
            
            2'b01: begin // QPSK
                // Map I and Q signs to 2 bits
                demapped_bits[0] = ~s_axis_tdata_imag[11];
                demapped_bits[1] = ~s_axis_tdata_real[11];
            end
            
            2'b10: begin // 16-QAM
                // I channel (2 bits)
                demapped_bits[3] = ~s_axis_tdata_real[11];
                demapped_bits[2] = (s_axis_tdata_real[11] ? (s_axis_tdata_real > -12'sd1024) : (s_axis_tdata_real < 12'sd1024));
                
                // Q channel (2 bits)
                demapped_bits[1] = ~s_axis_tdata_imag[11];
                demapped_bits[0] = (s_axis_tdata_imag[11] ? (s_axis_tdata_imag > -12'sd1024) : (s_axis_tdata_imag < 12'sd1024));
            end
            
            default: demapped_bits = 8'h00;
        endcase
    end

    // Output Registers (Skid Buffer style for timing closure)
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            m_axis_tdata  <= 8'h00;
            m_axis_tvalid <= 1'b0;
        end else if (m_axis_tready || !m_axis_tvalid) begin
            m_axis_tdata  <= demapped_bits;
            m_axis_tvalid <= s_axis_tvalid;
        end
    end
    
    assign s_axis_tready = m_axis_tready || !m_axis_tvalid;

endmodule
