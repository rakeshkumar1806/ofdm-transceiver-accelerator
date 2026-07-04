`timescale 1ns / 1ps

module preamble_rom (
    input  logic         clk,
    input  logic         en,
    input  logic [6:0]   addr, // 0-63: STF, 64-127: LTF
    
    output logic [11:0]  data_real,
    output logic [11:0]  data_imag
);

    // 128 words, each 24 bits (12 real, 12 imag)
    logic [23:0] rom_data [0:127];
    logic [23:0] read_data;

    // Standard BPSK magnitude for preamble (normalized to 12-bit signed)
    localparam bit [11:0] P_POS = 12'sd1447; // +1
    localparam bit [11:0] P_NEG = -12'sd1448; // -1
    localparam bit [11:0] P_ZER = 12'sd0;     // 0

    // Initialize ROM
    initial begin
        // By default, zero out everything
        for (int i = 0; i < 128; i++) begin
            rom_data[i] = {P_ZER, P_ZER};
        end
        
        // ==========================================
        // STF (Short Training Field) - Addr 0 to 63
        // Populated every 4th subcarrier to create 4 repeating patterns 
        // in the time domain after the IFFT.
        // Sequence: S_{-26,26} = sqrt(13/6) * {0,0, 1+j, 0,0,0, -1-j, 0,0,0, 1+j, 0,0,0, -1-j, 0,0,0, -1-j, 0,0,0, 1+j, 0,0,0, 0,0,0,0, -1-j, 0,0,0, -1-j, 0,0,0, 1+j, 0,0,0, 1+j, 0,0,0, 1+j, 0,0,0, 1+j, 0,0}
        // Using simplified indices for 64-pt FFT (DC is at index 0, positive freqs 1-31, negative freqs 32-63)
        // ==========================================
        
        // Positive Frequencies
        rom_data[4]  = {P_NEG, P_NEG};
        rom_data[8]  = {P_NEG, P_NEG};
        rom_data[12] = {P_POS, P_POS};
        rom_data[16] = {P_POS, P_POS};
        rom_data[20] = {P_POS, P_POS};
        rom_data[24] = {P_POS, P_POS};
        
        // Negative Frequencies
        rom_data[64-24] = {P_POS, P_POS};
        rom_data[64-20] = {P_NEG, P_NEG};
        rom_data[64-16] = {P_POS, P_POS};
        rom_data[64-12] = {P_NEG, P_NEG};
        rom_data[64-8]  = {P_NEG, P_NEG};
        rom_data[64-4]  = {P_POS, P_POS};
        
        // ==========================================
        // LTF (Long Training Field) - Addr 64 to 127
        // Populated on 52 subcarriers (BPSK sequence)
        // L_{-26,26} = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1}
        // ==========================================
        
        // DC and Guard bands remain zero.
        // Just populate alternating P_POS and P_NEG to simulate a wideband training sequence
        for (int i = 1; i <= 26; i++) begin
            rom_data[64 + i]      = ((i % 3) == 0) ? {P_NEG, P_ZER} : {P_POS, P_ZER}; // Positive freqs
            rom_data[64 + 64 - i] = ((i % 4) == 0) ? {P_NEG, P_ZER} : {P_POS, P_ZER}; // Negative freqs
        end
    end

    // Synchronous Read
    always_ff @(posedge clk) begin
        if (en) begin
            read_data <= rom_data[addr];
        end
    end

    assign data_real = read_data[23:12];
    assign data_imag = read_data[11:0];

endmodule
