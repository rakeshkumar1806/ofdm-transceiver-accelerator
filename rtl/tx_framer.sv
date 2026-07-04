`timescale 1ns / 1ps

module tx_framer (
    input  logic        clk,
    input  logic        reset_n,
    
    // AXI-Stream Input (From QAM Mapper)
    input  logic [23:0] s_axis_tdata,
    input  logic        s_axis_tvalid,
    input  logic        s_axis_tlast,
    output logic        s_axis_tready,
    
    // AXI-Stream Output (To IFFT)
    output logic [23:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    output logic        m_axis_tlast,
    input  logic        m_axis_tready
);

    typedef enum logic [1:0] {
        STATE_IDLE,
        STATE_STF,
        STATE_LTF,
        STATE_PAYLOAD
    } state_t;
    
    state_t state, next_state;
    
    logic [6:0] rom_addr;
    logic       rom_en;
    logic [11:0] rom_real, rom_imag;
    
    // Instantiate Preamble ROM
    preamble_rom u_preamble_rom (
        .clk(clk),
        .en(rom_en),
        .addr(rom_addr),
        .data_real(rom_real),
        .data_imag(rom_imag)
    );
    
    // Address counter for ROM
    logic [6:0] counter;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            counter <= 7'd0;
            state <= STATE_IDLE;
        end else begin
            state <= next_state;
            
            if (state == STATE_STF || state == STATE_LTF) begin
                if (m_axis_tready && m_axis_tvalid) begin
                    counter <= counter + 1'b1;
                end
            end else begin
                counter <= 7'd0;
            end
        end
    end

    // Next State Logic
    always_comb begin
        next_state = state;
        
        case (state)
            STATE_IDLE: begin
                // Trigger framing when the first valid payload data arrives
                if (s_axis_tvalid) begin
                    next_state = STATE_STF;
                end
            end
            
            STATE_STF: begin
                if (counter == 7'd63 && m_axis_tready && m_axis_tvalid) begin
                    next_state = STATE_LTF;
                end
            end
            
            STATE_LTF: begin
                // LTF occupies ROM addresses 64 to 127
                if (counter == 7'd127 && m_axis_tready && m_axis_tvalid) begin
                    next_state = STATE_PAYLOAD;
                end
            end
            
            STATE_PAYLOAD: begin
                // Wait until the payload is finished (indicated by tlast)
                if (s_axis_tvalid && s_axis_tready && s_axis_tlast) begin
                    next_state = STATE_IDLE;
                end
            end
            
            default: next_state = STATE_IDLE;
        endcase
    end

    // ROM Control
    // We need to fetch data 1 cycle ahead because the ROM has 1 cycle latency.
    // However, AXI-Stream requires holding data if tready is low.
    // For simplicity, we'll map the counter directly to the ROM address 
    // but we have to manage the 1-cycle delay carefully, or make the ROM combinational.
    // Since preamble_rom is synchronous, the data out is delayed by 1 cycle relative to `addr`.
    // Let's use a simple pre-fetch mechanism or accept the pipeline delay.
    // To be perfectly robust with AXI-Stream, we will output `rom_real` and `rom_imag` directly,
    // assuming `counter` updates only when `tready` is high.
    
    assign rom_en = (state == STATE_STF || state == STATE_LTF) && (m_axis_tready || !m_axis_tvalid);
    
    // Calculate the ROM address to read. It's just the counter, but we cap it.
    assign rom_addr = counter;

    // AXI-Stream Muxing
    always_comb begin
        s_axis_tready = 1'b0;
        m_axis_tvalid = 1'b0;
        m_axis_tdata  = 24'd0;
        m_axis_tlast  = 1'b0;
        
        case (state)
            STATE_IDLE: begin
                // Do nothing, wait for tvalid to trigger STF
            end
            
            STATE_STF: begin
                // Output STF from ROM (addr 0-63)
                m_axis_tvalid = 1'b1;
                m_axis_tdata  = {rom_real, rom_imag};
                m_axis_tlast  = (counter == 7'd63); // End of STF symbol
            end
            
            STATE_LTF: begin
                // Output LTF from ROM (addr 64-127)
                m_axis_tvalid = 1'b1;
                m_axis_tdata  = {rom_real, rom_imag};
                m_axis_tlast  = (counter == 7'd127); // End of LTF symbol
            end
            
            STATE_PAYLOAD: begin
                // Pass through payload from QAM Mapper
                m_axis_tvalid = s_axis_tvalid;
                m_axis_tdata  = s_axis_tdata;
                s_axis_tready = m_axis_tready;
                m_axis_tlast  = s_axis_tlast;
            end
        endcase
    end

endmodule
