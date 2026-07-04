`timescale 1ns / 1ps

module cp_removal (
    input  logic        clk,
    input  logic        reset_n,
    
    // Control interface
    input  logic [1:0]  cp_len,        // 00: 4 samples, 01: 8 samples, 10: 16 samples
    
    // AXI-Stream Input (From FIR Filter)
    input  logic [23:0] s_axis_tdata,
    input  logic        s_axis_tvalid,
    input  logic        s_axis_tlast,
    output logic        s_axis_tready,
    
    // AXI-Stream Output (To FFT)
    output logic [23:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    output logic        m_axis_tlast,
    input  logic        m_axis_tready
);

    logic [7:0] cp_size;
    logic [7:0] sample_count;
    
    typedef enum logic [1:0] {
        IDLE,
        DROP_CP,
        PASS_PAYLOAD
    } state_t;
    
    state_t state, next_state;

    // Decode CP length
    always_comb begin
        case (cp_len)
            2'b00: cp_size = 8'd4;
            2'b01: cp_size = 8'd8;
            2'b10: cp_size = 8'd16;
            default: cp_size = 8'd4;
        endcase
    end

    // State Machine
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state <= IDLE;
            sample_count <= 8'd0;
        end else begin
            state <= next_state;
            
            if (s_axis_tvalid && s_axis_tready) begin
                if (next_state == DROP_CP || next_state == PASS_PAYLOAD) begin
                    sample_count <= sample_count + 1'b1;
                end
            end
            
            if (state == PASS_PAYLOAD && sample_count == (cp_size + 8'd64 - 1) && s_axis_tvalid && s_axis_tready) begin
                sample_count <= 8'd0; // Reset for next symbol
            end else if (state == IDLE) begin
                sample_count <= 8'd0;
            end
        end
    end

    // Next State Logic
    always_comb begin
        next_state = state;
        
        case (state)
            IDLE: begin
                if (s_axis_tvalid) begin
                    next_state = DROP_CP;
                end
            end
            
            DROP_CP: begin
                if (s_axis_tvalid && s_axis_tready && sample_count == (cp_size - 1)) begin
                    next_state = PASS_PAYLOAD;
                end
            end
            
            PASS_PAYLOAD: begin
                if (s_axis_tvalid && s_axis_tready && sample_count == (cp_size + 8'd64 - 1)) begin
                    next_state = IDLE;
                end
            end
            
            default: next_state = IDLE;
        endcase
    end

    // Datapath
    assign s_axis_tready = (state == DROP_CP) ? 1'b1 : m_axis_tready; // Always ready during CP drop to consume data
    
    assign m_axis_tvalid = (state == PASS_PAYLOAD) ? s_axis_tvalid : 1'b0;
    assign m_axis_tdata  = s_axis_tdata;
    
    // Generate tlast on the 64th payload sample
    assign m_axis_tlast  = (state == PASS_PAYLOAD && sample_count == (cp_size + 8'd64 - 1)) ? s_axis_tvalid : 1'b0;

endmodule
