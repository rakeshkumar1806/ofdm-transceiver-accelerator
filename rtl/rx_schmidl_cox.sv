`timescale 1ns / 1ps

// ============================================================================
// rx_schmidl_cox.sv — Packet Detection & Timing Recovery
// Uses the Schmidl & Cox sliding window autocorrelation algorithm.
// Delay D = 16 (Period of our STF). Window L = 32.
//
// PIPELINE FIX for 300 MHz:
//   Stage 1: Conjugate multiply (DSP48 AREG/BREG → MREG)
//   Stage 2: Accumulator add/sub (registered)
//   Stage 3: Truncation registered
//   Stage 4: Magnitude multiply I² (DSP48 AREG/BREG → MREG)
//   Stage 5: Magnitude multiply Q² + add (DSP48 PCIN cascade → PREG)
//   Stage 6: Threshold compare (registered)
// ============================================================================
module rx_schmidl_cox (
    input  logic        clk,
    input  logic        reset_n,
    
    // Config
    input  logic [31:0] detection_threshold,
    
    // AXI-Stream Input (From RX FIR Filter)
    input  logic [23:0] s_axis_tdata, // {12-bit Q, 12-bit I}
    input  logic        s_axis_tvalid,
    
    // Synchronization Outputs
    output logic        packet_detected,
    output logic        symbol_boundary, // Pulses high exactly at the start of LTF
    output logic [23:0] cfo_phase_est    // Phase angle of the correlation peak
);

    logic signed [11:0] din_i, din_q;
    assign din_i = s_axis_tdata[11:0];
    assign din_q = s_axis_tdata[23:12];

    // ==========================================
    // 1. Delay Line (D = 16)
    // ==========================================
    logic signed [11:0] delay_i [0:15];
    logic signed [11:0] delay_q [0:15];
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (int k = 0; k < 16; k++) begin
                delay_i[k] <= '0;
                delay_q[k] <= '0;
            end
        end else if (s_axis_tvalid) begin
            delay_i[0] <= din_i;
            delay_q[0] <= din_q;
            for (int k = 1; k < 16; k++) begin
                delay_i[k] <= delay_i[k-1];
                delay_q[k] <= delay_q[k-1];
            end
        end
    end

    logic signed [11:0] del_i, del_q;
    assign del_i = delay_i[15];
    assign del_q = delay_q[15];

    // ==========================================
    // 2. Complex Conjugate Multiplication (PIPELINE STAGE 1 & 2)
    // P = cur * conj(delayed)
    // ==========================================
    logic signed [11:0] din_i_reg, din_q_reg, del_i_reg, del_q_reg;
    logic s_axis_tvalid_reg1, s_axis_tvalid_reg2;
    
    always_ff @(posedge clk) begin
        if (s_axis_tvalid) begin
            din_i_reg <= din_i;
            din_q_reg <= din_q;
            del_i_reg <= del_i;
            del_q_reg <= del_q;
        end
    end
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            s_axis_tvalid_reg1 <= 1'b0;
            s_axis_tvalid_reg2 <= 1'b0;
        end else begin
            s_axis_tvalid_reg1 <= s_axis_tvalid;
            s_axis_tvalid_reg2 <= s_axis_tvalid_reg1;
        end
    end

    logic signed [23:0] mult_ii, mult_qq, mult_qi, mult_iq;
    
    // No reset on these — allows DSP48 MREG inference
    always_ff @(posedge clk) begin
        if (s_axis_tvalid_reg1) begin
            mult_ii <= din_i_reg * del_i_reg;
            mult_qq <= din_q_reg * del_q_reg;
            mult_qi <= din_q_reg * del_i_reg;
            mult_iq <= din_i_reg * del_q_reg;
        end
    end

    // PIPELINE STAGE 3: Registered complex add/sub
    logic signed [24:0] p_i, p_q;
    logic               p_valid;
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            p_i <= '0;
            p_q <= '0;
            p_valid <= 1'b0;
        end else begin
            p_valid <= s_axis_tvalid_reg2; 
            if (s_axis_tvalid_reg2) begin
                p_i <= mult_ii + mult_qq;
                p_q <= mult_qi - mult_iq;
            end
        end
    end

    // ==========================================
    // 3. Moving Average Accumulator (Window L = 32)
    //    PIPELINE STAGE 3: Accumulate (add new, subtract old)
    // ==========================================
    logic signed [24:0] window_p_i [0:31];
    logic signed [24:0] window_p_q [0:31];
    logic signed [31:0] acc_p_i, acc_p_q;
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (int k = 0; k < 32; k++) begin
                window_p_i[k] <= '0;
                window_p_q[k] <= '0;
            end
            acc_p_i <= '0;
            acc_p_q <= '0;
        end else if (p_valid) begin
            window_p_i[0] <= p_i;
            window_p_q[0] <= p_q;
            for (int k = 1; k < 32; k++) begin
                window_p_i[k] <= window_p_i[k-1];
                window_p_q[k] <= window_p_q[k-1];
            end
            
            // Accumulate: new value added, oldest value subtracted
            acc_p_i <= acc_p_i + p_i - window_p_i[31];
            acc_p_q <= acc_p_q + p_q - window_p_q[31];
        end
    end

    // ==========================================
    // 4. Magnitude Squared & Peak Detection
    //    PIPELINE STAGE 4: Register the truncated accumulator outputs
    //    PIPELINE STAGE 5: Square I (DSP48 AREG → MREG → PREG)
    //    PIPELINE STAGE 6: Square Q and add to I² (DSP48 cascade)
    //    PIPELINE STAGE 7: Threshold compare (registered)
    // ==========================================
    
    // STAGE 4: Register the truncated values (breaks acc → multiply path)
    logic signed [15:0] acc_i_r, acc_q_r;
    always_ff @(posedge clk) begin
        acc_i_r <= acc_p_i[31:16];
        acc_q_r <= acc_p_q[31:16];
    end
    
    // STAGE 5: Square I — registered product (DSP48 MREG)
    logic signed [31:0] sq_i;
    always_ff @(posedge clk) begin
        sq_i <= acc_i_r * acc_i_r;
    end
    
    // STAGE 6: Square Q — registered product, then add (DSP48 PREG)
    logic signed [31:0] sq_q;
    logic        [31:0] mag_sq;
    always_ff @(posedge clk) begin
        sq_q   <= acc_q_r * acc_q_r;
        mag_sq <= sq_i + sq_q;  // sq_q uses value from previous cycle — this is fine
                                // because sq_i is also from previous cycle
    end
    
    // STAGE 7: Threshold compare — fully registered
    logic        detect_flag;
    logic [31:0] mag_sq_d;
    
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            detect_flag <= 1'b0;
            mag_sq_d    <= '0;
        end else begin
            mag_sq_d <= mag_sq;
            
            if (mag_sq > detection_threshold) begin
                detect_flag <= 1'b1;
            end
        end
    end
    
    assign packet_detected = detect_flag;
    
    // Symbol boundary: falling edge of autocorrelation
    assign symbol_boundary = (mag_sq_d > detection_threshold) && (mag_sq < detection_threshold);
    
    // CFO Phase is the angle of the accumulator at the peak
    assign cfo_phase_est = {acc_p_q[31:20], acc_p_i[31:20]};

endmodule
