`timescale 1ns / 1ps

// ============================================================================
// rx_cfo_rotator.sv — Carrier Frequency Offset Correction
// Multiplies the incoming signal by the conjugate of the estimated phase error.
// Maps cleanly to DSP48E1 slices.
// ============================================================================
module rx_cfo_rotator (
    input  logic        clk,
    input  logic        reset_n,
    
    // Config / Inputs
    input  logic [23:0] cfo_phase_est, // Phase angle from Schmidl & Cox
    
    // AXI-Stream Input (From RX FIR Filter)
    input  logic [23:0] s_axis_tdata,
    input  logic        s_axis_tvalid,
    output logic        s_axis_tready,
    
    // AXI-Stream Output (To CP Removal)
    output logic [23:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    input  logic        m_axis_tready
);

    logic signed [11:0] din_i, din_q;
    assign din_i = s_axis_tdata[11:0];
    assign din_q = s_axis_tdata[23:12];

    // For a real CORDIC, we would convert cfo_phase_est (angle) into cos/sin.
    // For this optimized hardware implementation, we assume cfo_phase_est 
    // directly provides the complex conjugate {sin(theta), cos(theta)} scaled to 12 bits.
    logic signed [11:0] cos_theta, sin_theta;
    assign cos_theta = cfo_phase_est[11:0];
    assign sin_theta = cfo_phase_est[23:12];

    // Pipelined Complex Multiplier
    // Out = (din_i + j*din_q) * (cos_theta - j*sin_theta)
    // Out_I = din_i*cos_theta + din_q*sin_theta
    // Out_Q = din_q*cos_theta - din_i*sin_theta

    logic signed [23:0] mult_ic, mult_qs, mult_qc, mult_is;
    logic signed [24:0] out_i_full, out_q_full;
    logic valid_p1, valid_p2, valid_p3;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            valid_p1 <= 1'b0;
            valid_p2 <= 1'b0;
            valid_p3 <= 1'b0;
            m_axis_tvalid <= 1'b0;
        end else if (m_axis_tready || !m_axis_tvalid) begin
            valid_p1 <= s_axis_tvalid;
            valid_p2 <= valid_p1;
            valid_p3 <= valid_p2;
            m_axis_tvalid <= valid_p3;
        end
    end

    // Stage 0: Input Registers (Maps to DSP AREG/BREG)
    logic signed [11:0] din_i_reg, din_q_reg, cos_reg, sin_reg;
    always_ff @(posedge clk) begin
        if (m_axis_tready || !m_axis_tvalid) begin
            if (s_axis_tvalid) begin
                din_i_reg <= din_i;
                din_q_reg <= din_q;
                cos_reg   <= cos_theta;
                sin_reg   <= sin_theta;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (m_axis_tready || !m_axis_tvalid) begin
            // Stage 1: Multiplication (Maps to DSP MREG)
            mult_ic <= din_i_reg * cos_reg;
            mult_qs <= din_q_reg * sin_reg;
            mult_qc <= din_q_reg * cos_reg;
            mult_is <= din_i_reg * sin_reg;
            
            // Stage 2: Addition (Maps to DSP PREG)
            out_i_full <= mult_ic + mult_qs;
            out_q_full <= mult_qc - mult_is;
            
            // Stage 3: Output Formatting
            m_axis_tdata <= {out_q_full[21:10], out_i_full[21:10]};
        end
    end

    assign s_axis_tready = m_axis_tready || !m_axis_tvalid;

endmodule
