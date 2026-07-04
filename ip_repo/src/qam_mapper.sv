// ============================================================================
// qam_mapper.sv — Hardware-Selectable BPSK/QPSK/16-QAM Mapper
// Pure combinational LUT, single-cycle, AXI4-Stream interface
// Output: 12-bit real + 12-bit imaginary (INTER_W per component)
// ============================================================================
module qam_mapper
  import pkg_ofdm::*;
(
  input  logic              clk,
  input  logic              rst_n,
  input  logic [1:0]        mod_sel,  // MOD_BPSK/QPSK/16QAM

  // Slave AXI4-Stream (raw data bits)
  input  logic [3:0]        s_tdata,  // up to 4 bits used depending on mod
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,

  // Master AXI4-Stream (complex constellation point)
  output logic [AXIS_CORE_W-1:0] m_tdata,  // {imag[11:0], real[11:0]}
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast
);

  // ---- Constellation Points (Q1.10 scale, fits in 12-bit signed) ----
  // BPSK: {-1, +1} scaled to {-512, +512}
  // QPSK: {-362, +362} on each axis (1/sqrt(2) * 512)
  // 16-QAM: {-462, -154, +154, +462} (normalized, 3-level spacing)

  logic signed [INTER_W-1:0] map_re, map_im;

  // Pure combinational mapping LUT
  always_comb begin
    map_re = '0;
    map_im = '0;

    case (mod_sel)
      MOD_BPSK: begin
        // 1 bit → real axis only
        map_re = s_tdata[0] ? 12'sd512 : -12'sd512;
        map_im = 12'sd0;
      end

      MOD_QPSK: begin
        // 2 bits → I and Q
        map_re = s_tdata[0] ? 12'sd362 : -12'sd362;
        map_im = s_tdata[1] ? 12'sd362 : -12'sd362;
      end

      MOD_16QAM: begin
        // 4 bits → 2 bits I, 2 bits Q
        case (s_tdata[1:0])
          2'b00: map_re = -12'sd462;
          2'b01: map_re = -12'sd154;
          2'b11: map_re =  12'sd154;
          2'b10: map_re =  12'sd462;
        endcase
        case (s_tdata[3:2])
          2'b00: map_im = -12'sd462;
          2'b01: map_im = -12'sd154;
          2'b11: map_im =  12'sd154;
          2'b10: map_im =  12'sd462;
        endcase
      end

      default: begin
        map_re = 12'sd0;
        map_im = 12'sd0;
      end
    endcase
  end

  // ---- Register output with AXI handshake ----
  logic [AXIS_CORE_W-1:0] out_data;
  logic                    out_valid;
  logic                    out_last;

  assign s_tready = !out_valid || m_tready;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_data  <= '0;
      out_valid <= 1'b0;
      out_last  <= 1'b0;
    end else if (s_tready) begin
      out_data  <= {map_im, map_re};
      out_valid <= s_tvalid;
      out_last  <= s_tlast;
    end
  end

  assign m_tdata  = out_data;
  assign m_tvalid = out_valid;
  assign m_tlast  = out_last;

endmodule
