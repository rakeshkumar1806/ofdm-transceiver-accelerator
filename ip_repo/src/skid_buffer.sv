// ============================================================================
// skid_buffer.sv — AXI4-Stream Skid Buffer (Zero-Stall)
// 2-register elastic buffer for internal pipeline decoupling
// Single clock domain version (used within clk_core)
// ============================================================================
module skid_buffer #(
  parameter int DATA_W = 24
)(
  input  logic              clk,
  input  logic              rst_n,

  // Slave (input) AXI4-Stream
  input  logic [DATA_W-1:0] s_tdata,
  input  logic              s_tvalid,
  output logic              s_tready,
  input  logic              s_tlast,

  // Master (output) AXI4-Stream
  output logic [DATA_W-1:0] m_tdata,
  output logic              m_tvalid,
  input  logic              m_tready,
  output logic              m_tlast
);

  // ---- Skid register ----
  logic [DATA_W-1:0] skid_data;
  logic              skid_last;
  logic              skid_valid;

  // ---- Output register ----
  logic [DATA_W-1:0] out_data;
  logic              out_last;
  logic              out_valid;

  // ---- Control ----
  logic              s_tready_reg;
  assign s_tready = s_tready_reg;

  // Output is valid if output register has data
  assign m_tdata  = out_data;
  assign m_tlast  = out_last;
  assign m_tvalid = out_valid;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      skid_data    <= '0;
      skid_last    <= 1'b0;
      skid_valid   <= 1'b0;
      out_data     <= '0;
      out_last     <= 1'b0;
      out_valid    <= 1'b0;
      s_tready_reg <= 1'b1;
    end else begin
      // --- Skid register logic ---
      if (s_tvalid && s_tready && out_valid && !m_tready) begin
        // Output is stalled, capture incoming data in skid
        skid_data    <= s_tdata;
        skid_last    <= s_tlast;
        skid_valid   <= 1'b1;
        s_tready_reg <= 1'b0;
      end else if (skid_valid && m_tready) begin
        // Drain skid into output
        skid_valid   <= 1'b0;
        s_tready_reg <= 1'b1;
      end

      // --- Output register logic ---
      if (skid_valid && m_tready) begin
        // Load from skid register
        out_data  <= skid_data;
        out_last  <= skid_last;
        out_valid <= 1'b1;
      end else if (s_tvalid && s_tready && (!out_valid || m_tready)) begin
        // Load directly from input
        out_data  <= s_tdata;
        out_last  <= s_tlast;
        out_valid <= 1'b1;
      end else if (m_tready) begin
        // Output consumed, nothing new
        out_valid <= 1'b0;
      end
    end
  end

endmodule
