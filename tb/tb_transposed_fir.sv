// ============================================================================
// tb_transposed_fir.sv — CSD FIR Filter Unit Test
// Tests all 3 coefficient sets, compares frequency response
// ============================================================================
`timescale 1ns / 1ps

module tb_transposed_fir;
  import pkg_ofdm::*;

  logic clk = 0, rst_n = 0;
  logic [1:0] fir_sel;
  logic [AXIS_CORE_W-1:0] s_tdata, m_tdata;
  logic s_tvalid, s_tready, s_tlast;
  logic m_tvalid, m_tready, m_tlast;

  always #1.667 clk = ~clk;

  transposed_fir u_dut (.*);

  // ---- Impulse Response Test ----
  task automatic test_impulse(input logic [1:0] sel, input string name);
    int out_cnt = 0;
    fir_sel = sel;
    #10;

    $display("\n--- Impulse Response: %s ---", name);

    // Send impulse: sample[0]=max, rest=0
    for (int i = 0; i < 32; i++) begin
      @(posedge clk);
      s_tvalid <= 1;
      s_tlast  <= (i == 31);
      if (i == 0)
        s_tdata <= {12'sd0, 12'sd512};  // impulse
      else
        s_tdata <= 24'd0;
      while (!s_tready) @(posedge clk);
    end
    @(posedge clk); s_tvalid <= 0;

    // Collect responses
    repeat (40) begin
      @(posedge clk);
      if (m_tvalid && m_tready) begin
        $display("  h[%0d] = %0d + j%0d", out_cnt,
                 $signed(m_tdata[11:0]), $signed(m_tdata[23:12]));
        out_cnt++;
      end
    end
  endtask

  // ---- Step Response Test ----
  task automatic test_step(input logic [1:0] sel, input string name);
    int out_cnt = 0;
    fir_sel = sel;
    #10;

    $display("\n--- Step Response: %s ---", name);

    // Send constant value for 32 samples
    for (int i = 0; i < 32; i++) begin
      @(posedge clk);
      s_tvalid <= 1;
      s_tlast  <= (i == 31);
      s_tdata  <= {12'sd0, 12'sd256};  // constant real
      while (!s_tready) @(posedge clk);
    end
    @(posedge clk); s_tvalid <= 0;

    repeat (40) begin
      @(posedge clk);
      if (m_tvalid && m_tready) begin
        $display("  y[%0d] = %0d", out_cnt, $signed(m_tdata[11:0]));
        out_cnt++;
      end
    end
  endtask

  initial begin
    m_tready = 1; s_tvalid = 0; s_tlast = 0; s_tdata = 0;
    #30; rst_n = 1; #10;

    $display("=== Transposed FIR Filter Comparison ===");

    test_impulse(FIR_SET_A, "Set A (Narrow)");
    #200;
    test_impulse(FIR_SET_B, "Set B (Medium)");
    #200;
    test_impulse(FIR_SET_C, "Set C (Wide)");
    #200;

    test_step(FIR_SET_A, "Set A (Narrow)");
    #200;
    test_step(FIR_SET_B, "Set B (Medium)");
    #200;
    test_step(FIR_SET_C, "Set C (Wide)");

    $display("\n=== FIR Comparison Complete ===");
    $display("Review impulse & step responses above to select best set.");
    $display("Set A: Most aggressive filtering (best for narrow-band)");
    $display("Set B: Balanced (recommended default)");
    $display("Set C: Least filtering (best for wide-band)");
    $finish;
  end

  initial begin $dumpfile("transposed_fir.vcd"); $dumpvars(0, tb_transposed_fir); end
endmodule
