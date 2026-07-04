// ============================================================================
// tb_cp_insertion.sv — Cyclic Prefix Engine Unit Test
// ============================================================================
`timescale 1ns / 1ps

module tb_cp_insertion;
  import pkg_ofdm::*;

  logic clk = 0, rst_n = 0;
  logic [1:0] cp_sel;
  logic [AXIS_CORE_W-1:0] s_tdata, m_tdata;
  logic s_tvalid, s_tready, s_tlast;
  logic m_tvalid, m_tready, m_tlast;

  always #1.667 clk = ~clk;

  cp_insertion u_dut (.*);

  int out_cnt;

  task automatic test_cp(input logic [1:0] sel, input string name, input int exp_len);
    out_cnt = 0;
    cp_sel = sel;
    #10;

    // Send 64 samples
    for (int i = 0; i < 64; i++) begin
      @(posedge clk);
      s_tdata  <= {12'(i), 12'(i)};  // data = sample index
      s_tvalid <= 1;
      s_tlast  <= (i == 63);
      while (!s_tready) @(posedge clk);
    end
    @(posedge clk);
    s_tvalid <= 0;

    // Collect outputs
    while (out_cnt < exp_len + 10) begin
      @(posedge clk);
      if (m_tvalid && m_tready) begin
        out_cnt++;
        $display("  [%s] out[%0d]: re=%0d, last=%b",
                 name, out_cnt, $signed(m_tdata[11:0]), m_tlast);
      end
      if (m_tlast && m_tvalid && m_tready) break;
    end

    $display("  %s: expected=%0d, got=%0d → %s",
             name, exp_len, out_cnt,
             (out_cnt == exp_len) ? "PASS" : "FAIL");
  endtask

  initial begin
    m_tready = 1; s_tvalid = 0; s_tlast = 0; s_tdata = 0;
    #30; rst_n = 1; #10;

    $display("=== CP Insertion Test ===");
    test_cp(CP_4,  "CP=4",  68);  // 64 + 4
    #100;
    test_cp(CP_8,  "CP=8",  72);  // 64 + 8
    #100;
    test_cp(CP_16, "CP=16", 80);  // 64 + 16

    $finish;
  end

  initial begin $dumpfile("cp_insertion.vcd"); $dumpvars(0, tb_cp_insertion); end
endmodule
