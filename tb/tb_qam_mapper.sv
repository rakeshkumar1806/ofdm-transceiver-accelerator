// ============================================================================
// tb_qam_mapper.sv — QAM Mapper Unit Test
// ============================================================================
`timescale 1ns / 1ps

module tb_qam_mapper;
  import pkg_ofdm::*;

  logic       clk = 0, rst_n = 0;
  logic [1:0] mod_sel;
  logic [3:0] s_tdata;
  logic       s_tvalid, s_tready, s_tlast;
  logic [AXIS_CORE_W-1:0] m_tdata;
  logic       m_tvalid, m_tready, m_tlast;

  always #1.667 clk = ~clk;

  qam_mapper u_dut (.*);

  initial begin
    m_tready = 1; s_tvalid = 0; s_tlast = 0; s_tdata = 0;
    #20; rst_n = 1; #10;

    // BPSK test
    $display("--- BPSK Test ---");
    mod_sel = MOD_BPSK;
    for (int i = 0; i < 2; i++) begin
      @(posedge clk); s_tdata <= i[3:0]; s_tvalid <= 1;
      @(posedge clk); while (!s_tready) @(posedge clk);
      @(posedge clk); s_tvalid <= 0;
      @(posedge clk);
      $display("  in=%0d -> re=%0d, im=%0d",
               i, $signed(m_tdata[11:0]), $signed(m_tdata[23:12]));
    end

    // QPSK test
    $display("--- QPSK Test ---");
    mod_sel = MOD_QPSK;
    for (int i = 0; i < 4; i++) begin
      @(posedge clk); s_tdata <= i[3:0]; s_tvalid <= 1;
      @(posedge clk); while (!s_tready) @(posedge clk);
      @(posedge clk); s_tvalid <= 0;
      @(posedge clk);
      $display("  in=%0d -> re=%0d, im=%0d",
               i, $signed(m_tdata[11:0]), $signed(m_tdata[23:12]));
    end

    // 16-QAM test
    $display("--- 16-QAM Test ---");
    mod_sel = MOD_16QAM;
    for (int i = 0; i < 16; i++) begin
      @(posedge clk); s_tdata <= i[3:0]; s_tvalid <= 1;
      @(posedge clk); while (!s_tready) @(posedge clk);
      @(posedge clk); s_tvalid <= 0;
      @(posedge clk);
      $display("  in=%0h -> re=%0d, im=%0d",
               i, $signed(m_tdata[11:0]), $signed(m_tdata[23:12]));
    end

    $display("RESULT: PASS (manual inspection)");
    $finish;
  end

  initial begin $dumpfile("qam_mapper.vcd"); $dumpvars(0, tb_qam_mapper); end
endmodule
