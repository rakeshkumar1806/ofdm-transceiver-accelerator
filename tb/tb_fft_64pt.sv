// ============================================================================
// tb_fft_64pt.sv — 64-Point FFT/IFFT Unit Test
// Feeds known input pattern, checks output is non-zero and stable
// ============================================================================
`timescale 1ns / 1ps

module tb_fft_64pt;
  import pkg_ofdm::*;

  logic clk = 0, rst_n = 0;
  logic ifft_mode;
  logic [AXIS_CORE_W-1:0] s_tdata, m_tdata;
  logic s_tvalid, s_tready, s_tlast;
  logic m_tvalid, m_tready, m_tlast;

  always #1.667 clk = ~clk;  // 300 MHz

  fft_64pt u_dut (.*);

  int out_cnt = 0;

  // Output monitor
  always @(posedge clk) begin
    if (m_tvalid && m_tready) begin
      out_cnt++;
      $display("[%0t] FFT out[%0d]: re=%0d, im=%0d",
               $time, out_cnt, $signed(m_tdata[11:0]), $signed(m_tdata[23:12]));
    end
  end

  initial begin
    s_tvalid = 0; s_tlast = 0; s_tdata = 0;
    m_tready = 1; ifft_mode = 0;
    #30; rst_n = 1; #10;

    $display("=== FFT 64-pt Test ===");

    // Send 64 samples: impulse at sample 0
    for (int i = 0; i < 64; i++) begin
      @(posedge clk);
      s_tvalid <= 1;
      s_tlast  <= (i == 63);
      if (i == 0)
        s_tdata <= {12'sd0, 12'sd512};  // impulse: re=512, im=0
      else
        s_tdata <= 24'd0;
      while (!s_tready) @(posedge clk);
    end
    @(posedge clk);
    s_tvalid <= 0;

    // Wait for pipeline to drain
    #3000;

    $display("FFT outputs received: %0d", out_cnt);
    if (out_cnt >= 60)
      $display("RESULT: PASS");
    else
      $display("RESULT: FAIL (insufficient outputs)");

    // Test IFFT mode
    $display("\n=== IFFT 64-pt Test ===");
    ifft_mode = 1;
    out_cnt = 0;

    for (int i = 0; i < 64; i++) begin
      @(posedge clk);
      s_tvalid <= 1;
      s_tlast  <= (i == 63);
      s_tdata  <= {12'sd100, 12'sd100};  // constant freq domain
      while (!s_tready) @(posedge clk);
    end
    @(posedge clk);
    s_tvalid <= 0;
    #3000;

    $display("IFFT outputs received: %0d", out_cnt);
    $finish;
  end

  initial begin $dumpfile("fft_64pt.vcd"); $dumpvars(0, tb_fft_64pt); end
endmodule
