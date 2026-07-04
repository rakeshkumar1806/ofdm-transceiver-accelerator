// ============================================================================
// tb_async_fifo_cdc.sv — Async FIFO CDC Unit Test
// ============================================================================
`timescale 1ns / 1ps

module tb_async_fifo_cdc;

  parameter int DW = 8;
  parameter int DEPTH = 16;

  logic             clk_wr = 0, clk_rd = 0;
  logic             rst_wr_n = 0, rst_rd_n = 0;
  logic [DW-1:0]    wr_data, rd_data;
  logic             wr_valid, wr_ready, rd_valid, rd_ready;

  always #5.0 clk_wr = ~clk_wr;  // 100 MHz
  always #1.5 clk_rd = ~clk_rd;  // ~333 MHz

  async_fifo_cdc #(.DATA_W(DW), .DEPTH(DEPTH)) u_dut (.*);

  int tx_cnt = 0, rx_cnt = 0;
  logic [DW-1:0] expected_q [$];

  // Writer
  initial begin
    wr_data = 0; wr_valid = 0;
    #50; rst_wr_n = 1; rst_rd_n = 1;
    #20;

    // Fill FIFO
    for (int i = 0; i < 32; i++) begin
      wr_data  <= i[DW-1:0];
      wr_valid <= 1;
      @(posedge clk_wr);
      while (!wr_ready) @(posedge clk_wr);
      expected_q.push_back(i[DW-1:0]);
      tx_cnt++;
    end
    wr_valid <= 0;
    #2000;

    $display("CDC FIFO: TX=%0d, RX=%0d", tx_cnt, rx_cnt);
    if (rx_cnt == tx_cnt) $display("RESULT: PASS");
    else                  $display("RESULT: FAIL");
    $finish;
  end

  // Reader with random backpressure
  initial begin
    rd_ready = 0;
    #100;
    forever begin
      @(posedge clk_rd);
      rd_ready <= $urandom_range(0, 1);
      if (rd_valid && rd_ready) begin
        if (expected_q.size() > 0) begin
          automatic logic [DW-1:0] exp = expected_q.pop_front();
          if (rd_data !== exp)
            $error("Mismatch: got=%0h, exp=%0h", rd_data, exp);
        end
        rx_cnt++;
      end
    end
  end

  initial begin
    $dumpfile("async_fifo_cdc.vcd");
    $dumpvars(0, tb_async_fifo_cdc);
  end

endmodule
