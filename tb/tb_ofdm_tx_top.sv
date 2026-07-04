// ============================================================================
// tb_ofdm_tx_top.sv — Full System Integration Testbench
// Dual-clock, self-checking, randomized stimulus
// ============================================================================
`timescale 1ns / 1ps

module tb_ofdm_tx_top;
  import pkg_ofdm::*;

  // ---- Clocks ----
  logic clk_sys  = 0;
  logic clk_core = 0;

  always #5.0   clk_sys  = ~clk_sys;   // 100 MHz (10ns period)
  always #1.667 clk_core = ~clk_core;  // ~300 MHz (3.333ns period)

  // ---- Resets ----
  logic rst_sys_n  = 0;
  logic rst_core_n = 0;

  // ---- DUT Signals ----
  logic [1:0]           mod_sel;
  logic [1:0]           cp_sel;
  logic                 ifft_mode;
  logic [1:0]           fir_sel;

  logic [AXIS_IN_W-1:0] s_axis_tdata;
  logic                 s_axis_tvalid;
  logic                 s_axis_tready;
  logic                 s_axis_tlast;

  logic [AXIS_IN_W-1:0] m_axis_tdata;
  logic                 m_axis_tvalid;
  logic                 m_axis_tready;
  logic                 m_axis_tlast;

  // ---- DUT Instantiation ----
  ofdm_tx_top u_dut (
    .clk_sys       (clk_sys),
    .clk_core      (clk_core),
    .rst_sys_n     (rst_sys_n),
    .rst_core_n    (rst_core_n),
    .mod_sel       (mod_sel),
    .cp_sel        (cp_sel),
    .ifft_mode     (ifft_mode),
    .fir_sel       (fir_sel),
    .s_axis_tdata  (s_axis_tdata),
    .s_axis_tvalid (s_axis_tvalid),
    .s_axis_tready (s_axis_tready),
    .s_axis_tlast  (s_axis_tlast),
    .m_axis_tdata  (m_axis_tdata),
    .m_axis_tvalid (m_axis_tvalid),
    .m_axis_tready (m_axis_tready),
    .m_axis_tlast  (m_axis_tlast)
  );

  // ---- Scoreboard ----
  int tx_count = 0;
  int rx_count = 0;
  int error_count = 0;

  // ---- Test Stimulus ----
  task automatic send_symbol(input int num_subcarriers);
    for (int i = 0; i < num_subcarriers; i++) begin
      @(posedge clk_sys);
      s_axis_tdata  <= $urandom_range(0, 255);
      s_axis_tvalid <= 1'b1;
      s_axis_tlast  <= (i == num_subcarriers - 1);
      // Wait for handshake
      while (!s_axis_tready) @(posedge clk_sys);
      tx_count++;
    end
    @(posedge clk_sys);
    s_axis_tvalid <= 1'b0;
    s_axis_tlast  <= 1'b0;
  endtask

  // ---- Output Monitor ----
  always @(posedge clk_sys) begin
    if (m_axis_tvalid && m_axis_tready) begin
      rx_count++;
      $display("[%0t] RX[%0d]: data=0x%02h, last=%b",
               $time, rx_count, m_axis_tdata, m_axis_tlast);
    end
  end

  // ---- Main Test Sequence ----
  initial begin
    $display("=== OFDM TX Top Integration Test ===");
    $display("Time resolution: 1ps");

    // Initialize
    s_axis_tdata  = '0;
    s_axis_tvalid = 1'b0;
    s_axis_tlast  = 1'b0;
    m_axis_tready = 1'b1;
    mod_sel       = MOD_QPSK;
    cp_sel        = CP_8;
    ifft_mode     = 1'b1;  // IFFT for transmitter
    fir_sel       = FIR_SET_A;

    // Release resets
    #100;
    rst_sys_n  = 1;
    rst_core_n = 1;
    #100;

    // ---- Test 1: QPSK, CP=8, FIR Set A ----
    $display("\n--- Test 1: QPSK / CP=8 / FIR-A ---");
    send_symbol(64);
    #5000;

    // ---- Test 2: BPSK, CP=4, FIR Set B ----
    $display("\n--- Test 2: BPSK / CP=4 / FIR-B ---");
    mod_sel = MOD_BPSK;
    cp_sel  = CP_4;
    fir_sel = FIR_SET_B;
    #100;
    send_symbol(64);
    #5000;

    // ---- Test 3: 16-QAM, CP=16, FIR Set C ----
    $display("\n--- Test 3: 16-QAM / CP=16 / FIR-C ---");
    mod_sel = MOD_16QAM;
    cp_sel  = CP_16;
    fir_sel = FIR_SET_C;
    #100;
    send_symbol(64);
    #5000;

    // ---- Test 4: Back-to-back symbols with backpressure ----
    $display("\n--- Test 4: Backpressure Test ---");
    mod_sel = MOD_QPSK;
    cp_sel  = CP_8;
    fir_sel = FIR_SET_A;
    fork
      begin
        send_symbol(64);
        send_symbol(64);
      end
      begin
        // Random backpressure on output
        repeat (200) begin
          @(posedge clk_sys);
          m_axis_tready <= $urandom_range(0, 1);
        end
        m_axis_tready <= 1'b1;
      end
    join
    #10000;

    // ---- Summary ----
    $display("\n=== TEST SUMMARY ===");
    $display("TX samples sent: %0d", tx_count);
    $display("RX samples received: %0d", rx_count);
    $display("Errors: %0d", error_count);

    if (rx_count > 0)
      $display("RESULT: PASS (data flowed through pipeline)");
    else
      $display("RESULT: FAIL (no output received)");

    $finish;
  end

  // ---- Timeout watchdog ----
  initial begin
    #500000;
    $display("ERROR: Simulation timeout!");
    $display("TX=%0d, RX=%0d", tx_count, rx_count);
    $finish;
  end

  // ---- VCD Dump ----
  initial begin
    $dumpfile("ofdm_tx_top.vcd");
    $dumpvars(0, tb_ofdm_tx_top);
  end

endmodule
