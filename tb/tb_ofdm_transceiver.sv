`timescale 1ns / 1ps

// ============================================================================
// tb_ofdm_transceiver.sv — Full End-to-End Transceiver Loopback Test
// Feeds data into TX, loops TX output to RX input, and verifies data.
// ============================================================================
module tb_ofdm_transceiver();

    // ---- Clocks & Reset ----
    logic clk_sys;
    logic clk_core;
    logic rst_n;

    initial begin
        clk_sys = 0;
        forever #5 clk_sys = ~clk_sys; // 100 MHz
    end

    initial begin
        clk_core = 0;
        forever #1.666 clk_core = ~clk_core; // 300 MHz
    end

    initial begin
        rst_n = 0;
        #100 rst_n = 1;
    end

    // ---- Configuration ----
    logic [1:0] mod_sel = 2'b01; // QPSK
    logic [1:0] cp_sel  = 2'b01; // CP = 8
    logic [1:0] fir_sel = 2'b00;

    // ---- TX Interfaces ----
    logic [7:0] tx_s_tdata;
    logic       tx_s_tvalid;
    logic       tx_s_tready;
    logic       tx_s_tlast;

    logic [7:0] tx_m_tdata;
    logic       tx_m_tvalid;
    logic       tx_m_tready;
    logic       tx_m_tlast;

    // ---- RX Interfaces ----
    logic [7:0] rx_s_tdata;
    logic       rx_s_tvalid;
    logic       rx_s_tready;

    logic [7:0] rx_m_tdata;
    logic       rx_m_tvalid;
    logic       rx_m_tready;

    // ==========================================
    // Transceiver DUT
    // ==========================================
    ofdm_transceiver_top dut (
        .clk_sys(clk_sys),
        .clk_core(clk_core),
        .rst_sys_n(rst_n),
        .rst_core_n(rst_n),
        
        .mod_sel(mod_sel),
        .cp_sel(cp_sel),
        .fir_sel(fir_sel),
        
        // TX Inputs
        .tx_s_axis_tdata(tx_s_tdata),
        .tx_s_axis_tvalid(tx_s_tvalid),
        .tx_s_axis_tready(tx_s_tready),
        .tx_s_axis_tlast(tx_s_tlast),
        
        // TX Outputs
        .tx_m_axis_tdata(tx_m_tdata),
        .tx_m_axis_tvalid(tx_m_tvalid),
        .tx_m_axis_tready(tx_m_tready),
        .tx_m_axis_tlast(tx_m_tlast),
        
        // RX Inputs
        .rx_s_axis_tdata(rx_s_tdata),
        .rx_s_axis_tvalid(rx_s_tvalid),
        .rx_s_axis_tready(rx_s_tready),
        
        // RX Outputs
        .rx_m_axis_tdata(rx_m_tdata),
        .rx_m_axis_tvalid(rx_m_tvalid),
        .rx_m_axis_tready(rx_m_tready)
    );

    // ==========================================
    // The Airwaves (Channel Model)
    // ==========================================
    // Loop the TX output into the RX input
    // In a real simulation, we would add AWGN (noise) and delay here.
    assign rx_s_tdata  = tx_m_tdata;
    assign rx_s_tvalid = tx_m_tvalid;
    assign tx_m_tready = rx_s_tready;

    // ==========================================
    // Data Generation & Verification
    // ==========================================
    logic [7:0] sent_data [0:63];
    int send_ptr = 0;
    int recv_ptr = 0;

    initial begin
        tx_s_tdata = 0;
        tx_s_tvalid = 0;
        tx_s_tlast = 0;
        rx_m_tready = 1;

        // Wait for reset
        @(posedge rst_n);
        #100;

        // Send a packet of 64 bytes
        $display("Starting Transceiver TX...");
        while (send_ptr < 64) begin
            @(posedge clk_sys);
            if (tx_s_tready || !tx_s_tvalid) begin
                tx_s_tvalid <= 1;
                tx_s_tdata  <= $random;
                sent_data[send_ptr] = tx_s_tdata;
                
                if (send_ptr == 63) begin
                    tx_s_tlast <= 1;
                end
                
                send_ptr++;
            end
        end
        
        @(posedge clk_sys);
        tx_s_tvalid <= 0;
        tx_s_tlast <= 0;
        
        $display("TX Finished. Waiting for RX to decode...");
    end

    // Verify received data
    always @(posedge clk_sys) begin
        if (rx_m_tvalid && rx_m_tready) begin
            $display("RX Received Byte: %h (Expected: %h)", rx_m_tdata, sent_data[recv_ptr]);
            if (rx_m_tdata !== sent_data[recv_ptr]) begin
                $display("ERROR: Data mismatch at byte %0d!", recv_ptr);
            end else begin
                $display("SUCCESS: Byte %0d matches!", recv_ptr);
            end
            
            recv_ptr++;
            if (recv_ptr == 64) begin
                $display("============================================");
                $display("  Transceiver Loopback Simulation Complete  ");
                $display("============================================");
                $finish;
            end
        end
    end

    // Timeout watchdog
    initial begin
        #50000;
        $display("ERROR: Simulation timeout. RX never received the full packet.");
        $finish;
    end

endmodule
