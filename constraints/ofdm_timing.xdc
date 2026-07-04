## ============================================================================
## ofdm_timing.xdc — Timing Constraints for OFDM Transceiver
## Target: Kintex-7 xc7k70tfbv676-1
## ============================================================================

## ---- Clock Definitions ----
## System Bus Clock: 100 MHz (10 ns period)
create_clock -period 10.000 -name clk_sys [get_ports clk_sys]

## DSP Core Clock: 300 MHz (3.333 ns period)
create_clock -period 3.333 -name clk_core [get_ports clk_core]

## ---- Clock Domain Crossing ----
## Declare clk_sys and clk_core as asynchronous
set_clock_groups -asynchronous \
  -group [get_clocks clk_sys] \
  -group [get_clocks clk_core]

## ---- False Paths on Configuration Registers ----
## These are quasi-static and change only between frames
set_false_path -from [get_ports mod_sel*]
set_false_path -from [get_ports cp_sel*]
set_false_path -from [get_ports fir_sel*]

## ---- I/O Delays (conservative) ----
## Input delay relative to clk_sys — TX input path
set_input_delay -clock clk_sys -max 3.0 [get_ports {tx_s_axis_tdata[*] tx_s_axis_tvalid tx_s_axis_tlast}]
set_input_delay -clock clk_sys -min 0.5 [get_ports {tx_s_axis_tdata[*] tx_s_axis_tvalid tx_s_axis_tlast}]
set_input_delay -clock clk_sys -max 3.0 [get_ports tx_m_axis_tready]
set_input_delay -clock clk_sys -min 0.5 [get_ports tx_m_axis_tready]

## Input delay relative to clk_sys — RX input path
set_input_delay -clock clk_sys -max 3.0 [get_ports {rx_s_axis_tdata[*] rx_s_axis_tvalid}]
set_input_delay -clock clk_sys -min 0.5 [get_ports {rx_s_axis_tdata[*] rx_s_axis_tvalid}]
set_input_delay -clock clk_sys -max 3.0 [get_ports rx_m_axis_tready]
set_input_delay -clock clk_sys -min 0.5 [get_ports rx_m_axis_tready]

## Output delay relative to clk_sys (calibrated for PCB trace <10 cm)
set_output_delay -clock clk_sys -max 1.0 [get_ports {tx_m_axis_tdata[*] tx_m_axis_tvalid tx_m_axis_tlast}]
set_output_delay -clock clk_sys -min 0.5 [get_ports {tx_m_axis_tdata[*] tx_m_axis_tvalid tx_m_axis_tlast}]
set_output_delay -clock clk_sys -max 1.0 [get_ports tx_s_axis_tready]
set_output_delay -clock clk_sys -min 0.5 [get_ports tx_s_axis_tready]

set_output_delay -clock clk_sys -max 1.0 [get_ports {rx_m_axis_tdata[*] rx_m_axis_tvalid}]
set_output_delay -clock clk_sys -min 0.5 [get_ports {rx_m_axis_tdata[*] rx_m_axis_tvalid}]
set_output_delay -clock clk_sys -max 1.0 [get_ports rx_s_axis_tready]
set_output_delay -clock clk_sys -min 0.5 [get_ports rx_s_axis_tready]

## ---- Reset False Paths ----
set_false_path -from [get_ports rst_sys_n]
set_false_path -from [get_ports rst_core_n]
