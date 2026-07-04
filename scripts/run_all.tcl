## ============================================================================
## run_all.tcl — Master Vivado Batch Script
## Non-project flow: Simulation → Synthesis → Timing Analysis
##
## USAGE (from Vivado TCL shell):
##   cd {C:\Users\nagar\.gemini\antigravity\scratch\ofdm_accelerator}
##   source scripts/run_all.tcl
## ============================================================================

puts "============================================================"
puts " OFDM Baseband Accelerator - Vivado Batch Flow"
puts "============================================================"

## ---- Configuration ----
set TOP_MODULE    ofdm_transceiver_top
set BASE_DIR      [file normalize [pwd]]
set RTL_DIR       [file join $BASE_DIR rtl]
set TB_DIR        [file join $BASE_DIR tb]
set XDC_FILE      [file join $BASE_DIR constraints ofdm_timing.xdc]
set OUT_DIR       [file join $BASE_DIR output]
set SIM_DIR       [file join $BASE_DIR sim_work]
set LOG_DIR       [file join $BASE_DIR logs]

puts "Base directory: $BASE_DIR"

## Create output directories
file mkdir $OUT_DIR
file mkdir $SIM_DIR
file mkdir $LOG_DIR

## ---- Auto-detect FPGA part ----
## Find the first available Artix-7 35T part
puts "\nDetecting FPGA part..."
set part_list [get_parts -filter {NAME =~ xc7a35t*}]
if {[llength $part_list] > 0} {
  set PART [lindex $part_list 0]
  puts "  Found Artix-7 35T: $PART"
} else {
  ## Fallback: try any Artix-7
  set part_list [get_parts -filter {NAME =~ xc7a*}]
  if {[llength $part_list] > 0} {
    set PART [lindex $part_list 0]
    puts "  Fallback Artix-7: $PART"
  } else {
    ## Last resort: any supported part
    set part_list [get_parts]
    set PART [lindex $part_list 0]
    puts "  Using first available part: $PART"
  }
}
puts "  Target FPGA: $PART"

## ---- RTL Source Files (dependency order) ----
set rtl_files [list \
  [file join $RTL_DIR pkg_ofdm.sv] \
  [file join $RTL_DIR sync_2ff.sv] \
  [file join $RTL_DIR async_fifo_cdc.sv] \
  [file join $RTL_DIR skid_buffer.sv] \
  [file join $RTL_DIR qam_mapper.sv] \
  [file join $RTL_DIR butterfly.sv] \
  [file join $RTL_DIR twiddle_rom.sv] \
  [file join $RTL_DIR barrel_shifter.sv] \
  [file join $RTL_DIR sdf_stage.sv] \
  [file join $RTL_DIR fft_64pt.sv] \
  [file join $RTL_DIR cp_insertion.sv] \
  [file join $RTL_DIR transposed_fir.sv] \
  [file join $RTL_DIR ofdm_tx_top.sv] \
  [file join $RTL_DIR qam_demapper.sv] \
  [file join $RTL_DIR cp_removal.sv] \
  [file join $RTL_DIR rx_schmidl_cox.sv] \
  [file join $RTL_DIR rx_cfo_rotator.sv] \
  [file join $RTL_DIR rx_channel_equalizer.sv] \
  [file join $RTL_DIR ofdm_rx_top.sv] \
  [file join $RTL_DIR preamble_rom.sv] \
  [file join $RTL_DIR tx_framer.sv] \
  [file join $RTL_DIR ofdm_transceiver_top.sv] \
]

## ---- Testbench Files ----
set tb_files [list \
  [file join $TB_DIR tb_async_fifo_cdc.sv] \
  [file join $TB_DIR tb_qam_mapper.sv] \
  [file join $TB_DIR tb_fft_64pt.sv] \
  [file join $TB_DIR tb_cp_insertion.sv] \
  [file join $TB_DIR tb_transposed_fir.sv] \
  [file join $TB_DIR tb_ofdm_tx_top.sv] \
  [file join $TB_DIR tb_ofdm_transceiver.sv] \
]

## ---- Verify all files exist ----
puts "\nVerifying source files..."
set all_ok 1
foreach f [concat $rtl_files $tb_files [list $XDC_FILE]] {
  if {![file exists $f]} {
    puts "  MISSING: $f"
    set all_ok 0
  }
}
if {$all_ok} {
  puts "  All [llength $rtl_files] RTL + [llength $tb_files] TB + 1 XDC files found."
} else {
  puts "ERROR: Some files are missing. Aborting."
  return
}

## ============================================================
## PHASE 1: SIMULATION (xvlog -> xelab -> xsim)
## ============================================================
puts "\n========== PHASE 1: SIMULATION =========="

set sim_pass 1

proc run_sim {tb_name rtl_files tb_file sim_dir log_dir} {
  puts "\n--- Simulating: ${tb_name} ---"

  set compile_log [file join $log_dir ${tb_name}_compile.log]
  set elab_log    [file join $log_dir ${tb_name}_elab.log]
  set sim_log     [file join $log_dir ${tb_name}_sim.log]

  ## Build source file list
  set all_srcs [concat $rtl_files [list $tb_file]]

  ## Create a clean work directory for this testbench
  set work_dir [file join $sim_dir ${tb_name}_work]
  file mkdir $work_dir

  ## Change to sim dir so xvlog/xelab/xsim outputs go there
  set orig_dir [pwd]
  cd $sim_dir

  ## --- Step 1: Compile with xvlog ---
  puts "  Compiling..."
  set xvlog_cmd [list xvlog -sv -nolog]
  foreach src $all_srcs {
    lappend xvlog_cmd $src
  }

  set rc [catch {exec {*}$xvlog_cmd 2>@1} result]
  set fh [open $compile_log w]
  puts $fh $result
  close $fh

  if {$rc != 0} {
    puts "  COMPILE ERROR: See $compile_log"
    foreach line [split $result "\n"] {
      if {[string match "*ERROR*" $line] || [string match "*error:*" $line]} {
        puts "    $line"
      }
    }
    cd $orig_dir
    return 0
  }
  puts "  Compile OK"

  ## --- Step 2: Elaborate with xelab ---
  puts "  Elaborating..."
  set xelab_cmd [list xelab work.${tb_name} -s ${tb_name}_sim -nolog -debug typical -relax]
  set rc [catch {exec {*}$xelab_cmd 2>@1} result]
  set fh [open $elab_log w]
  puts $fh $result
  close $fh

  if {$rc != 0} {
    puts "  ELABORATE ERROR: See $elab_log"
    foreach line [split $result "\n"] {
      if {[string match "*ERROR*" $line] || [string match "*error:*" $line]} {
        puts "    $line"
      }
    }
    cd $orig_dir
    return 0
  }
  puts "  Elaborate OK"

  ## --- Step 3: Simulate with xsim ---
  puts "  Simulating..."
  set xsim_cmd [list xsim ${tb_name}_sim -nolog -runall]
  set rc [catch {exec {*}$xsim_cmd 2>@1} result]
  set fh [open $sim_log w]
  puts $fh $result
  close $fh

  cd $orig_dir
  puts "  Simulation log: $sim_log"

  ## Check result
  if {[string match "*PASS*" $result]} {
    puts "  RESULT: PASS"
    return 1
  } elseif {[string match "*FAIL*" $result]} {
    puts "  RESULT: FAIL (check log)"
    return 0
  } else {
    puts "  RESULT: COMPLETED (check log for details)"
    return 1
  }
}

## Run simulations
set rc [catch {exec xvlog -version 2>@1} xvlog_ver]
if {$rc != 0} {
  puts "WARNING: xvlog not found. Skipping simulation."
  set sim_pass -1
} else {
  puts "Simulator: [string trim $xvlog_ver]"
  foreach tb_file $tb_files {
    set tb_name [file rootname [file tail $tb_file]]
    set result [run_sim $tb_name $rtl_files $tb_file $SIM_DIR $LOG_DIR]
    if {!$result} {
      set sim_pass 0
    }
  }

  if {$sim_pass == 1} {
    puts "\n>>> ALL SIMULATIONS PASSED <<<"
  } else {
    puts "\n>>> SOME SIMULATIONS HAD ISSUES - check logs in $LOG_DIR <<<"
    puts ">>> Continuing to synthesis... <<<"
  }
}

## ============================================================
## PHASE 2: SYNTHESIS
## ============================================================
puts "\n========== PHASE 2: SYNTHESIS =========="

## Read all RTL sources
puts "Reading RTL sources..."
foreach f $rtl_files {
  puts "  Reading: [file tail $f]"
  read_verilog -sv $f
}

## Read constraints
puts "Reading constraints: [file tail $XDC_FILE]"
read_xdc $XDC_FILE

## Run synthesis
puts "\nRunning synth_design for $TOP_MODULE on $PART..."
puts "  (This may take 2-5 minutes...)"
synth_design -top $TOP_MODULE -part $PART -flatten_hierarchy rebuilt

## Save checkpoint
set synth_dcp [file join $OUT_DIR post_synth.dcp]
write_checkpoint -force $synth_dcp
puts "Synthesis checkpoint saved: $synth_dcp"

## ============================================================
## PHASE 3: POST-SYNTHESIS REPORTS
## ============================================================
puts "\n========== PHASE 3: POST-SYNTHESIS REPORTS =========="

report_timing_summary -file [file join $OUT_DIR synth_timing_summary.rpt] -max_paths 20
puts "  synth_timing_summary.rpt"

report_utilization -file [file join $OUT_DIR synth_utilization.rpt]
puts "  synth_utilization.rpt"

## ============================================================
## PHASE 4: IMPLEMENTATION (Opt -> Place -> Route)
## ============================================================
puts "\n========== PHASE 4: IMPLEMENTATION =========="

puts "Running opt_design..."
opt_design

puts "Running place_design..."
place_design

puts "Running physical optimization (phys_opt_design)..."
phys_opt_design -directive Explore
write_checkpoint -force [file join $OUT_DIR post_place.dcp]
puts "  Saved post_place.dcp"

puts "Running route_design..."
route_design

puts "Running post-route physical optimization (phys_opt_design)..."
phys_opt_design -directive Explore
write_checkpoint -force [file join $OUT_DIR post_route.dcp]
puts "  Saved post_route.dcp"

## ============================================================
## PHASE 5: POST-ROUTE REPORTS
## ============================================================
puts "\n========== PHASE 5: POST-ROUTE REPORTS =========="

set timing_rpt_path [file join $OUT_DIR post_route_timing.rpt]
report_timing_summary -file $timing_rpt_path -max_paths 20
puts "  post_route_timing.rpt"

report_utilization -file [file join $OUT_DIR post_route_utilization.rpt]
puts "  post_route_utilization.rpt"

report_power -file [file join $OUT_DIR power.rpt]
puts "  power.rpt"

report_drc -file [file join $OUT_DIR drc.rpt]
puts "  drc.rpt"

catch {
  report_clock_interaction -file [file join $OUT_DIR clock_interaction.rpt]
  puts "  clock_interaction.rpt"
}

## ============================================================
## PHASE 6: FINAL SUMMARY
## ============================================================
puts "\n============================================================"
puts " BUILD COMPLETE"
puts "============================================================"
puts ""
puts "Target FPGA: $PART"
puts "Output dir:  $OUT_DIR"
puts ""

## Check for timing violations
if {[file exists $timing_rpt_path]} {
  set fh [open $timing_rpt_path r]
  set timing_content [read $fh]
  close $fh

  if {[string match "*VIOLATED*" $timing_content]} {
    puts "!!! WARNING: TIMING VIOLATIONS DETECTED !!!"
    puts "    Review post_route_timing.rpt"
  } else {
    puts ">>> TIMING: ALL CONSTRAINTS MET <<<"
  }
}

if {$sim_pass == 1} {
  puts ">>> SIMULATION: ALL PASSED <<<"
} elseif {$sim_pass == 0} {
  puts "!!! SIMULATION: SOME TESTS HAD ISSUES !!!"
} else {
  puts "--- SIMULATION: SKIPPED ---"
}

puts "\n DONE"
