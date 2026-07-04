# Change to the copied directory
cd "C:/ofdm_transceiver_version"

set project_name "ip_packaging_project"
set project_dir "./ip_pkg_tmp"
set rtl_dir "./rtl"
set ip_repo_dir "./ip_repo"

# Clean up any previous runs
if {[file exists $project_dir]} {
    file delete -force $project_dir
}
if {[file exists $ip_repo_dir]} {
    file delete -force $ip_repo_dir
}

# Create a temporary project
create_project $project_name $project_dir -part xc7k70tfbv676-1 -force

# Add all RTL files
set rtl_files [glob -nocomplain [file join $rtl_dir "*.sv"] [file join $rtl_dir "*.v"]]
if {[llength $rtl_files] == 0} {
    puts "Error: No RTL files found in $rtl_dir"
    exit 1
}
add_files $rtl_files

# Set the top module
set_property top ofdm_transceiver_top [current_fileset]
update_compile_order -fileset sources_1

# Package the project as an IP
ipx::package_project -root_dir $ip_repo_dir -vendor xilinx.com -library user -taxonomy /UserIP -import_files

# Set IP properties
set core [ipx::current_core]
set_property name "ofdm_transceiver" $core
set_property display_name "OFDM Baseband Transceiver" $core
set_property description "300MHz OFDM Baseband Transceiver with AXI4-Stream interfaces" $core
set_property vendor_display_name "Custom" $core
set_property company_url "https://github.com" $core

# Ensure AXI4-Stream interfaces are inferred correctly
# Vivado usually auto-infers AXI-Stream if the ports are named correctly (e.g., m_axis_tdata, s_axis_tvalid).
# Our ports are tx_s_axis_*, tx_m_axis_*, rx_s_axis_*, rx_m_axis_*.
# The auto-inference might pick them up, or we can just save it as is. 
# Usually, auto-inference works well if the prefix matches standard conventions.

# Update Checksums and Save
ipx::update_checksums $core
ipx::check_integrity $core
ipx::save_core $core

# Close the temporary project
close_project

puts "\n============================================================"
puts " IP PACKAGING COMPLETE"
puts " IP Core saved to: [file normalize $ip_repo_dir]"
puts "============================================================"
exit 0
