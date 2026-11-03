# Portable build wrapper for the unchanged active RTL. Vivado 2025.1 recommended.
# vivado -mode batch -source fpga/build.tcl -tclargs synth
# vivado -mode batch -source fpga/build.tcl -tclargs bit
set fpga_dir [file normalize [file dirname [info script]]]
set repo_dir [file dirname $fpga_dir]
set build_dir [file join $repo_dir build fpga]
file mkdir $build_dir
cd $build_dir
set mode synth
if {[llength $argv] > 0} { set mode [lindex $argv 0] }
if {$mode ni {synth bit}} { error "Expected synth or bit" }

create_project -in_memory -part xc7z020clg400-2
set source_dir [file join $fpga_dir PhasedArrayUltrasonic.srcs sources_1 new]
set active_sources {
    top.v adda_data_path.v adc_monitor_capture.v lissajous_uart_cmd.v
    lissajous_auto_uart_cmd.v lissajous_auto_wave.v lissajous_sine_lut.v
    wave_uart_frame_tx.v uart_rx.v uart_tx.v
}
foreach source $active_sources { read_verilog [file join $source_dir $source] }
read_xdc [file join $fpga_dir PhasedArrayUltrasonic.srcs constrs_1 new ADDA_Loopback.xdc]
synth_design -top top_ad_da_uart -part xc7z020clg400-2
write_checkpoint -force post_synth.dcp
report_utilization -file utilization_synth.rpt
if {$mode eq "bit"} {
    opt_design
    place_design
    phys_opt_design
    route_design
    write_checkpoint -force post_route.dcp
    report_timing_summary -delay_type min_max -check_timing_verbose -file timing.rpt
    report_drc -file drc.rpt
    if {[llength [get_timing_paths -quiet -delay_type max -slack_lesser_than 0 -max_paths 1]] ||
        [llength [get_timing_paths -quiet -delay_type min -slack_lesser_than 0 -max_paths 1]]} {
        error "Implementation has negative setup/hold slack; inspect build/fpga/timing.rpt"
    }
    write_bitstream -force top_ad_da_uart.bit
}
close_project
