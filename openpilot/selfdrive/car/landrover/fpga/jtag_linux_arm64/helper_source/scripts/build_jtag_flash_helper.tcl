# Offline helper build only. No hw_manager, cable, JTAG or flash operations.
if {[catch {
    if {[llength $argv] != 1} {error "Expected one output directory"}
    set repo [file normalize [file join [file dirname [info script]] ..]]
    set output [file normalize [lindex $argv 0]]
    file mkdir $output
    set source [file join $repo maintenance jtag_flash_helper]
    set_param general.maxThreads 3
    create_project -in_memory -part xa7s50csga324-1Q
    read_verilog [list [file join $source upstream spiOverJtag_core.v] \
                       [file join $source upstream xilinx_spiOverJtag.v] \
                       [file join $source flexray_gateway_jtag_helper.v]]
    read_xdc [file join $source helper.xdc]
    synth_design -top flexray_gateway_jtag_helper -part xa7s50csga324-1Q
    opt_design
    place_design
    phys_opt_design
    route_design
    write_checkpoint -force [file join $output helper_routed.dcp]
    report_timing_summary -delay_type min_max -report_unconstrained \
        -file [file join $output timing_summary.rpt]
    report_drc -file [file join $output drc.rpt]
    report_methodology -file [file join $output methodology.rpt]
    report_utilization -file [file join $output utilization.rpt]
    report_io -file [file join $output io.rpt]
    set setup [get_timing_paths -delay_type max -max_paths 1]
    set hold [get_timing_paths -delay_type min -max_paths 1]
    if {![llength $setup] || ![llength $hold]} {error "No internal setup/hold timing paths"}
    set wns [get_property SLACK $setup]
    set whs [get_property SLACK $hold]
    if {$wns < 0 || $whs < 0} {error "Internal setup/hold timing failed"}
    if {[llength [get_drc_violations -quiet -filter {SEVERITY == Error}]]} {
        error "DRC errors"}
    # Structural check on actual implemented buffers, not HDL constants alone.
    foreach {port expected} {RELAY_DRV 1 O_CAN1_TX 1 CAN_STBY 1 FR_TX_0 1 FR_TX_1 1 FR_TXEN_0 1 FR_TXEN_1 1} {
        set buffer [get_cells -of_objects [get_nets -of_objects [get_ports $port]] -filter {REF_NAME == OBUF}]
        if {[llength $buffer] != 1} {error "Missing $port output buffer"}
        set drivers [get_pins -leaf -of_objects [get_nets -of_objects [get_pins $buffer/I]] -filter {DIRECTION == OUT}]
        set expected_type [expr {$expected ? "VCC" : "GND"}]
        set owner [get_cells -of_objects $drivers]
        if {[llength $owner] != 1 || [get_property REF_NAME $owner] ne $expected_type} {
            error "$port is not driven by $expected_type"}
        puts "HELPER_PIN_PASS $port=$expected"
    }
    set bit [file join $output spiOverJtag_xa7s50csga324_relay1_v1.bit]
    write_bitstream -force $bit
    puts "HELPER_BUILD_PASS WNS=$wns WHS=$whs bit=$bit"
    exit 0
} failure options]} {
    puts stderr "HELPER_BUILD_ERROR: $failure"
    puts stderr [dict get $options -errorinfo]
    exit 1
}
