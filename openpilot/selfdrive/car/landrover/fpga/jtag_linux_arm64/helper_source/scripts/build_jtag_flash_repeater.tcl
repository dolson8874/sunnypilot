# Offline helper build only; never opens a hardware target or writes flash.
if {[catch {
    if {[llength $argv] != 1} {error "Expected output directory"}
    set repo [file normalize [file join [file dirname [info script]] ..]]
    set output [file normalize [lindex $argv 0]]
    file mkdir $output
    set old [file join $repo maintenance jtag_flash_helper]
    set source [file join $repo maintenance jtag_flash_repeater]
    set_param general.maxThreads 3
    create_project -in_memory -part xa7s50csga324-1Q
    read_vhdl -vhdl2008 [file join $source flexray_repeater.vhd]
    read_verilog [list [file join $old upstream spiOverJtag_core.v] \
        [file join $old upstream xilinx_spiOverJtag.v] \
        [file join $source flexray_gateway_jtag_repeater.v]]
    read_xdc [file join $old helper.xdc]
    read_xdc [file join $source repeater.xdc]
    synth_design -top flexray_gateway_jtag_repeater -part xa7s50csga324-1Q
    opt_design
    place_design
    phys_opt_design
    route_design
    write_checkpoint -force [file join $output helper_routed.dcp]
    report_timing_summary -delay_type min_max -report_unconstrained -file [file join $output timing_summary.rpt]
    report_drc -file [file join $output drc.rpt]
    report_methodology -file [file join $output methodology.rpt]
    report_cdc -details -file [file join $output cdc.rpt]
    report_utilization -file [file join $output utilization.rpt]
    report_io -file [file join $output io.rpt]
    set setup [get_timing_paths -delay_type max -max_paths 1]
    set hold [get_timing_paths -delay_type min -max_paths 1]
    if {![llength $setup] || ![llength $hold]} {error "No internal timing paths"}
    set wns [get_property SLACK $setup]
    set whs [get_property SLACK $hold]
    if {$wns < 0 || $whs < 0} {error "Internal setup/hold failed"}
    if {[llength [get_drc_violations -quiet -filter {SEVERITY == Error}]]} {error "DRC errors"}
    foreach {port type level} {RELAY_DRV GND 0 O_CAN1_TX VCC 1 CAN_STBY VCC 1} {
        set buffer [get_cells -of_objects [get_nets -of_objects [get_ports $port]] -filter {REF_NAME == OBUF}]
        if {[llength $buffer] != 1} {error "Missing output buffer $port"}
        set drivers [get_pins -leaf -of_objects [get_nets -of_objects [get_pins $buffer/I]] -filter {DIRECTION == OUT}]
        set owner [get_cells -of_objects $drivers]
        if {[llength $owner] != 1 || [get_property REF_NAME $owner] ne $type} {error "Wrong constant driver $port"}
        puts "REPEATER_PIN_PASS $port=$level"
    }
    foreach port {FR_TX_0 FR_TX_1 FR_TXEN_0 FR_TXEN_1} {
        set buffer [get_cells -of_objects [get_nets -of_objects [get_ports $port]] -filter {REF_NAME == OBUF}]
        if {[llength $buffer] != 1} {error "Missing repeater output $port"}
        set drivers [get_cells -of_objects [get_pins -leaf -of_objects [get_nets -of_objects [get_pins $buffer/I]] -filter {DIRECTION == OUT}]]
        if {[llength $drivers] != 1 || [get_property REF_NAME $drivers] in {VCC GND}} {error "Repeater output is constant $port"}
        puts "REPEATER_DYNAMIC_PASS $port"
    }
    if {[get_property DIRECTION [get_ports O_CAN1_RX]] ne "IN"} {error "CAN RX must be input-only"}
    set rx_outputs [get_cells -of_objects [get_nets -of_objects [get_ports O_CAN1_RX]] -filter {REF_NAME =~ OBUF*}]
    if {[llength $rx_outputs] != 0} {error "Unexpected output buffer on CAN RX"}
    puts "REPEATER_CAN_PASSIVE_PASS TX=1 STBY=1 RX=INPUT"
    set bit [file join $output spiOverJtag_xa7s50csga324_relay0_repeater_v1.bit]
    write_bitstream -force $bit
    puts "REPEATER_BUILD_PASS WNS=$wns WHS=$whs bit=$bit"
    exit 0
} failure options]} {
    puts stderr "REPEATER_BUILD_ERROR: $failure"
    puts stderr [dict get $options -errorinfo]
    exit 1
}
