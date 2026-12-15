# Used together with ../jtag_flash_helper/helper.xdc for flash/TX/relay/CAN pins.
set_property -dict {PACKAGE_PIN R2 IOSTANDARD LVCMOS33} [get_ports CLK12M]
set_property -dict {PACKAGE_PIN L4 IOSTANDARD LVCMOS33} [get_ports FR_RX_0]
set_property -dict {PACKAGE_PIN K1 IOSTANDARD LVCMOS33} [get_ports FR_RX_1]
set_property -dict {PACKAGE_PIN M2 IOSTANDARD LVCMOS33 PULLUP FALSE PULLDOWN FALSE} [get_ports O_CAN1_RX]
create_clock -name board12 -period 83.333 [get_ports CLK12M]
set_input_jitter [get_clocks board12] 0.83333
# External PHY and configuration-transition timing remains unqualified.
# Preserve normal clock timing. No clock-wide false-path exceptions.
