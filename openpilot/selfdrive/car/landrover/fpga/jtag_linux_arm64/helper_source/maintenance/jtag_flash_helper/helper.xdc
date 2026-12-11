# MT25QL128 configuration pins: unchanged upstream CSGA324 mapping.
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property -dict {PACKAGE_PIN M13 IOSTANDARD LVCMOS33} [get_ports csn]
set_property -dict {PACKAGE_PIN K17 IOSTANDARD LVCMOS33} [get_ports sdi_dq0]
set_property -dict {PACKAGE_PIN K18 IOSTANDARD LVCMOS33} [get_ports sdo_dq1]
set_property -dict {PACKAGE_PIN L14 IOSTANDARD LVCMOS33} [get_ports wpn_dq2]
set_property -dict {PACKAGE_PIN M15 IOSTANDARD LVCMOS33} [get_ports hldn_dq3]

# Existing operating project pin assignments; relay contact mapping unknown.
set_property -dict {PACKAGE_PIN G16 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports RELAY_DRV]
set_property -dict {PACKAGE_PIN K4 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports FR_TX_0]
set_property -dict {PACKAGE_PIN K2 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports FR_TX_1]
set_property -dict {PACKAGE_PIN K3 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports FR_TXEN_0]
set_property -dict {PACKAGE_PIN L1 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports FR_TXEN_1]
set_property -dict {PACKAGE_PIN M3 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports O_CAN1_TX]
set_property -dict {PACKAGE_PIN M1 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports CAN_STBY]

# Current host is pinned to 1 MHz JTAG. These are DRCK endpoints, not board
# clock-domain exceptions. No clock-wide false paths are introduced.
create_clock -name jtag_drck -period 1000.000 [get_pins bridge/bscane2_inst/DRCK]
create_clock -name version_drck -period 1000.000 [get_pins bridge/bscane2_version/DRCK]
# Physical transceiver/flash I/O delays are not qualified here. Report them
# as unqualified; do not fabricate board timing budgets to silence warnings.
