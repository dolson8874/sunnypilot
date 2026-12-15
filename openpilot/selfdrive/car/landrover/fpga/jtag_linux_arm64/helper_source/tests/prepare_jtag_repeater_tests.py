"""Reuse the full known SPI regression with the repeater wrapper/fixture.

Only the simulation DUT, maintenance pin oracle and coverage completion change.
The 13 host-framed SPI operations remain identical to the earlier helper test.
"""
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]
source = root/'tests/jtag_flash_helper_tb.sv'
text = source.read_text(encoding='utf-8')


def replace_once(old, new):
    global text
    if text.count(old) != 1:
        raise RuntimeError('Original SPI test changed; review adaptation: ' + old[:70])
    text = text.replace(old, new)


replace_once('module jtag_flash_helper_tb;', 'module jtag_flash_repeater_tb;')
replace_once('flexray_gateway_jtag_helper dut (',
             (root/'tests/jtag_repeater_fixture.svh').read_text(encoding='utf-8') +
             '\n    flexray_gateway_jtag_repeater dut (')
replace_once('        .FR_TX_0(tx0)',
             '        .CLK12M(clk12),.FR_RX_0(rx0),.FR_RX_1(rx1),.O_CAN1_RX(can_rx),\n        .FR_TX_0(tx0)')
replace_once("if ({relay,can_tx,can_stby,tx0,tx1,txen0,txen1} !== 7'b1111111)",
             "if ({relay,can_tx,can_stby} !== 3'b011)")
replace_once('        if(comparisons<1000)', '        check_repeater_completion();\n        if(comparisons<1000)')
replace_once('TEST_SUMMARY jtag_flash_helper failures=0', 'TEST_SUMMARY jtag_flash_repeater failures=0')
Path(sys.argv[1]).write_text(text, encoding='utf-8')
print('SPI_TEST_REUSED_UNCHANGED_OPERATIONS 13')
