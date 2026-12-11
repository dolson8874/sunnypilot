# Relay0 helper with plain FlexRay repeater

This temporary SRAM image combines the existing MT25QL128 JTAG-to-SPI bridge
with **unmodified-bit, bidirectional FlexRay forwarding**. It contains no LKAS,
HUD, torque, cruise or other frame rewriting, no CAN command receiver and no
logging FIFO. The operating 2.0.0/build2 firmware is unchanged.

The user's final selection is **RELAY_DRV=0**, matching the operating firmware.
The earlier relay1 helper is preserved separately. This image uses the same
12 MHz board input and 80 MHz forwarding clock ratio as the operating design.
It retains the operating forwarding equations with override fixed false,
eight-clock echo history and 80-clock TXEN idle hold. The JTAG/SPI bridge clock
is independent, so flash transactions do not stop the running repeater.

## CAN non-interference design

- `CAN_STBY=1` and `O_CAN1_TX=1` are constant outputs.
- `O_CAN1_RX` is input-only, with pull-up/down disabled in its constraint.
- There is no CAN serializer, ACK circuit or command state machine.
- Native implementation checks trace TX/standby to VCC, check RX direction and
  reject an output buffer on RX. Simulation toggles CAN RX while checking the
  fixed outputs, forwarding and SPI transactions.

This establishes the logic intent, not a physical bus measurement. Wiring,
transceiver standby behavior, external loads and actual CAN/FlexRay signals
still require an authorized bench test.

## Configuration transition

The repeater operates **after the helper is configured and its clock locks**.
It does not run during the full initial FPGA reconfiguration or final boot back
to the application. Those gaps remain. Relay=0 is a requested electrical level;
the actual relay contact mapping and configuration-time pin state are not
measured here. This is not a claim of uninterrupted vehicle communication.

## Build and checks

On this six-logical-CPU PC, keep all heavy task processes within the same mask
`0x38` and BelowNormal priority, at most three logical CPUs total. Recompute the
mask on another PC. The test launcher sets the current PC limit itself.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_jtag_repeater_tests.ps1
$taskProcess = [System.Diagnostics.Process]::GetCurrentProcess()
$taskProcess.ProcessorAffinity = [IntPtr]56
$taskProcess.PriorityClass = 'BelowNormal'
C:/Xilinx/Vivado/2024.2/bin/vivado.bat -mode batch -nojournal -notrace -source scripts/build_jtag_flash_repeater.tcl -tclargs builds/jtag_helper_relay0_repeater_v1
```

The simulation reuses the previous 13 real-host-framed SPI command tests and
adds alternating 96-bit patterns at eight samples/bit with 25/50/75 ns local PHY
echo. It compares every active sample with the original stimulus, checks no
echo propagation in the opposite direction, TXEN idle release and loss-of-lock
reset. These bursts are synthetic data patterns, not a vehicle cluster model
or full legal FlexRay frame/CRC qualification.

Native checks cover internal setup/hold, DRC, clocks, CDC, actual constant and
dynamic output drivers. Board-level SPI/FlexRay I/O delays are not invented or
hidden. Reports record unqualified external timing and inherited upstream
asynchronous reset warnings.

The routed result has DRC 0 and four methodology warnings: two unchanged-core
LUTAR-1 reset alerts and two TIMING-18 SPI output-delay alerts. No waiver or
fabricated board timing budget removes them. CAN RX is unused logically and its
net may be trimmed; native IO reporting still lists M2 as INPUT with no pull.

## Host delivery

The output is `spiOverJtag_xa7s50csga324_relay0_repeater_v1.bit`, for temporary
FPGA SRAM loading via **FT4232H Channel A/JTAG**. The host erases/programs/verifies
MT25QL128 over x1 SPI through this bridge. The application image can boot x4.
Channel B remains the separate logger connection; this helper emits no logs.

Update the host's bridge path, independent trusted SHA/size, provenance/notice
and rebuild input together. USER1 v2 / USER4 `02.00` protocol is unchanged, so
that version alone does not identify this board-specific image. It is not a
flash boot image or a change to the application's version. Independent readback
and job/device guards remain required. Loading the helper repeatedly still
reconfigures the FPGA; repeater inclusion does not remove the host reloads.

## Source provenance

The bridge uses byte-identical Apache-2.0 HDL in
`../jtag_flash_helper/upstream`, pinned to openFPGALoader commit
`65b656e4f0b3a85bcf28e30702d0311abfb798d9`. See that directory's LICENSE and
provenance.json. Its original bridge and the relay1 wrapper are not modified.
The forwarding subset is derived from this repository's operating
`flexray_interceptor.vhd` with override=false; all frame-processing and logging
blocks are excluded.
