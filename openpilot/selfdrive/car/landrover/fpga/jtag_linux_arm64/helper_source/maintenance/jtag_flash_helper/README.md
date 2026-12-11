# MT25QL128 JTAG-SPI helper — relay 1

This is a temporary **FPGA configuration SRAM** helper for the existing
XA7S50CSGA324-1Q / MT25QL128 (128 Mbit, 16 MiB, expected JEDEC `20 BA 18`) board.
It wraps the pinned openFPGALoader SPI-over-JTAG implementation without changing
its USER1 data protocol or USER4 `02.00` protocol version. The programmer sends
SPI commands for erase, program, status and readback. Flash access is **x1**;
the application image can still boot in SPIx4 mode.

The user's final instruction selects **RELAY_DRV=1**, superseding the initial
relay-0 proposal. The helper holds G16 high after configuration, disables both
FlexRay transmitters (`TXEN=1`, `TXD=1`), and sets CAN standby/TXD high. It has no
FlexRay forwarding, steering/HUD patches, CAN update engine or application log
collector. The production firmware, its relay-0 behavior and 2.0.0/build2 identity
are unchanged. The helper does not need the board's 12 MHz oscillator.

Actual relay contact polarity is unmeasured. **Relay=1 is a requested electrical
output level, not proof of a working physical bypass.** During full FPGA
reconfiguration, the previous/helper circuit cannot guarantee the same pin
state. External bias, relay contacts and the configuration transition must be
checked on the board. The helper does not establish uninterrupted vehicle
communication or explain/fix the earlier USB disappearance.

## Local checks and build

Use at most three logical CPUs total, affinity mask `0x38` and BelowNormal on
this verified six-logical-CPU PC. Do not use that mask on a different PC without
checking its processor layout. The test launcher applies this limit itself.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_jtag_helper_tests.ps1
$taskProcess = [System.Diagnostics.Process]::GetCurrentProcess()
$taskProcess.ProcessorAffinity = [IntPtr]56
$taskProcess.PriorityClass = 'BelowNormal'
C:/Xilinx/Vivado/2024.2/bin/vivado.bat -mode batch -nojournal -notrace -source scripts/build_jtag_flash_helper.tcl -tclargs builds/jtag_helper_relay1_v1
```

The testbench uses the real unchanged bridge with driven simulation BSCAN
endpoints and a limited SPI flash command fixture. It checks USER4 version,
JEDEC, WREN/status, 256-byte programming, readback, 64 KiB erase, both finite
header modes, continuous polling, interrupted-transfer recovery and fixed
maintenance outputs during transactions. It is not an MT25QL128 electrical
model or a physical JTAG-chain/board test.

The build checks native DRC and internal setup/hold timing and traces actual
implemented output buffers to VCC. Physical SPI I/O timing is not qualified;
no invented I/O delay budgets or global timing exceptions silence that gap.
The 1 MHz DRCK constraints match the current host setting. Reports and routed
checkpoint are local evidence, not delivery firmware.

The first routed result has DRC 0 and four methodology warnings: two inherited
`LUTAR-1` alerts from the unchanged core's BSCAN-controlled asynchronous reset,
and two `TIMING-18` alerts for unqualified CS/MOSI external output timing. They
are reported, not waived. RTL simulation drives BSCAN signals ideally; physical
TAP/reset hazards and flash I/O margins still require board qualification.

## Sunnypilot handoff

The resulting `spiOverJtag_xa7s50csga324_relay1_v1.bit` replaces only the temporary
bridge used by openFPGALoader. It is **not** the application BIN/MCS and must not
be written as the boot image. No custom flash partition or resident monitor is
introduced. The existing programmer's selected custom bridge path can point to
this file, after the responsible host integration updates the independently
pinned helper SHA-256, size, provenance/notice and board profile together.
Copying over a file while retaining the old trusted hash will fail validation.

Do not treat this as drop-in hardware validation. First check the relay=1 contact
path, configuration-time state, the actual chain/JEDEC, flash readback and
application reboot on an authorized bench. This task does not program hardware.

## Upstream provenance

`upstream/` contains byte-for-byte copies of two HDL files and LICENSE from
`trabucayre/openFPGALoader` commit
`65b656e4f0b3a85bcf28e30702d0311abfb798d9` (Apache-2.0).
`upstream/provenance.json` records the downloaded archive and copied-file hashes.
The package-specific reference BIT from that commit hashes to
`2b712bcc0503429ed1859d569dd86aafa0adc002366363ef45e331727e702f27`, matching
the existing shared sunnypilot bundle record. That upstream top has no relay
port/assignment. Its unused pin is not an actively controlled relay 0/1.

Local additions are `flexray_gateway_jtag_helper.v`, `helper.xdc`, the dedicated
build/test/package scripts and this documentation. Upstream files are unchanged.
