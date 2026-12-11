# Bundled C3 Linux/ARM64 JTAG tool

These files are prepared for the C3 TICI FlexRay WIP only. Local software and
file-integrity checks passed. Target execution, USB/JTAG access and physical
flash/boot tests are pending.
Preparing this bundle is not a hardware-success result.

- `openFPGALoader-aarch64`: statically linked Linux ARM64 executable, built from
  upstream commit `65b656e4f0b3a85bcf28e30702d0311abfb798d9` with the included
  `patches/require-v2-helper-reuse.patch`. The patch refuses `--skip-load-bridge`
  flash access before any SPI flash command if USER4 does not report v2. It does
  not change FTDI setup, the helper BIT, the flash layout or the initial clock.
  FTDI and Xilinx support are enabled; udev, USB scanning and unrelated backends
  are disabled. Windows, a system package installation and a compiler are not
  needed on the comma device.
- `spiOverJtag_xa7s50csga324_relay0_repeater_v1.bit`: selected board-specific
  temporary SRAM bridge, built from helper source
  `9552042e9f22d84e9e2e994490482b9a87902c0e`. It retains upstream USER1 v2 /
  USER4 `02.00`, fixes G16 relay to 0 and forwards unmodified FlexRay bits after
  configuration and clock lock. The independent forwarding clock uses the board's
  12 MHz input to produce 80 MHz; JTAG remains 1 MHz. It has no MITM, logging,
  CAN transmitter or ACK logic. CAN TX/standby stay at 1 and RX is input-only
  without pull. This temporary image is not the operational flash BIN.
- `helper_info.json` and `helper_source/`: selected helper provenance and its
  sixteen hash-identified build/test/source inputs, plus retained legacy inputs.
  Source bytes are preserved through Git checkout. The selected helper is
  319097 bytes, SHA-256
  `af30bb157318a69effa7dfc5217b2e93ef402a302bc99fc05d3e909e0def089d`.
  The FPGA team's simulations/STA are recorded in metadata; this host integration
  does not rerun them or establish relay contacts, physical CAN non-interference,
  external I/O timing, physical flash access or USB reliability. Forwarding stops
  during initial whole-FPGA reconfiguration and final application boot.
- `spiOverJtag_xa7s50csga324_relay1_v1.bit` and `helper_info-relay1.json`:
  retained relay1-v1 artifact/provenance from source
  `31eda9f70c6189825e812d329edab09614f335bc`, 271931 bytes, SHA-256
  `70990acdfbc1cb1f692b59e31032ef2ede515e85229d4d16d2b7e4632478c9ab`.
  This legacy image has no FlexRay forwarding. It is inactive and is never
  selected automatically if the active repeater is missing or invalid.
- `build-info.json`: source/toolchain/material versions, file lengths and hashes.
  Artifact hashes were generated while packaging and independently checked
  during local software validation. This file does not grant trust: host code pins executable/helper
  hashes separately in `tool_bundle.py`.
- `sources.tar.xz`: upstream source with its original helper input, libusb/libftdi/zlib
  source archives, and glibc source plus Ubuntu patches. Other targets' prebuilt
  FPGA images are omitted. No user logs, private keys or user device serials are included.
- `licenses/`: original notices and license texts, including static runtime
  notices. The LGPL dependency sources are included for rebuilding/relinking.
- `rebuild.py`: development-host build recipe; never runs the target or USB tools.

The host selects the configured FT4232H interface A and checks the single FPGA
IDCODE `0x0362F093` plus flash JEDEC `0x20BA18` before programming. The production
part reported by the FPGA project is `xa7s50csga324-1Q`; the backend/helper uses
its existing `xc7s50csga324` alias; the delivered BIT header identifies `xa7s50csga324`. IDCODE does not prove package, speed grade,
PCB revision or authenticity. The PCB revision remains unspecified in metadata.
The flash is MT25QL128/16 MiB, image offset 0, erase end 0x180000. Its initial
JTAG clock is 1 MHz, separate from the unchanged B/SPI logging clock of 7.5 MHz.
The backend writes flash in x1 mode; the firmware boot setting remains SPIx4.

No EEPROM programming utility is bundled or invoked. FTDI initialization resets
and purges the selected interface; no whole-USB-device reset or global driver
unbind is added. The logger releases the device before the updater owns it.

## Rebuild on the development PC

Extract an Ubuntu ARM64 GCC-13 cross toolchain into a private directory, retaining
its `usr/bin`, `usr/lib*` and `usr/aarch64-linux-gnu` layout. Package versions and
hashes are recorded in build-info.json. On an x86_64 Linux host with Python 3.12,
CMake, make, Git and pkg-config:

```sh
python3 rebuild.py --cross-root /path/to/extracted-toolchain \
  --work-dir /tmp/new-c3-jtag-build --output /tmp/new-c3-jtag-artifacts
```

The helper directory defaults to this bundle; `--helper-dir` may specify another
complete delivery matching the independent host pins. The recipe checks and
copies the board helper, metadata and source inputs. It never restores the generic
upstream helper as a fallback. Building the BIT itself requires the FPGA build
recipe and Vivado; this script only rebuilds the ARM tool.

Both output directories must be new. The command verifies/applies the pinned tool patch and builds only; it does not run
regression tests, execute the ARM tool, access hardware or replace host hash pins.
It is a source rebuild recipe, not a claim of bit-for-bit reproducibility. Any
replacement artifact needs its own pins and final validation before publication.
