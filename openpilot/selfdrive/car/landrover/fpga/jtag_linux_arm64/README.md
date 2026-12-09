# Bundled C3 Linux/ARM64 JTAG tool

These files are prepared for the C3 TICI FlexRay WIP only. Local software and
file-integrity checks passed. Target execution, USB/JTAG access and physical
flash/boot tests are pending.
Preparing this bundle is not a hardware-success result.

- `openFPGALoader-aarch64`: statically linked Linux ARM64 executable, built from
  upstream commit `65b656e4f0b3a85bcf28e30702d0311abfb798d9` without source changes.
  FTDI and Xilinx support are enabled; udev, USB scanning and unrelated backends
  are disabled. Windows, a system package installation and a compiler are not
  needed on the comma device.
- `spiOverJtag_xc7s50csga324.bit`: the decompressed package-specific upstream
  helper from that commit. This is the temporary JTAG-to-flash bridge, separate
  from the Defender firmware image in opendbc. It was not rebuilt with Vivado.
- `build-info.json`: source/toolchain/material versions, file lengths and hashes.
  Artifact hashes were generated while packaging and independently checked
  during local software validation. This file does not grant trust: host code pins executable/helper
  hashes separately in `tool_bundle.py`.
- `sources.tar.xz`: upstream source, the selected helper input, libusb/libftdi/zlib
  source archives, and glibc source plus Ubuntu patches. Other targets' prebuilt
  FPGA images are omitted. No user logs, private keys or user device serials are included.
- `licenses/`: original notices and license texts, including static runtime
  notices. The LGPL dependency sources are included for rebuilding/relinking.
- `rebuild.py`: development-host build recipe; never runs the target or USB tools.

The host selects the configured FT4232H interface A and checks the single FPGA
IDCODE `0x0362F093` plus flash JEDEC `0x20BA18` before programming. The production
part reported by the FPGA project is `xa7s50csga324-1Q`; the backend/helper uses
its `xc7s50csga324` package identifier. IDCODE does not prove package, speed grade,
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
CMake, make and pkg-config:

```sh
python3 rebuild.py --cross-root /path/to/extracted-toolchain \
  --work-dir /tmp/new-c3-jtag-build --output /tmp/new-c3-jtag-artifacts
```

Both output directories must be new. The command builds only; it does not run
regression tests, execute the ARM tool, access hardware or replace host hash pins.
It is a source rebuild recipe, not a claim of bit-for-bit reproducibility. Any
replacement artifact needs its own pins and final validation before publication.
