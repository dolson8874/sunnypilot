# Third-party materials

The openFPGALoader base source and underlying JTAG/SPI HDL are from
https://github.com/trabucayre/openFPGALoader at commit
65b656e4f0b3a85bcf28e30702d0311abfb798d9. Original source and Apache-2.0 text are
included. This executable adds patches/require-v2-helper-reuse.patch to
src/xilinx.cpp: reused bridge access must report SpiOverJtag v2 before issuing
SPI flash commands. The unmodified upstream source remains in sources.tar.xz;
rebuild.py checks and applies the patch. All original license notices remain.

The selected relay0-repeater-v1 helper adds a board wrapper, plain FlexRay
forwarding and constraints from flexray-interceptor commit
9552042e9f22d84e9e2e994490482b9a87902c0e. Its original upstream HDL and Apache-2.0
text remain unchanged in helper_source/. The delivery metadata, source inputs
and build/test scripts are included with their provenance. The forwarding subset
comes from that project's operating design with override disabled; no MITM,
logging or CAN protocol logic is included. The retained, inactive relay1-v1
artifact and its metadata identify source 31eda9f70c6189825e812d329edab09614f335bc.
These board modifications apply to the helper, not the ARM tool's source.

Linked materials: libusb 1.0.27 (LGPL-2.1-or-later), libftdi 1.5 (library source
SPDX LGPL-2.1-only), zlib 1.3.1 (zlib license), Ubuntu glibc 2.39 and GCC runtime
libraries. Retained original notices are in licenses/. Corresponding upstream
and Ubuntu glibc source/patches are in sources.tar.xz, with material provenance
in build-info.json. GCC runtime exception text is retained with its copyright.
The build recipe permits rebuilding/relinking with modified libraries; no
runtime signature check prevents the owner from using a separately rebuilt tool.
Host hash pins must be deliberately updated for replacement artifacts.

Source URLs:
- https://github.com/libusb/libusb/releases/download/v1.0.27/libusb-1.0.27.tar.bz2
- https://www.intra2net.com/en/developer/libftdi/download/libftdi1-1.5.tar.bz2
- https://zlib.net/fossils/zlib-1.3.1.tar.gz
- https://archive.ubuntu.com/ubuntu/pool/main/g/glibc/glibc_2.39-0ubuntu8.dsc

These notices accompany the bundled tool; they do not change the license of
sunnypilot or the separately supplied Defender firmware.
