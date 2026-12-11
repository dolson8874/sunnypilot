"""Package the relay0 SRAM bridge/repeater; no network or hardware access."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import zipfile

sys.dont_write_bytecode = True
from package_firmware import bit_payload, read_log


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--build-log', type=Path, required=True)
    p.add_argument('--simulation-log', type=Path, required=True)
    args = p.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.output.resolve()
    bit = out/'spiOverJtag_xa7s50csga324_relay0_repeater_v1.bit'
    payload = bit_payload(bit)
    if b'\xaa\x99\x55\x66' not in payload or bytes.fromhex('300180010362f093') not in payload[:4096]:
        raise ValueError('Missing configuration sync/7S50 IDCODE')
    log = read_log(args.build_log)
    timing = re.search(r'REPEATER_BUILD_PASS WNS=([\d.]+) WHS=([\d.]+)',log)
    required = ['REPEATER_PIN_PASS RELAY_DRV=0','REPEATER_PIN_PASS O_CAN1_TX=1',
                'REPEATER_PIN_PASS CAN_STBY=1','REPEATER_CAN_PASSIVE_PASS TX=1 STBY=1 RX=INPUT']
    required += ['REPEATER_DYNAMIC_PASS '+s for s in ('FR_TX_0','FR_TX_1','FR_TXEN_0','FR_TXEN_1')]
    if not timing or 'REPEATER_BUILD_ERROR' in log or not all(s in log for s in required):
        raise ValueError('Missing implementation/timing/CAN/forwarding proof')
    io_lines=read_log(out/'io.rpt').splitlines()
    rx_row=next((s for s in io_lines if '| M2 ' in s and 'O_CAN1_RX' in s),'')
    if not all(s in rx_row for s in ('INPUT','LVCMOS33','NONE')):
        raise ValueError('CAN RX input/no-pull IO report not found')
    sim = read_log(args.simulation_log)
    spi = re.search(r'TEST_SUMMARY jtag_flash_repeater failures=0 transactions=(\d+) pin_checks=(\d+)',sim)
    traffic = re.search(r'REPEATER_TRAFFIC_PASS packets0=(\d+) packets1=(\d+) bit_checks=(\d+) echo_ns=25/50/75 reset=PASS',sim)
    if not spi or not traffic or 'Fatal:' in sim or int(spi[1])<13:
        raise ValueError('No passing combined SPI/repeater/CAN test')
    files = list((root/'maintenance/jtag_flash_repeater').rglob('*'))
    files += list((root/'maintenance/jtag_flash_helper/upstream').rglob('*'))
    files += [root/s for s in ('maintenance/jtag_flash_helper/helper.xdc',
                              'scripts/build_jtag_flash_repeater.tcl', 'scripts/package_jtag_flash_repeater.py',
                              'tests/jtag_flash_helper_tb.sv','tests/jtag_repeater_fixture.svh',
                              'tests/prepare_jtag_repeater_tests.py','tests/run_jtag_repeater_tests.ps1')]
    inputs = {s.relative_to(root).as_posix():digest(s) for s in sorted(files) if s.is_file()}
    counts = {}
    for name in ('drc','methodology'):
        m = re.search(r'Checks found:\s+(\d+)\b',read_log(out/(name+'.rpt')))
        if not m: raise ValueError('Missing native '+name+' result')
        counts[name]=int(m[1])
    meta = {
        'schema':1,'kind':'temporary-jtag-spi-sram-helper-with-plain-repeater',
        'helper_revision':'relay0-repeater-v1','fpga_part':'xa7s50csga324-1Q',
        'expected_jtag_idcode':'0x0362F093','flash':'MT25QL128','flash_bytes':16777216,
        'expected_jedec':'0x20BA18','flash_program_width':1,'application_boot_width':4,
        'jtag_channel':'FT4232H A','host_jtag_hz':1000000,'board_clock_hz':12000000,
        'forwarding_clock_hz':80000000,'jtag_user4_protocol_version':'02.00',
        'relay_level':0,'flexray_forwarding':True,'frame_modification':False,'logging':False,
        'can_tx_level':1,'can_standby_level':1,'can_rx':'M2 input-only, no pull',
        'can_protocol_transmit_or_ack':False,'configuration_transition_continuity_verified':False,
        'hardware_programming_tested':False,'physical_can_noninterference_measured':False,
        'external_io_timing_qualified':False,'operating_firmware_changed':False,
        'source_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),
        'inputs_sha256':inputs,'upstream_commit':'65b656e4f0b3a85bcf28e30702d0311abfb798d9',
        'file':{'name':bit.name,'bytes':bit.stat().st_size,'sha256':digest(bit)},
        'build':{'tool':'Vivado 2024.2','internal_wns_ns':float(timing[1]),'internal_whs_ns':float(timing[2]),
                 'native_drc_errors':0,'native_drc_checks':counts['drc'],'methodology_checks':counts['methodology'],
                 'spi_transactions':int(spi[1]),'maintenance_pin_checks':int(spi[2]),
                 'synthetic_bursts_0':int(traffic[1]),'synthetic_bursts_1':int(traffic[2]),
                 'active_sample_checks':int(traffic[3]),'echo_ns':[25,50,75],
                 'build_log_sha256':digest(args.build_log),'simulation_log_sha256':digest(args.simulation_log)}}
    info=out/'helper_info.json';info.write_text(json.dumps(meta,indent=2)+'\n',encoding='utf-8')
    readme=out/'README.txt'
    readme.write_text(
        'Temporary SRAM JTAG-SPI helper with plain bidirectional FlexRay repeater.\n'
        'RELAY_DRV=0; no MITM rewriting, no frame/log collector.\n'
        'CAN_STBY=1, CAN_TX=1, CAN_RX=input only; no CAN TX/ACK engine.\n'
        'XA7S50CSGA324-1Q / MT25QL128 3V 16MiB / FT4232H Channel A JTAG 1MHz.\n'
        'Board clock 12MHz -> 80MHz. Upstream USER1 v2 / USER4 02.00 unchanged.\n'
        'Flash writer x1; application boot x4. Load as bridge, NOT as flash boot image.\n'
        'Update host bridge path, independent hash/size and provenance together.\n'
        'Repeater runs only AFTER helper configuration and clock lock.\n'
        'Full configuration/boot gaps remain; physical bus and relay are unmeasured.\n'
        'See helper_info.json and maintenance/jtag_flash_repeater/README.md.\n',encoding='utf-8')
    license_file=out/'LICENSE';license_file.write_bytes((root/'maintenance/jtag_flash_helper/upstream/LICENSE').read_bytes())
    notice=out/'NOTICE.txt';notice.write_text(
        'Unchanged Apache-2.0 openFPGALoader HDL from commit 65b656e4f0b3a85bcf28e30702d0311abfb798d9.\n'
        'Local wrapper, relay0 constraints and plain forwarding added; upstream HDL unchanged.\n',encoding='utf-8')
    entries=[bit,info,readme,license_file,notice]
    sums=''.join(digest(s)+'  '+s.name+'\n' for s in entries)
    package=out/'jtag_helper_relay0_repeater_v1.zip'
    with zipfile.ZipFile(package,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for s in entries: z.write(s,s.name)
        z.writestr('SHA256SUMS.txt',sums)
    with zipfile.ZipFile(package) as z:
        if z.testzip() is not None: raise ValueError('ZIP CRC failure')
        for s in entries:
            if hashlib.sha256(z.read(s.name)).hexdigest()!=digest(s): raise ValueError('ZIP file mismatch')
    (out/'SHA256SUMS.txt').write_bytes((sums+digest(package)+'  '+package.name+'\n').encode('ascii'))
    print(json.dumps({'bit':meta['file'],'zip_sha256':digest(package),'build':meta['build']}))


if __name__=='__main__': main()
