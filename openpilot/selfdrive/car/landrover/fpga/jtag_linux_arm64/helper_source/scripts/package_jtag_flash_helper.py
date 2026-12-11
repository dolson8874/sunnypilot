"""Package the local SRAM helper; never accesses hardware or the network."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import zipfile

from package_firmware import bit_payload, read_log


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--build-log', type=Path, required=True)
    parser.add_argument('--simulation-log', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    bit = output / 'spiOverJtag_xa7s50csga324_relay1_v1.bit'
    payload = bit_payload(bit)
    if b'\xaa\x99\x55\x66' not in payload or bytes.fromhex('300180010362f093') not in payload[:4096]:
        raise ValueError('Missing configuration sync/expected 7S50 IDCODE packet')
    build = read_log(args.build_log)
    marker = re.search(r'HELPER_BUILD_PASS WNS=([\d.]+) WHS=([\d.]+)', build)
    if not marker or 'HELPER_BUILD_ERROR' in build:
        raise ValueError('No successful native helper build')
    pins = ['RELAY_DRV','O_CAN1_TX','CAN_STBY','FR_TX_0','FR_TX_1','FR_TXEN_0','FR_TXEN_1']
    if not all('HELPER_PIN_PASS ' + pin + '=1' in build for pin in pins):
        raise ValueError('Missing implemented-pin proof')
    sim = read_log(args.simulation_log)
    checks = re.search(r'TEST_SUMMARY jtag_flash_helper failures=0 transactions=(\d+) pin_checks=(\d+)', sim)
    if not checks or int(checks[1]) < 13 or 'Fatal:' in sim:
        raise ValueError('No passing protocol/pin regression')
    drc_text = read_log(output/'drc.rpt')
    methodology_text = read_log(output/'methodology.rpt')
    if not re.search(r'Checks found:\s+0\b', drc_text):
        raise ValueError('Native DRC is not zero')
    method_count = re.search(r'Checks found:\s+(\d+)\b', methodology_text)
    if not method_count:
        raise ValueError('Missing methodology result')
    source_files = list((root/'maintenance/jtag_flash_helper').rglob('*'))
    source_files += [root/'scripts/build_jtag_flash_helper.tcl', Path(__file__),
                     root/'tests/jtag_flash_helper_tb.sv', root/'tests/run_jtag_helper_tests.ps1']
    inputs = {p.relative_to(root).as_posix(): digest(p) for p in sorted(source_files) if p.is_file()}
    metadata = {
        'schema': 1, 'kind': 'temporary-jtag-spi-sram-helper', 'helper_revision': 'relay1-v1',
        'fpga_part': 'xa7s50csga324-1Q', 'expected_jtag_idcode': '0x0362F093',
        'flash': 'MT25QL128', 'flash_bytes': 16*1024*1024, 'expected_jedec': '0x20BA18',
        'flash_program_width': 1, 'application_boot_width': 4, 'host_jtag_hz': 1000000,
        'upstream_commit': '65b656e4f0b3a85bcf28e30702d0311abfb798d9',
        'jtag_user1_protocol': 'unchanged upstream v2', 'jtag_user4_protocol_version': '02.00',
        'relay_pin': 'G16', 'relay_level': 1, 'flexray_forwarding': False,
        'flexray_txen_level': 1, 'flexray_txd_level': 1, 'can_standby_level': 1,
        'physical_bypass_verified': False, 'configuration_transition_verified': False,
        'hardware_programming_tested': False, 'external_io_timing_qualified': False,
        'operating_firmware_changed': False,
        'source_commit': subprocess.check_output(['git','rev-parse','HEAD'], cwd=root, text=True).strip(),
        'inputs_sha256': inputs,
        'build': {'tool': 'Vivado 2024.2', 'internal_wns_ns': float(marker[1]),
                  'internal_whs_ns': float(marker[2]), 'implemented_constant_outputs': pins,
                  'transactions': int(checks[1]), 'pin_checks': int(checks[2]),
                  'drc_violations': 0, 'methodology_warnings': int(method_count[1]),
                  'unqualified_items': ['physical JTAG/TAP reset behavior','SPI external I/O delays','relay contacts and reconfiguration'],
                  'build_log_sha256': digest(args.build_log), 'simulation_log_sha256': digest(args.simulation_log)},
        'file': {'name': bit.name, 'bytes': bit.stat().st_size, 'sha256': digest(bit)},
    }
    meta = output/'helper_info.json'
    meta.write_text(json.dumps(metadata, indent=2)+'\n', encoding='utf-8')
    readme = output/'README.txt'
    readme.write_text(
        'Temporary JTAG-to-SPI SRAM helper, relay1-v1.\n'
        'XA7S50CSGA324-1Q, MT25QL128 3V / expected JEDEC 20BA18.\n'
        'RELAY_DRV G16=1; FlexRay TXEN/TXD=1; CAN standby/TXD=1.\n'
        'No FlexRay forwarding or application firmware is included.\n'
        'Load as the programmer bridge, NOT as a flash boot image.\n'
        'OpenFPGALoader USER1/USER4 protocol unchanged. Flash writer x1.\n'
        'Update the host helper path, trusted SHA/size and provenance together.\n'
        'Relay contact direction and FPGA reconfiguration transitions are unmeasured.\n'
        'Physical JTAG/flash programming and vehicle operation have not been tested.\n'
        'Methodology: two inherited LUTAR-1 reset alerts and two TIMING-18 I/O alerts.\n'
        'Source and reproducible local build instructions: maintenance/jtag_flash_helper/README.md.\n', encoding='utf-8')
    license_path = output/'LICENSE'
    license_path.write_bytes((root/'maintenance/jtag_flash_helper/upstream/LICENSE').read_bytes())
    notice = output/'NOTICE.txt'
    notice.write_text(
        'Contains unchanged openFPGALoader JTAG/SPI HDL from trabucayre/openFPGALoader\n'
        'commit 65b656e4f0b3a85bcf28e30702d0311abfb798d9, Apache-2.0.\n'
        'Board wrapper and pin constraints added locally; upstream HDL unchanged.\n', encoding='utf-8')
    package = output/'jtag_helper_relay1_v1.zip'
    entries = [(bit, bit.name),(meta,meta.name),(readme,readme.name),(notice,notice.name),(license_path,'LICENSE')]
    sums = ''.join(digest(p)+'  '+name+'\n' for p,name in entries)
    with zipfile.ZipFile(package,'w',compression=zipfile.ZIP_DEFLATED) as archive:
        for p,name in entries:
            archive.write(p,name)
        archive.writestr('SHA256SUMS.txt',sums)
    with zipfile.ZipFile(package) as archive:
        if archive.testzip() is not None:
            raise ValueError('ZIP CRC mismatch')
        for p,name in entries:
            if hashlib.sha256(archive.read(name)).hexdigest() != digest(p):
                raise ValueError('ZIP entry mismatch')
    (output/'SHA256SUMS.txt').write_text(sums+digest(package)+'  '+package.name+'\n', encoding='ascii')
    print(json.dumps({'bit':metadata['file'],'zip':{'name':package.name,'bytes':package.stat().st_size,'sha256':digest(package)},'build':metadata['build']}))


if __name__ == '__main__':
    main()
