#!/usr/bin/env python3
"""Rebuild the bundled C3 JTAG tool on an x86_64 Linux development host.

Uses the included sources and an extracted Ubuntu ARM64 cross toolchain.
This script never executes the target binary or opens a USB device.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tarfile
from pathlib import Path


def run(argv, *, cwd, env):
  subprocess.run([str(x) for x in argv], cwd=cwd, env=env, check=True)


def unpack(archive, directory):
  with tarfile.open(archive) as source:
    source.extractall(directory, filter='data')


def apply_tool_patch(source: Path):
  import runpy
  root = Path(__file__).resolve().parent
  pins = runpy.run_path(str(root.parent / 'tool_bundle.py'))
  patch = root / 'patches/require-v2-helper-reuse.patch'
  if hashlib.sha256(patch.read_bytes()).hexdigest() != pins['TOOL_PATCH_SHA256']:
    raise ValueError('FPGA tool patch integrity check failed')
  subprocess.run(['git', 'apply', '--check', str(patch)], cwd=source, check=True)
  subprocess.run(['git', 'apply', str(patch)], cwd=source, check=True)


def copy_helper(helper_dir: Path, output: Path):
  """Rebuilding the tool must not silently restore the generic upstream helper."""
  # The development recipe uses the same independent pins as the host.
  import runpy
  pins = runpy.run_path(str(Path(__file__).resolve().parent.parent / 'tool_bundle.py'))
  name = pins['HELPER_NAME']
  data = (helper_dir / name).read_bytes()
  if len(data) != pins['HELPER_BYTES'] or hashlib.sha256(data).hexdigest() != pins['HELPER_SHA256']:
    raise ValueError('Pinned board helper integrity check failed')
  info = json.loads((helper_dir / 'helper_info.json').read_text())
  if (info['source_commit'] != pins['HELPER_SOURCE_COMMIT'] or info['upstream_commit'] != pins['SOURCE_COMMIT']
      or info['file'] != {'name': name, 'bytes': len(data), 'sha256': pins['HELPER_SHA256']}):
    raise ValueError('Pinned board helper provenance does not match')
  for rel, expected in info['inputs_sha256'].items():
    path = Path(rel)
    if path.is_absolute() or '..' in path.parts:
      raise ValueError('Invalid helper source path')
    if hashlib.sha256((helper_dir / 'helper_source' / path).read_bytes()).hexdigest() != expected:
      raise ValueError('Helper source integrity check failed')
  (output / name).write_bytes(data)
  (output / name).chmod(0o644)
  shutil.copyfile(helper_dir / 'helper_info.json', output / 'helper_info.json')
  shutil.copytree(helper_dir / 'helper_source', output / 'helper_source')


def build(cross_root: Path, work: Path, output: Path, sources: Path, helper_dir: Path):
  work.mkdir(parents=True, exist_ok=False)
  output.mkdir(parents=True, exist_ok=False)
  cross_root = cross_root.resolve()
  work, output = work.resolve(), output.resolve()
  unpack(sources, work)
  apply_tool_patch(work / 'openFPGALoader')
  src, prefix = work / 'src', work / 'prefix'
  prefix.mkdir()
  src.mkdir()
  for name in ('libusb-1.0.27.tar.bz2', 'libftdi1-1.5.tar.bz2', 'zlib-1.3.1.tar.gz'):
    unpack(work / 'downloads' / name, src)
  compiler = cross_root / 'usr/bin'
  env = os.environ.copy()
  env.update(PATH=f'{compiler}:{env.get("PATH", "/usr/bin:/bin")}',
             LD_LIBRARY_PATH=str(cross_root / 'usr/lib/x86_64-linux-gnu'),
             CC=f'{compiler}/aarch64-linux-gnu-gcc-13 --sysroot={cross_root}',
             CXX=f'{compiler}/aarch64-linux-gnu-g++-13 --sysroot={cross_root}',
             AR=str(compiler / 'aarch64-linux-gnu-ar'), RANLIB=str(compiler / 'aarch64-linux-gnu-ranlib'),
             PKG_CONFIG_LIBDIR=str(prefix / 'lib/pkgconfig'), PKG_CONFIG_PATH='')
  usb = src / 'libusb-1.0.27'
  run(['./configure', '--host=aarch64-linux-gnu', f'--prefix={prefix}', '--enable-static', '--disable-shared',
       '--disable-udev', '--disable-examples-build', '--disable-tests-build'], cwd=usb, env=env)
  for args in (['make', '-j3'], ['make', 'install']):
    run(args, cwd=usb, env=env)
  zlib = src / 'zlib-1.3.1'
  env['CROSS_PREFIX'] = str(compiler / 'aarch64-linux-gnu-')
  run(['./configure', '--static', f'--prefix={prefix}'], cwd=zlib, env=env)
  for args in (['make', '-j3'], ['make', 'install']):
    run(args, cwd=zlib, env=env)
  toolchain = work / 'toolchain.cmake'
  toolchain.write_text(f'''set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER "{compiler}/aarch64-linux-gnu-gcc-13")
set(CMAKE_CXX_COMPILER "{compiler}/aarch64-linux-gnu-g++-13")
set(CMAKE_SYSROOT "{cross_root}")
set(CMAKE_FIND_ROOT_PATH "{prefix};{cross_root}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
''')
  ftdi_build = work / 'ftdi-build'
  run(['cmake', '-S', src / 'libftdi1-1.5', '-B', ftdi_build, f'-DCMAKE_TOOLCHAIN_FILE={toolchain}',
       f'-DCMAKE_INSTALL_PREFIX={prefix}', '-DCMAKE_BUILD_TYPE=Release', '-DSTATICLIBS=ON', '-DFTDIPP=OFF',
       '-DPYTHON_BINDINGS=OFF', '-DDOCUMENTATION=OFF', '-DEXAMPLES=OFF', '-DBUILD_TESTS=OFF', '-DFTDI_EEPROM=OFF',
       f'-DLIBUSB_INCLUDE_DIR={prefix}/include/libusb-1.0', f'-DLIBUSB_LIBRARIES={prefix}/lib/libusb-1.0.a'], cwd=work, env=env)
  run(['cmake', '--build', ftdi_build, '-j3'], cwd=work, env=env)
  run(['cmake', '--install', ftdi_build], cwd=work, env=env)
  loader_build = work / 'loader-build'
  run(['cmake', '-S', work / 'openFPGALoader', '-B', loader_build, f'-DCMAKE_TOOLCHAIN_FILE={toolchain}',
       '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_STATIC=ON', '-DENABLE_UDEV=OFF', '-DENABLE_USB_SCAN=OFF',
       '-DENABLE_CABLE_ALL=OFF', '-DENABLE_FTDI_BASED_CABLE=ON', '-DENABLE_VENDORS_ALL=OFF', '-DENABLE_XILINX_SUPPORT=ON',
       '-DLINK_CMAKE_THREADS=ON', f'-DCMAKE_CXX_FLAGS=-ffile-prefix-map={work}=.',
       f'-DCMAKE_CXX_STANDARD_LIBRARIES={prefix}/lib/libftdi1.a {prefix}/lib/libusb-1.0.a -pthread -lrt'], cwd=work, env=env)
  run(['cmake', '--build', loader_build, '--target', 'openFPGALoader', '-j3'], cwd=work, env=env)
  binary = output / 'openFPGALoader-aarch64'
  shutil.copyfile(loader_build / 'openFPGALoader', binary)
  run([compiler / 'aarch64-linux-gnu-strip', '--strip-unneeded', binary], cwd=work, env=env)
  binary.chmod(0o755)
  copy_helper(helper_dir, output)
  print(f'Prepared {output}. Target execution and final validation are separate.')


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--cross-root', required=True, type=Path)
  parser.add_argument('--work-dir', required=True, type=Path)
  parser.add_argument('--output', required=True, type=Path)
  parser.add_argument('--sources', type=Path, default=Path(__file__).with_name('sources.tar.xz'))
  parser.add_argument('--helper-dir', type=Path, default=Path(__file__).parent,
                      help='Pinned active helper, metadata and helper_source directory')
  args = parser.parse_args()
  build(args.cross_root, args.work_dir, args.output, args.sources, args.helper_dir)
