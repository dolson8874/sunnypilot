"""Job-scoped helper reuse, with the actual patched C++ guard tested without USB."""
import importlib.util
import shutil
import subprocess
import tarfile
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.car.landrover.fpga import maintenance, programmer as p, worker
from openpilot.selfdrive.car.landrover.tests.test_fpga_update import make_profile


class NativeModel:
  def __init__(self, image=b'aaa'):
    self.image = image
    self.calls = []
    self.protocol = 2
    self.chain = 0x0362f093
    self.jedec = 0x20ba18
    self.loads = self.writes = self.boots = 0
    self.corrupt_readback = False
    self.fail_write = False

  def __call__(self, argv, check, **kwargs):
    check()
    self.calls.append(argv)
    if '--detect' in argv:
      return p.ToolResult(0, f'index 0:\n idcode 0x{self.chain:x}\n', '', .01)
    if '--reset' in argv:
      self.boots += 1
      return p.ToolResult(0, '', '', .01)
    if '--skip-load-bridge' in argv:
      if self.protocol != 2:
        raise p.ToolError('Refusing helper reuse: SpiOverJtag v2 is required')
    else:
      self.loads += 1
    if '--write-flash' in argv:
      if self.fail_write:
        raise p.ToolError('synthetic transfer failure')
      self.writes += 1
      self.image = Path(argv[-1]).read_bytes()
    else:
      size = int(argv[argv.index('--file-size') + 1])
      data = self.image[:size]
      if size > 1 and self.corrupt_readback:
        data = b'X' + data[1:]
      Path(argv[-1]).write_bytes(data)
    return p.ToolResult(0, f'SOJ version: {self.protocol:.6f}\nJEDEC ID: 0x{self.jedec:x}\n', '', .01)


@pytest.fixture
def adapter(tmp_path):
  model = NativeModel()
  device = p.Device('1-2', 'synthetic', 1, 3)
  profile = replace(make_profile(tmp_path), reuse_helper=True)
  present = [device]
  tool = p.Programmer(profile, device, lambda: None, runner=model, inventory=lambda: present)
  return tool, model, present, tmp_path


def test_normal_update_loads_once_reuses_twice_and_boots_once(adapter):
  tool, model, _, directory = adapter
  tool.probe(directory)
  image = directory / 'image.bin'; image.write_bytes(b'aaa')
  tool.program(image)
  tool.verify(b'aaa', directory)
  tool.reboot()
  assert (model.loads, model.writes, model.boots) == (1, 1, 1)
  assert tool.session_stats() == {'helper_load_attempts': 1, 'helper_loads': 1, 'helper_reuses': 2,
                                  'fpga_boots': 1, 'helper_reuse_ready': False}
  flash = [c for c in model.calls if '--dump-flash' in c or '--write-flash' in c]
  assert '--skip-load-bridge' not in flash[0]
  assert all('--skip-load-bridge' in c for c in flash[1:])
  assert '--verify' in flash[1] and '--dump-flash' in flash[2]
  assert sum('--detect' in c for c in model.calls) == 4


@pytest.mark.parametrize('failure', ['wrong_chain', 'usb_changed', 'file_changed', 'protocol_reset', 'write_failed', 'guard_failed'])
def test_failure_invalidates_reuse_and_never_silently_reloads(adapter, failure):
  tool, model, present, directory = adapter
  tool.probe(directory)
  image = directory / 'image.bin'; image.write_bytes(b'aaa')
  if failure == 'wrong_chain': model.chain = 0x1234
  elif failure == 'usb_changed': present[0] = replace(tool.device, address=4)
  elif failure == 'file_changed': tool.profile.bridge.write_bytes(b'wrong helper')
  elif failure == 'protocol_reset': model.protocol = 1
  elif failure == 'write_failed': model.fail_write = True
  else: tool.check = Mock(side_effect=RuntimeError('Offroad ended'))
  with pytest.raises((RuntimeError, p.ToolError)):
    tool.program(image)
  assert not tool.session_stats()['helper_reuse_ready'] and model.loads == 1
  count = len(model.calls)
  with pytest.raises(p.ToolError): tool.program(image)
  with pytest.raises(p.ToolError): tool.probe(directory)
  assert len(model.calls) == count and model.writes == 0 and model.boots == 0


def test_bad_readback_prevents_reboot_and_new_job_starts_with_a_fresh_load(adapter):
  tool, model, present, directory = adapter
  tool.probe(directory)
  model.corrupt_readback = True
  with pytest.raises(p.ToolError, match='readback'):
    tool.verify(b'aaa', directory)
  with pytest.raises(p.ToolError): tool.reboot()
  assert model.boots == 0 and not tool.session_stats()['helper_reuse_ready']
  model.corrupt_readback = False
  fresh = p.Programmer(tool.profile, tool.device, lambda: None, runner=model, inventory=lambda: present)
  fresh.probe(directory)
  assert model.loads == 2


def test_program_cannot_request_reuse_without_a_successful_probe(adapter):
  tool, model, _, directory = adapter
  image = directory / 'image.bin'; image.write_bytes(b'aaa')
  with pytest.raises(p.ToolError, match='not reusable'): tool.program(image)
  assert not model.calls


def test_cold_probe_requires_v2_before_authorizing_reuse(adapter):
  tool, model, _, directory = adapter
  model.protocol = 1
  with pytest.raises(p.ToolError, match='protocol changed'): tool.probe(directory)
  assert model.writes == 0 and not tool.session_stats()['helper_reuse_ready']


@pytest.mark.parametrize('operation,expected_reuses', [('program', 2), ('verify', 1), ('reboot', 0)])
def test_actual_worker_keeps_one_lease_and_independent_checks(tmp_path, operation, expected_reuses):
  assets, _, _ = worker.load_release()
  model = NativeModel(assets[1]); device = p.Device('1-2', 'synthetic', 1, 3)
  params = SimpleNamespace(get=lambda key: {'platform': 'LANDROVER_DEFENDER_2023'} if key == 'CarPlatformBundle' else None,
                           put_bool=Mock())
  class Guard:
    def check(self): pass
  job = worker.Job(params, tmp_path / 'state', tmp_path / 'usb.lock', inventory=lambda: [device], guard_factory=lambda _: Guard())
  def factory(snapshot, selected, check):
    def runner(argv, guarded, **kwargs):
      # The worker owns this lock across all CLI processes, not just one call.
      with pytest.raises(BlockingIOError), maintenance.lease(job.usb_lock, shared=True): pass
      return model(argv, guarded, **kwargs)
    return p.Programmer(snapshot, selected, check, runner=runner, inventory=lambda: [device])
  job.programmer_factory = factory
  if operation == 'reboot':
    import hashlib
    maintenance.write_json(job.directory / 'maintenance.json',
                           {'manifest_sha256': hashlib.sha256(assets[0]).hexdigest(), 'verified': True, 'device_identity': device.identity})
  job.run(operation, device.port, device.token)
  status = maintenance.read_status(job.directory)
  assert status['phase'] == 'awaiting_onroad' and status['image_verified'] and not status['boot_verified']
  assert (status['helper_loads'], status['helper_reuses'], status['fpga_boots']) == (1, expected_reuses, 1)
  assert model.loads == 1 and model.boots == 1 and model.writes == (operation == 'program')
  assert not maintenance.blocked(job.directory)


def test_actual_patched_prepare_function_rejects_missing_helper_before_spi(tmp_path):
  compiler = shutil.which('g++')
  if not compiler: pytest.skip('Native C++ compiler unavailable')
  root = p.BUNDLED_TOOL_ROOT
  source = tmp_path / 'src'; source.mkdir()
  with tarfile.open(root / 'sources.tar.xz') as archive:
    (source / 'xilinx.cpp').write_bytes(archive.extractfile('openFPGALoader/src/xilinx.cpp').read())
  spec = importlib.util.spec_from_file_location('reuse_tool_recipe', root / 'rebuild.py')
  recipe = importlib.util.module_from_spec(spec); spec.loader.exec_module(recipe)
  recipe.apply_tool_patch(tmp_path)
  code = (source / 'xilinx.cpp').read_text()
  first = code.index('bool Xilinx::prepare_flash_access()'); end = code.index('\nbool Xilinx::load_bridge()', first)
  function = code[first:end]
  harness = r'''
#include <cassert>
#include <cstdio>
#include <limits>
void printInfo(const char *) {}
void printError(const char *) {}
struct Jtag { int get_chain_len() { return 1; } };
struct Xilinx {
 bool _skip_load_bridge=false, _soj_is_v2=false, load_ok=true;
 int _jtag_chain_len=1, loads=0; float version=2.f; Jtag tag; Jtag *_jtag=&tag;
 bool load_bridge() { ++loads; return load_ok; }
 float get_spiOverJtag_version() { return version; }
 bool prepare_flash_access();
};
'''+function+r'''
int main() {
 Xilinx cold; assert(cold.prepare_flash_access() && cold.loads==1 && cold._soj_is_v2);
 Xilinx reuse; reuse._skip_load_bridge=true; assert(reuse.prepare_flash_access() && reuse.loads==0);
 for (float version: {0.f,1.f,std::numeric_limits<float>::quiet_NaN()}) {
   Xilinx invalid; invalid._skip_load_bridge=true; invalid.version=version;
   int flash_commands=0; if (invalid.prepare_flash_access()) ++flash_commands;
   assert(flash_commands==0 && invalid.loads==0);
 }
 Xilinx failed; failed.load_ok=false; assert(!failed.prepare_flash_access());
 Xilinx legacy; legacy.version=1.f; assert(legacy.prepare_flash_access() && !legacy._soj_is_v2);
}
'''
  harness = '#include <initializer_list>\n' + harness
  cpp = tmp_path / 'guard.cpp'; cpp.write_text(harness)
  binary = tmp_path / 'guard'
  subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(binary)], check=True, capture_output=True)
  subprocess.run([str(binary)], check=True, capture_output=True)


def test_wrong_jedec_never_authorizes_helper_reuse(adapter):
  tool, model, _, directory = adapter
  model.jedec = 0x123456
  with pytest.raises(p.ToolError, match='JEDEC'): tool.probe(directory)
  assert not tool.session_stats()['helper_reuse_ready']
  with pytest.raises(p.ToolError): tool.verify(b'aaa', directory)
  assert model.writes == 0 and model.boots == 0
