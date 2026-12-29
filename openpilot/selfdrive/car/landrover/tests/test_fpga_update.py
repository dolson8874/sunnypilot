"""No USB or FPGA is opened by these tests; real subprocesses emit synthetic output."""
import hashlib
import json
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.car.landrover.fpga import maintenance as m, programmer as p, worker as w
from openpilot.selfdrive.car.landrover.fpga.vehicle import Evidence


def make_profile(tmp_path):
  tool, bridge = tmp_path / 'mock-programmer', tmp_path / 'mock-bridge.bit'
  tool.write_bytes(b'not executed by job tests')
  tool.chmod(0o700)
  bridge.write_bytes(b'mock bridge')
  bridge.chmod(0o600)
  return p.Profile('test', 'test-board', 'test-layout', 'xc7s50-test', 0x362f093, 0x20ba18, 262144,
                   tool, hashlib.sha256(tool.read_bytes()).hexdigest(), bridge,
                   hashlib.sha256(bridge.read_bytes()).hexdigest(), 1000000)


def manifest():
  return {'programmer_profile': 'test', 'board_model': 'test-board', 'board_revision': None, 'flash_layout': 'test-layout',
          'write_region': [0, 262144], 'firmware_version': '2.0.0', 'build_id': 0}


def good_evidence():
  return Evidence(now=10., offroad=True, manager_time=9.9,
                  processes=dict.fromkeys(('card', 'controlsd', 'selfdrived', 'flexray_logd'), False),
                  panda_time=9.9, controls_allowed=(False,), power_time=9.9, voltage=12500)



@pytest.mark.parametrize('field,value', [
  ('offroad', False), ('manager_time', 0.), ('manager_time', 11.),
  ('processes', {}), ('processes', {'card': True}), ('controls_allowed', (True,)),
])
def test_maintenance_evidence_fails_closed(field, value):
  e = good_evidence()
  e.require()
  setattr(e, field, value)
  with pytest.raises(RuntimeError):
    e.require()


@pytest.mark.parametrize('voltage', [0., 154., 187., 12500., 18000., float('nan')])
def test_voltage_value_and_missing_reception_do_not_gate_maintenance(voltage):
  evidence = good_evidence()
  evidence.voltage, evidence.power_time = voltage, 0.
  evidence.require()
  assert evidence.details()['voltage_check_enabled'] is False


def test_lock_exclusion_and_durable_block_after_crash(tmp_path):
  lock = tmp_path / 'usb.lock'
  with m.lease(lock, shared=True):
    with m.lease(lock, shared=True):
      with pytest.raises(BlockingIOError), m.lease(lock):
        pass
  with m.lease(lock):
    with pytest.raises(BlockingIOError), m.lease(lock, shared=True):
      pass
  inode = lock.stat().st_ino
  with m.lease(lock):
    pass
  assert lock.stat().st_ino == inode
  assert not m.blocked(tmp_path)
  m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  assert m.blocked(tmp_path)
  assert m.read_status(tmp_path)['phase'] == 'recovery_required'
  (tmp_path / 'maintenance.json').write_text('interrupted record')
  assert m.blocked(tmp_path)


def test_lock_symlink_rejected(tmp_path):
  (tmp_path / 'target').touch()
  (tmp_path / 'lock').symlink_to(tmp_path / 'target')
  with pytest.raises(OSError), m.lease(tmp_path / 'lock'):
    pass


def test_real_short_exit_stderr_and_flood_are_drained():
  code = "import sys; sys.stderr.write('FIRST_ERROR\\n'+'x'*200000+'\\nFINAL_CAUSE\\n'); sys.exit(1)"
  with pytest.raises(p.ToolError) as error:
    p.run_tool([sys.executable, '-c', code], lambda: None, timeout=3.)
  assert 'FIRST_ERROR' in str(error.value) and 'FINAL_CAUSE' in str(error.value) and 'returncode=1' in str(error.value)
  assert len(str(error.value)) < 5000
  result = p.run_tool([sys.executable, '-c', "import sys; sys.stdout.write('y'*1000000)"], lambda: None, timeout=3.)
  assert result.code == 0 and len(result.first) <= 8192 and len(result.tail) <= 8192


def test_real_process_deadline_and_guard_failure():
  start = time.monotonic()
  with pytest.raises(p.ToolError, match='deadline'):
    p.run_tool([sys.executable, '-c', 'import time; time.sleep(10)'], lambda: None, timeout=.1)
  assert time.monotonic() - start < 3
  def bad():
    raise RuntimeError('Park evidence expired')
  with pytest.raises(p.ToolError, match='Park evidence expired'):
    p.run_tool([sys.executable, '-c', 'import time; time.sleep(10)'], bad, timeout=3)


def test_progress_fragmentation_limits_and_fail_is_not_success():
  changes = []
  d = p.ProgressDecoder(lambda *a: changes.append(a))
  output = b'\x1b[32m\rErasing: [==   ] 20.00%\rWriting: [=====] 100.00%\nFail\n'
  for byte in output:
    d.feed(bytes([byte]))
  assert ('erasing', 20.) in changes and ('writing', 100.) in changes
  d.feed(b'Writing: [] 999.00%\n')
  assert all(0 <= value <= 100 for _, value in changes)
  d.feed(b'x' * 200000)
  assert len(d.pending) <= 1024
  assert not any(stage == 'complete' for stage, _ in changes)


def test_profile_hashes_scope_and_unapproved_width(tmp_path):
  profile = make_profile(tmp_path)
  p.validate_profile(profile, manifest())
  for bad in (replace(profile, board='wrong'), replace(profile, region_end=65536),
              replace(profile, tool_sha256='a'*64), replace(profile, bridge_sha256='b'*64),
              replace(profile, flash_program_width=4), replace(profile, frequency=0)):
    with pytest.raises(ValueError):
      p.validate_profile(bad, manifest())
  assert set(p.BOARD_PROFILES) == {'flexrayGateway-xa7s50-mt25ql128-v1', 'flexrayGateway-xa7s50-mt25ql128-build5-v1', 'flexrayGateway-xa7s50-mt25ql128-build6-v1', 'flexrayGateway-xa7s50-mt25ql128-build7-trial-v1', 'flexrayGateway-xa7s50-mt25ql128-build13-trial-v1', 'flexrayGateway-xa7s50-mt25ql128-build14-trial-v1'}
  installed = p.BOARD_PROFILES['flexrayGateway-xa7s50-mt25ql128-v1']
  assert installed.board == 'flexrayGateway' and installed.flash_program_width == 1
  assert installed.idcode == 0x362f093 and installed.jedec == 0x20ba18
  assert installed.frequency == 1_000_000 and installed.region_end == 0x180000


def test_programmer_selection_probe_and_readback(tmp_path):
  profile = make_profile(tmp_path)
  device = p.Device('1-2', 'test-device', 1, 3)
  calls = []
  def run(argv, check, **kwargs):
    check()
    calls.append(argv)
    if '--detect' in argv:
      return p.ToolResult(0, 'index 0:\n idcode 0x362f093\n', '', .1)
    if '--dump-flash' in argv:
      size = int(argv[argv.index('--file-size')+1])
      Path(argv[-1]).write_bytes(b'a' * size)
      return p.ToolResult(0, 'JEDEC ID: 0x20ba18', '', .1)
    return p.ToolResult(0, '', '', .1)
  programmer = p.Programmer(profile, device, lambda: None, runner=run, inventory=lambda: [device])
  programmer.probe(tmp_path)
  image = tmp_path / 'defender.bin'
  image.write_bytes(b'aaa')
  programmer.program(image)
  programmer.verify(b'aaa', tmp_path)
  programmer.reboot()
  assert any('--verify' in args and '--write-flash' in args for args in calls)
  assert not any('--bulk-erase' in args or '--unprotect-flash' in args for args in calls)
  assert all(args[args.index('--ftdi-channel')+1] == '0' for args in calls)
  assert all(args[args.index('--usb-serial-num')+1] == 'test-device' for args in calls)
  assert all(args[args.index('--busdev-num')+1] == '1:3' for args in calls)
  with pytest.raises(p.ToolError, match='readback'):
    programmer.verify(b'bbb', tmp_path)
  before = len(calls)
  programmer.inventory = lambda: [replace(device, address=4)]
  with pytest.raises(p.ToolError, match='changed'):
    programmer.program(image)
  assert len(calls) == before


def test_wrong_chain_rejected_before_any_flash_access(tmp_path):
  profile = make_profile(tmp_path)
  d = p.Device('1-2', 'test', 1, 3)
  called = []
  def run(argv, check, **kwargs):
    called.append(argv)
    return p.ToolResult(0, 'index 0:\n idcode 0x362f093\nindex 1:\n idcode 0x362f093\n', '', .1)
  programmer = p.Programmer(profile, d, lambda: None, runner=run, inventory=lambda: [d])
  with pytest.raises(p.ToolError, match='chain'):
    programmer.probe(tmp_path)
  assert len(called) == 1


@pytest.fixture
def job_setup(tmp_path):
  profile = make_profile(tmp_path)
  meta = manifest()
  assets = (b'verified manifest', b'new-image')
  params = SimpleNamespace(get=lambda key: {'platform': 'LANDROVER_DEFENDER_2023'} if key == 'CarPlatformBundle' else None,
                           put_bool=lambda *args, **kwargs: None)
  events = []
  class Guard:
    def __init__(self, *args):
      pass
    def check(self):
      events.append('guard')
    def boot_matches(self, after, version, build):
      assert version == (2, 0, 0) and build == 0
      return True
  class MockProgrammer:
    def __init__(self, profile, device, check):
      self.check = check
      self.progress = None
      # These are verified temporary snapshots, not the original mutable files.
      assert profile.tool.name == 'programmer'
    def probe(self, path):
      events.append('probe')
    def program(self, path):
      events.append('program')
      assert path.read_bytes() == assets[1]
      self.progress('writing', 100.)
    def verify(self, image, path):
      events.append('verify')
      self.progress('readback', 100.)
      return len(image)
    def reboot(self):
      events.append('reboot')
  def new_job():
    return w.Job(params, tmp_path / 'state', tmp_path / 'usb.lock', loader=lambda: (assets, meta, profile),
                 inventory=lambda: [p.Device('1-2', 'test', 1, 3)], guard_factory=Guard, programmer_factory=MockProgrammer)
  return new_job, events, meta, assets, MockProgrammer


def test_job_program_verify_reboot_then_waits_for_manual_onroad(job_setup):
  factory, events, _, _, _ = job_setup
  job = factory()
  job.run('preflight')
  assert 'probe' not in events and not m.blocked(job.directory)
  assert m.read_status(job.directory)['phase'] == 'ready'
  assert m.read_status(job.directory)['devices'] == 1
  job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  assert [v for v in events if v != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert not m.blocked(job.directory)
  status = m.read_status(job.directory)
  assert status['phase'] == 'awaiting_onroad'
  assert status['image_verified'] and not status['boot_verified'] and status['diagnostic_bus'] == 1
  assert (job.directory / 'pending-boot.json').is_file()
  assert 'Switch to onroad' in status['note']


def test_verify_only_never_programs(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  job.run('verify', '1-2', p.Device('1-2', 'test', 1, 3).token)
  assert 'program' not in events and 'verify' in events and 'reboot' in events
  assert not m.blocked(job.directory)


def test_program_failure_keeps_recovery_latch(job_setup, monkeypatch):
  factory, events, _, _, programmer = job_setup
  def fail(self, path):
    events.append('program-failed')
    raise p.ToolError('write failed')
  monkeypatch.setattr(programmer, 'program', fail)
  job = factory()
  with pytest.raises(p.ToolError, match='write failed'):
    job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  assert m.blocked(job.directory)
  assert m.read_status(job.directory)['phase'] == 'recovery_required'
  assert 'reboot' not in events and 'verify' not in events


def test_changed_release_cannot_reboot_verified_image(job_setup):
  factory, _, _, _, _ = job_setup
  job = factory()
  job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  data = {'manifest_sha256': 'other-release', 'verified': True, 'port': '1-2'}
  m.write_json(job.directory / 'maintenance.json', data)
  with pytest.raises(ValueError, match='verified release'):
    factory().run('reboot', '1-2', p.Device('1-2', 'test', 1, 3).token)
  assert m.blocked(job.directory)


def test_failed_preflight_never_latches_or_opens_usb(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  job.loader = lambda: (_ for _ in ()).throw(ValueError('image hash not configured'))
  with pytest.raises(ValueError, match='image hash not configured'):
    job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  assert all(v == 'guard' for v in events) and not m.blocked(job.directory)


def test_wrong_vehicle_and_device_are_rejected(job_setup):
  factory, events, *_ = job_setup
  job = factory()
  job.params = SimpleNamespace(get=lambda key: {'platform': 'RANGEROVER_VOGUE_2017'})
  with pytest.raises(ValueError, match='Defender'):
    job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  job = factory()
  with pytest.raises(ValueError, match='exactly one'):
    job.run('program', None)
  assert all(v == 'guard' for v in events)


@pytest.mark.parametrize('bad', [{'phase': []}, {'phase': 'failed', 'elapsed': 'oops'},
                               {'phase': 'failed', 'started_at': float('inf')}, {'phase': 'failed', 'substage': []}])
def test_malformed_status_is_read_only_and_safe(tmp_path, bad):
  (tmp_path / 'status.json').write_text(json.dumps(bad))
  assert m.read_status(tmp_path)['phase'] == 'idle'


def test_stale_job_retains_failure_phase_and_recovery_marker(tmp_path):
  m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  m.write_json(tmp_path / 'status.json', {'phase': 'programming', 'boot_id': m.boot_id(), 'elapsed': 2.})
  status = m.read_status(tmp_path)
  assert status['phase'] == 'recovery_required' and status['failed_phase'] == 'programming'
  assert m.blocked(tmp_path)
  assert 'interrupted' in status['error']


@pytest.mark.parametrize('phase', ['failed', 'recovery_required'])
def test_terminal_failure_survives_comma_reboot_without_losing_cause(tmp_path, phase):
  if phase == 'recovery_required':
    m.write_json(tmp_path / 'maintenance.json', {'verified': False})
  saved = {'phase': phase, 'boot_id': 'previous-boot', 'failed_phase': 'programming',
           'failed_substage': 'loading_helper', 'error': 'Selected FPGA USB disconnected or changed', 'elapsed': 5.46}
  m.write_json(tmp_path / 'status.json', saved)
  assert m.read_status(tmp_path) == saved | {'recovery_required': phase == 'recovery_required'}
  assert json.loads((tmp_path / 'status.json').read_text()) == saved


def test_sram_progress_on_both_pipes_preserves_separate_partial_lines():
  changes = []
  code = ("import os,time; os.write(1,b'Load SR'); time.sleep(.05); "
          "os.write(2,b'Writing: [==] 12.00%\\r'); time.sleep(.05); os.write(1,b'AM: [==] 90.97%\\r')")
  result = p.run_tool([sys.executable, '-c', code], lambda: None, timeout=3., progress=lambda *a: changes.append(a))
  assert result.code == 0
  assert ('loading_helper', 90.97) in changes and ('writing', 12.) in changes


@pytest.mark.parametrize('kind', ['missing', 'address_changed', 'identity_changed', 'ambiguous', 'inventory_error'])
def test_usb_abort_reason_is_precise_bounded_and_serial_free(kind):
  expected = p.Device('3-1', 'private-serial', 3, 2)
  present = p.DeviceInventory()
  if kind == 'address_changed':
    present.append(replace(expected, address=3))
  elif kind == 'identity_changed':
    present.append(replace(expected, serial='other-private-serial'))
  elif kind == 'ambiguous':
    present.extend([expected, expected])
  elif kind == 'inventory_error':
    present.errors.append({'port': '3-1', 'attribute': 'serial', 'errno': 5})
  with pytest.raises(p.ToolError) as error:
    p.require_device(expected, present, time.monotonic())
  evidence = error.value.usb_evidence
  assert evidence['reason'] == kind and evidence['last_seen_age'] >= 0
  assert 'private-serial' not in json.dumps(evidence)


def test_sysfs_read_failure_is_not_silently_reported_as_absence(tmp_path):
  device = tmp_path / '3-1'
  device.mkdir()
  (device / 'idVendor').write_text('0403')
  (device / 'idProduct').write_text('6011')
  found = p.devices(tmp_path)
  assert found == [] and found.errors == [{'port': '3-1', 'attribute': 'serial', 'errno': 2}]


def test_descriptor_diagnostics_preserve_reported_version_without_claiming_a_chip(tmp_path):
  device = p.Device('3-1', 'private-serial', 3, 2)
  path = tmp_path / device.port
  path.mkdir()
  expected = {'idVendor': '0403', 'idProduct': '6011', 'bcdDevice': '3600', 'bNumInterfaces': '4', 'speed': '480'}
  for name, value in expected.items():
    (path / name).write_text(value)
  (path / 'serial').write_text(device.serial)
  assert p.device_descriptor(device, tmp_path) == expected


def test_tool_termination_retains_usb_evidence_for_the_worker():
  evidence = {'reason': 'address_changed', 'observed': [{'port': '3-1', 'bus': 3, 'address': 3}]}
  def check():
    raise p.ToolError('Selected FPGA USB disconnected or changed', usb_evidence=evidence)
  with pytest.raises(p.ToolError) as error:
    p.run_tool([sys.executable, '-c', 'import time; time.sleep(5)'], check, timeout=2.)
  assert error.value.usb_evidence == evidence and 'returncode=' in str(error.value)


def test_usb_abort_evidence_and_helper_stage_reach_durable_result(job_setup, monkeypatch):
  factory, events, _, _, programmer = job_setup
  evidence = {'reason': 'missing', 'observed': []}
  def fail(self, path):
    self.progress('loading_helper', 90.97)
    raise p.ToolError('Selected FPGA USB disconnected or changed', usb_evidence=evidence)
  monkeypatch.setattr(programmer, 'program', fail)
  monkeypatch.setattr(w, 'kernel_usb_evidence', lambda started: {'available': False})
  job = factory()
  with pytest.raises(p.ToolError):
    job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  saved = json.loads((job.directory / 'last-result.json').read_text())
  assert saved['usb_evidence'] == evidence and saved['failed_substage'] == 'loading_helper'
  assert saved['failed_phase'] == 'programming' and saved['reported_at'] > 0
  assert m.blocked(job.directory) and 'verify' not in events and 'reboot' not in events


def test_usb_kernel_evidence_is_bounded_timed_and_redacts_serial(monkeypatch):
  text = '[   1.0] usb old event\n'
  text += ''.join(f'[  12.0] usb event {i}\n' for i in range(30))
  text += '[  12.0] usb SerialNumber: private-serial\n'
  seen = []
  def run(args, **kwargs):
    seen.append((args, kwargs))
    return SimpleNamespace(returncode=0, stdout=text)
  monkeypatch.setattr(w.subprocess, 'run', run)
  result = w.kernel_usb_evidence(10.)
  assert result['available'] and len(result['lines']) == 16
  assert '[redacted]' in result['lines'][-1]
  assert 'private-serial' not in json.dumps(result) and 'old event' not in json.dumps(result)
  assert seen[0][0] == ['dmesg', '-s', '65536'] and seen[0][1]['timeout'] == 2.
  monkeypatch.setattr(w.subprocess, 'run', lambda *a, **k: SimpleNamespace(returncode=1, stdout=''))
  assert w.kernel_usb_evidence(10.) == {'available': False, 'returncode': 1}
  def timeout(*args, **kwargs):
    raise w.subprocess.TimeoutExpired('dmesg', 2.)
  monkeypatch.setattr(w.subprocess, 'run', timeout)
  assert w.kernel_usb_evidence(10.) == {'available': False}


def test_device_token_binds_selection_and_replug(job_setup):
  factory, events, *_ = job_setup
  d = p.Device('1-2', 'test', 1, 3)
  assert replace(d, address=4).identity == d.identity
  assert replace(d, address=4).token != d.token
  assert replace(d, serial='replacement').identity != d.identity
  job = factory()
  with pytest.raises(ValueError, match='Reselect'):
    job.run('program', d.port, replace(d, address=4).token)
  assert all(v == 'guard' for v in events) and not m.blocked(job.directory)


@pytest.mark.parametrize('appears', [True, False])
def test_bounded_usb_search_waits_for_reenumeration_without_opening_device(appears):
  now = [0.]
  d = p.Device('1-2', 'test', 1, 3)
  calls = []
  def inventory():
    calls.append(now[0])
    return [d] if appears and now[0] >= .2 else []
  def sleep(dt):
    now[0] += dt
  found = p.wait_for_devices(inventory, timeout=.3, clock=lambda: now[0], sleep=sleep)
  assert found == ([d] if appears else [])
  assert .2 <= now[0] <= .3 and len(calls) <= 4


@pytest.mark.parametrize('message,hint', [('LIBUSB_ERROR_ACCESS', 'access denied'),
                                        ('unable to claim interface', 'could not be claimed')])
def test_programmer_reports_access_and_claim_errors_without_retry(tmp_path, message, hint):
  profile = make_profile(tmp_path)
  d = p.Device('1-2', 'test', 1, 3)
  calls = []
  def runner(argv, check, **kwargs):
    calls.append(argv)
    raise p.ToolError(message)
  tool = p.Programmer(profile, d, lambda: None, runner=runner, inventory=lambda: [d])
  with pytest.raises(p.ToolError, match=hint):
    tool.call(['--detect'])
  assert len(calls) == 1 and '--write-flash' not in calls[0]


def test_worker_distinguishes_detected_usb_with_missing_identity(job_setup, monkeypatch):
  factory, events, *_ = job_setup
  job = factory()
  job.inventory = list
  monkeypatch.setattr(w, 'usb_present', lambda: True)
  with pytest.raises(ValueError, match='identity cannot be read'):
    job.run('program', '1-2', 'old-token')
  assert all(v == 'guard' for v in events) and not m.blocked(job.directory)


def test_corrupt_vehicle_params_fail_closed():
  params = SimpleNamespace(get=lambda key: {'platform': 'LANDROVER_DEFENDER_2023'} if key == 'CarPlatformBundle' else b'bad capnp')
  assert not w.defender_selected(params)
  assert 'Select Land Rover Defender' in w.readiness(params)


def test_device_inventory_distinguishes_unreadable_identity(tmp_path):
  path = tmp_path / '1-2'
  path.mkdir()
  (path / 'idVendor').write_text('0403')
  (path / 'idProduct').write_text('6011')
  assert p.usb_present(tmp_path) and p.devices(tmp_path) == []
  (path / 'serial').write_text('test-only')
  (path / 'busnum').write_text('1')
  (path / 'devnum').write_text('3')
  assert p.devices(tmp_path) == [p.Device('1-2', 'test-only', 1, 3)]


def test_load_release_rejects_metadata_changes_with_same_image(monkeypatch):
  monkeypatch.setattr(w, 'verify_bundle', lambda *args: (b'manifest', b'image'))
  for field, value in (('build_id', w.EXPECTED_RELEASE['build_id'] + 1), ('firmware_version', '9.9.9'), ('source_commit', 'a' * 40),
                       ('image_bytes', 1), ('fpga_part', 'different'), ('write_region', [0, 0x1000000])):
    monkeypatch.setattr(w, 'bundle_manifest', lambda assets, field=field, value=value: w.EXPECTED_RELEASE | {field: value})
    with pytest.raises(ValueError, match='host-pinned release metadata'):
      w.load_release()



def test_installed_build6_bundle_matches_host_pins_and_existing_jtag_profile():
  assets, release, profile = w.load_release()
  assert release['firmware_version'] == '2.0.0' and release['build_id'] == 6
  assert release['image_bytes'] == len(assets[1]) == 1460968
  assert release['source_commit'] == '27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0'
  assert release['image_sha256'] == w.TRUSTED_IMAGE_SHA256 == '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370'
  assert release['write_region'] == [0, profile.region_end] == [0, 0x170000]
  assert profile.flash_program_width == 1 and release['boot_interface'] == 'SPIx4'


@pytest.mark.parametrize('product,manufacturer,expected', [
  ('Flexray Gateway Board', 'Xilinx', 'Xilinx Flexray Gateway Board'),
  ('Xilinx Flexray Gateway Board', 'Xilinx', 'Xilinx Flexray Gateway Board'),
  ('Flexray Gateway Board', None, 'Flexray Gateway Board'),
  (None, 'Xilinx', 'Xilinx USB (0403:6011)'),
  (None, None, ''),
  ('  Flexray\nGateway\x00Board\u202e  ', ' Xilinx\t', 'Xilinx Flexray Gateway Board'),
])
def test_optional_usb_description_is_bounded_and_does_not_change_binding(tmp_path, product, manufacturer, expected):
  path = tmp_path / '3-1'; path.mkdir()
  for name, value in {'idVendor':'0403', 'idProduct':'6011', 'serial':'synthetic-private', 'busnum':'3', 'devnum':'2'}.items():
    (path / name).write_text(value)
  for name, value in (('product', product), ('manufacturer', manufacturer)):
    if value is not None: (path / name).write_text(value)
  found = p.devices(tmp_path)
  assert len(found) == 1 and found.errors == []
  device = found[0]
  assert (device.bus, device.address, device.port, device.description) == (3, 2, '3-1', expected)
  original = p.Device('3-1', 'synthetic-private', 3, 2)
  assert device == original and hash(device) == hash(original)
  assert device.token == original.token and device.identity == original.identity
  assert device.description not in repr(device) if device.description else True


def test_oversized_or_unreadable_display_descriptors_do_not_reject_a_board(tmp_path):
  path = tmp_path / '3-1'; path.mkdir()
  for name, value in {'idVendor':'0403', 'idProduct':'6011', 'serial':'synthetic-private', 'busnum':'3', 'devnum':'2',
                      'product':'Z' * 10000, 'manufacturer':'Y' * 10000}.items():
    (path / name).write_text(value)
  device = p.devices(tmp_path)[0]
  assert len(device.description) <= 128
  (path / 'product').unlink(); (path / 'product').mkdir()  # Optional unreadable text.
  assert p.devices(tmp_path)[0].token == device.token


def test_job_overall_progress_is_durable_monotonic_and_hundred_only_after_cleanup(job_setup, monkeypatch):
  factory, events, _, assets, _ = job_setup
  job = factory()
  records = []
  original = w.write_json
  def record(path, value):
    if path.name == 'status.json':
      records.append(json.loads(json.dumps(value)))
      if value['progress']['overall_percent'] == 100:
        assert not m.blocked(job.directory)
        assert value['local_update_complete'] and value['readback_bytes'] == len(assets[1])
    original(path, value)
  monkeypatch.setattr(w, 'write_json', record)
  job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  values = [r['progress']['overall_percent'] for r in records]
  assert values == sorted(values) and values.count(100) == 1
  last = records[-1]
  assert last['write_result'] == last['tool_verify_result'] == last['readback_result'] == last['reboot_result'] == 'passed'
  assert last['expected_readback_bytes'] == last['readback_bytes'] == len(assets[1])
  assert events.count('program') == events.count('verify') == events.count('reboot') == 1
  assert last['phase'] == 'awaiting_onroad' and not last['boot_verified']
  assert json.loads((job.directory / 'last-result.json').read_text())['progress'] == last['progress']


@pytest.mark.parametrize('where', ['program_verify', 'readback', 'readback_count', 'reboot', 'cleanup'])
def test_job_failures_keep_verified_work_but_never_complete_or_retry(job_setup, monkeypatch, where):
  factory, events, _, _, adapter = job_setup
  job = factory()
  if where == 'program_verify':
    def bad(self, path):
      events.append('program')
      for stage in ('erasing', 'writing', 'tool_verify'): self.progress(stage, 100)
      raise p.ToolError('verification failed after tool progress 100')
    monkeypatch.setattr(adapter, 'program', bad)
  elif where in ('readback', 'readback_count'):
    def bad(self, image, path):
      events.append('verify')
      self.progress('readback', 100)
      if where == 'readback': raise p.ToolError('readback content mismatch')
      return 0
    monkeypatch.setattr(adapter, 'verify', bad)
  elif where == 'reboot':
    def bad(self):
      events.append('reboot')
      raise p.ToolError('reset command failed')
    monkeypatch.setattr(adapter, 'reboot', bad)
  else:
    original = w.sync_dir
    def bad(path):
      if path == job.directory and not m.blocked(job.directory):
        raise OSError('directory sync failed after reboot')
      original(path)
    monkeypatch.setattr(w, 'sync_dir', bad)
  with pytest.raises((p.ToolError, OSError, ValueError)):
    job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  result = m.read_status(job.directory)
  assert result['progress']['overall_percent'] < 100 and not result['local_update_complete']
  assert result['progress']['failed'] and events.count('program') == 1
  assert events.count('verify') <= 1 and events.count('reboot') <= 1
  if where == 'program_verify':
    assert result['write_result'] == 'unverified' and result['tool_verify_result'] == 'failed'
  elif where.startswith('readback'):
    assert result['write_result'] == 'passed' and result['readback_result'] == 'failed'
    assert events.count('reboot') == 0
  else:
    assert result['readback_result'] == 'passed' and result['image_verified']
    assert result['reboot_result'] == ('failed' if where == 'reboot' else 'passed')


def test_explicit_second_job_gets_a_new_progress_identity(job_setup):
  factory, events, *_ = job_setup
  job = factory(); token = p.Device('1-2', 'test', 1, 3).token
  job.run('program', '1-2', token)
  first = m.read_status(job.directory)['progress']['job_id']
  job.run('program', '1-2', token)
  assert m.read_status(job.directory)['progress']['job_id'] != first
  assert events.count('program') == events.count('verify') == events.count('reboot') == 2



def test_failed_final_receipt_does_not_leave_a_successful_hundred(job_setup, monkeypatch):
  from openpilot.selfdrive.car.landrover.fpga.progress import read_progress
  factory, events, *_ = job_setup
  job = factory(); original = w.write_json; failed = False
  def fail_once(path, value):
    nonlocal failed
    if path.name == 'last-result.json' and value.get('local_update_complete') and not failed:
      failed = True
      raise OSError('final receipt disk failure')
    original(path, value)
  monkeypatch.setattr(w, 'write_json', fail_once)
  with pytest.raises(OSError): job.run('program', '1-2', p.Device('1-2', 'test', 1, 3).token)
  saved = m.read_status(job.directory)
  assert saved['phase'] == 'failed' and not saved['local_update_complete']
  assert saved['readback_result'] == saved['reboot_result'] == 'passed'
  assert read_progress(saved)['overall_percent'] == 99.9
  assert events.count('program') == events.count('reboot') == 1
