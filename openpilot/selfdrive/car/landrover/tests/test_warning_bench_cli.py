import ast
import json
from pathlib import Path

import pytest
from opendbc.car.landrover.warning_bench import Mode
from opendbc.car.landrover.tests.test_warning_bench import frame, MSG
from openpilot.selfdrive.car.landrover.warning_bench_cli import prepare, load_plan, main, MAX_FILE_BYTES, make_template


def plan(mode=Mode.HANDS_DISPLAY):
  return {'purpose': 'OFFLINE_WARNING_ENVELOPE_COPIES', 'mode': mode.value, 'source_epoch': 0,
          'steps': [{'action': 'start', 'now_ns': 100},
                    {'action': 'frame', 'now_ns': 101, 'received_ns': 101, 'source_epoch': 0,
                     'address': MSG.address, 'source': 5, 'valid': True, 'data_hex': frame().hex(), 'uid': [0, 1, 2]},
                    {'action': 'cancel', 'now_ns': 102}]}


def test_default_is_unchanged_and_explicit_simulation_has_complete_provenance():
  p = plan()
  off, on = prepare(p), prepare(p, simulate=True)
  assert not off[2]['changed'] and off[2]['original'] == off[2]['derived']
  assert on[2]['changed'] and on[2]['uid'] == [0, 1, 2]
  assert on[2]['address'] == MSG.address and on[2]['source'] == 5
  assert len(on[0]['dbc_sha256']) == len(on[0]['core_sha256']) == 64
  assert len(on[0]['modes_sha256']) == 64
  assert on[2]['received_ns'] == 101 and on[2]['evaluated_ns'] == 101
  assert on[2]['trial_epoch'] == on[2]['source_epoch'] == 0
  assert on[0]['runtime_available'] is False and on[0]['firmware_opcode'] is None
  assert not on[0]['physical_isolation_verified'] and on[0]['physical_output'] == 'UNVERIFIED'
  assert on[-1]['reason'] == 'CANCELLED'


@pytest.mark.parametrize('kind', ['purpose', 'mode', 'epoch_bool', 'extra', 'many', 'backwards',
                                  'action', 'valid', 'source_bool', 'hex', 'uid', 'frame_extra'])
def test_invalid_plans_rejected(kind):
  p = plan()
  if kind == 'purpose': p['purpose'] = 'VEHICLE'
  elif kind == 'mode': p['mode'] = 'auto'
  elif kind == 'epoch_bool': p['source_epoch'] = False
  elif kind == 'extra': p['send'] = True
  elif kind == 'many': p['steps'] *= 257
  elif kind == 'backwards': p['steps'][-1]['now_ns'] = 99
  elif kind == 'action': p['steps'][0]['action'] = 'send'
  elif kind == 'valid': p['steps'][1]['valid'] = 1
  elif kind == 'source_bool': p['steps'][1]['source'] = True
  elif kind == 'hex': p['steps'][1]['data_hex'] = 'zz'
  elif kind == 'uid': p['steps'][1]['uid'] = [False, 1, 2]
  else: p['steps'][1]['device'] = '/dev/usb'
  with pytest.raises(ValueError):
    prepare(p, simulate=True)


def test_cli_mode_list_and_no_send_argument(capsys):
  assert main(['--list']) == 0
  rows = json.loads(capsys.readouterr().out)
  assert len(rows) == len(Mode) and all(row['firmware_opcode'] is None for row in rows)
  with pytest.raises(SystemExit):
    main(['--send'])


def test_file_limits_duplicate_keys_nan_and_exclusive_output(tmp_path):
  src, dst = tmp_path / 'plan.json', tmp_path / 'result.jsonl'
  src.write_text(json.dumps(plan()))
  original = src.read_bytes()
  assert main(['--input', str(src), '--output', str(dst), '--simulate']) == 0
  lines = [json.loads(line) for line in dst.read_text().splitlines()]
  assert lines[2]['changed'] and lines[-1]['kind'] == 'offline_fixture_end' and lines[-1]['complete']
  assert src.read_bytes() == original
  content = dst.read_bytes()
  with pytest.raises(SystemExit):
    main(['--input', str(src), '--output', str(dst)])
  assert dst.read_bytes() == content
  with pytest.raises(SystemExit):
    main(['--input', str(src), '--output', str(src)])
  for text in ('{"mode":0,"mode":1}', '{"x":NaN}', ' ' * (MAX_FILE_BYTES + 1)):
    src.write_text(text)
    with pytest.raises(ValueError):
      load_plan(src)


def test_no_runtime_transport_or_device_imports():
  import opendbc.car.landrover.warning_bench as core
  import openpilot.selfdrive.car.landrover.warning_bench_cli as cli
  for module in (core, cli):
    tree = ast.parse(Path(module.__file__).read_text())
    imports = [n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
    imports += [a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names]
    assert not any(x.startswith(('socket', 'usb', 'serial', 'panda', 'can.', 'cereal', 'msgq')) for x in imports)


def test_write_error_leaves_no_success_footer_and_invalid_plan_creates_no_output(tmp_path, monkeypatch):
  src, dst = tmp_path / 'plan.json', tmp_path / 'failed.jsonl'
  src.write_text(json.dumps(plan()))
  real_open = Path.open

  class FailingWriter:
    def __enter__(self):
      self.file = real_open(dst, 'x')
      self.writes = 0
      return self

    def write(self, text):
      self.writes += 1
      if self.writes == 2:
        raise OSError('injected full disk')
      return self.file.write(text)

    def __exit__(self, *args):
      self.file.close()

  def open_file(path, mode='r', *args, **kwargs):
    if path == dst and mode == 'x':
      return FailingWriter()
    return real_open(path, mode, *args, **kwargs)

  monkeypatch.setattr(Path, 'open', open_file)
  with pytest.raises(SystemExit):
    main(['--input', str(src), '--output', str(dst), '--simulate'])
  assert 'offline_fixture_end' not in dst.read_text()
  bad = plan()
  bad['steps'][-1]['action'] = 'send'
  src.write_text(json.dumps(bad))
  other = tmp_path / 'never-created.jsonl'
  with pytest.raises(SystemExit):
    main(['--input', str(src), '--output', str(other), '--simulate'])
  assert not other.exists()


@pytest.mark.parametrize('mode', list(Mode))
def test_synthetic_templates_run_without_logs_and_are_never_device_commands(mode):
  p = make_template(mode)
  off = prepare(p)
  on = prepare(p, simulate=True)
  assert not any(row.get('changed') for row in off)
  frames = [row for row in on if row['kind'] == 'offline_envelope_copy']
  assert len(frames) == 8 and any(row['changed'] for row in frames)
  assert all(row['reason'] in ('FIXTURE_COPY', 'UNSELECTED_CLASS') for row in frames)
  if mode == Mode.HANDS_END_WITH_M94:
    assert sum(dict(row['after']).get('WARNING_C2_M94_RAW', 0) for row in frames) == 3
