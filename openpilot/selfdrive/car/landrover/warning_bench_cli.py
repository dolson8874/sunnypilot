"""Prepare bounded offline warning-envelope copies; device IO is not provided.

The default validates a plan and keeps every original unchanged. --simulate
applies PC-only trial hypotheses to local copies, never to sendcan or hardware.
"""
import argparse
import hashlib
from dataclasses import asdict
import json
from pathlib import Path

from opendbc import DBC_PATH
from opendbc.car.landrover import warning_bench
from opendbc.car.landrover import warning_test_modes
from opendbc.can.packer import set_value
from opendbc.car.landrover.warning_bench import WarningBenchTrial, Mode, mode_catalog, INNER_CRC

PURPOSE = 'OFFLINE_WARNING_ENVELOPE_COPIES'
MAX_STEPS = 256
MAX_FILE_BYTES = 262144


def _unique(pairs):
  out = {}
  for key, value in pairs:
    if key in out:
      raise ValueError('duplicate_json_key')
    out[key] = value
  return out


def load_plan(path):
  path = Path(path)
  with path.open('rb') as f:
    raw = f.read(MAX_FILE_BYTES + 1)
  if len(raw) > MAX_FILE_BYTES:
    raise ValueError('plan_too_large')
  return json.loads(raw, object_pairs_hook=_unique,
                    parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite_json')))


def prepare(plan, *, simulate=False):
  if type(simulate) is not bool:
    raise ValueError('explicit_simulation_flag')
  if (not isinstance(plan, dict) or set(plan) != {'purpose', 'mode', 'source_epoch', 'steps'} or
      plan['purpose'] != PURPOSE or type(plan['source_epoch']) is not int or plan['source_epoch'] < 0 or
      not isinstance(plan['steps'], list) or not 1 <= len(plan['steps']) <= MAX_STEPS):
    raise ValueError('bounded_offline_plan_required')
  mode = Mode(plan['mode'])
  trial = WarningBenchTrial(enable_fixture=simulate)
  result = [{'kind': 'offline_warning_fixture_header', 'purpose': PURPOSE, 'mode': mode.value,
             'simulated': simulate, 'runtime_available': False, 'firmware_opcode': None,
             'physical_isolation_verified': False, 'physical_output': 'UNVERIFIED',
             'dbc_name': 'landrover_defender_2023',
             'dbc_sha256': hashlib.sha256((Path(DBC_PATH) / 'landrover_defender_2023.dbc').read_bytes()).hexdigest(),
             'core_sha256': hashlib.sha256(Path(warning_bench.__file__).read_bytes()).hexdigest()}]
  result[0]['modes_sha256'] = hashlib.sha256(Path(warning_test_modes.__file__).read_bytes()).hexdigest()
  last = None
  for index, step in enumerate(plan['steps']):
    if not isinstance(step, dict) or type(step.get('now_ns')) is not int:
      raise ValueError('step_fields')
    now, action = step['now_ns'], step.get('action')
    if now < plan['source_epoch'] or (last is not None and now < last):
      raise ValueError('ordered_monotonic_steps')
    last = now
    if action in ('start', 'finish', 'cancel'):
      if set(step) != {'action', 'now_ns'}:
        raise ValueError('action_fields')
      if action == 'start':
        accepted = trial.start(mode, now, source_epoch=plan['source_epoch'])
      elif action == 'finish':
        accepted = trial.finish(now)
      else:
        trial.cancel()
        accepted = True
      result.append({'kind': 'offline_trial_action', 'step': index, 'action': action,
                     'now_ns': now, 'accepted': accepted, 'phase': trial.phase, 'reason': trial.reason})
    elif action == 'frame':
      required = {'action', 'now_ns', 'received_ns', 'source_epoch', 'address', 'source', 'data_hex', 'valid'}
      if set(step) - {'uid'} != required:
        raise ValueError('frame_fields')
      if any(type(step[n]) is not int or step[n] < 0 for n in ('address', 'source', 'source_epoch', 'received_ns')):
        raise ValueError('integer_frame_provenance')
      if type(step['valid']) is not bool:
        raise ValueError('explicit_event_validity')
      text = step['data_hex']
      if not isinstance(text, str) or len(text) > 512 or len(text) % 2:
        raise ValueError('bounded_envelope_hex')
      uid = step.get('uid')
      if uid is not None and (not isinstance(uid, list) or len(uid) != 3 or
                              any(type(n) is not int or n < 0 for n in uid)):
        raise ValueError('uid_segment_event_index')
      record = trial.envelope(step['address'], step['source'], bytes.fromhex(text), now,
                              received_ns=step['received_ns'], source_epoch=step['source_epoch'], valid=step['valid'])
      fields = asdict(record)
      fields['original'], fields['derived'] = record.original.hex(), record.derived.hex()
      result.append({'kind': 'offline_envelope_copy', 'step': index, 'uid': uid,
                     'address': step['address'], 'source': step['source'],
                     'changed': record.changed, **fields})
    else:
      raise ValueError('unknown_action')
  return result



def make_template(mode):
  """Entirely synthetic fixture, no original log or physical bus state."""
  mode = Mode(mode)
  trial = WarningBenchTrial()
  steps = [{'action': 'start', 'now_ns': 0}]
  for index, (now, cycle) in enumerate(((20, 1), (25, 2), (60, 9), (65, 10),
                                       (100, 17), (105, 18), (140, 25), (145, 26))):
    if index == 2 and mode in (Mode.HANDS_END_WITH_M94, Mode.HANDS_END_WITHOUT_M94):
      steps.append({'action': 'finish', 'now_ns': 30_000_000})
    body = bytearray(trial.message.size)
    set_value(body, trial.signals['HEADER_NFI_RAW'], 1)
    set_value(body, trial.signals['CYCLE_COUNTER_RAW'], cycle)
    if trial._value('CYCLE_MOD8', body) == 2:
      set_value(body, trial.signals[INNER_CRC], trial._inner_crc(body))
    set_value(body, trial.signals['FRAME_CRC24_RAW'], trial._frame_crc(body))
    steps.append({'action': 'frame', 'now_ns': now * 1_000_000, 'received_ns': now * 1_000_000,
                  'source_epoch': 0, 'address': trial.message.address, 'source': 5,
                  'valid': True, 'data_hex': bytes(body).hex(), 'uid': [0, index, 0]})
  steps.append({'action': 'cancel', 'now_ns': 180_000_000})
  return {'purpose': PURPOSE, 'mode': mode.value, 'source_epoch': 0, 'steps': steps}


def main(argv=None):
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--list', action='store_true', help='Print PC fixture modes; no FPGA opcodes are assigned.')
  parser.add_argument('--template', choices=[mode.value for mode in Mode], help='Print a synthetic offline input plan.')
  parser.add_argument('--input', type=Path)
  parser.add_argument('--output', type=Path, help='Write offline JSONL results; no transport is implemented.')
  parser.add_argument('--simulate', action='store_true', help='Apply hypotheses to local envelope copies only.')
  args = parser.parse_args(argv)
  if args.list:
    if args.input or args.output or args.simulate or args.template:
      parser.error('--list must be used alone')
    print(json.dumps(mode_catalog(), indent=2))
    return 0
  if args.template:
    if args.input or args.output or args.simulate:
      parser.error('--template must be used alone')
    print(json.dumps(make_template(args.template), indent=2))
    return 0
  if args.input is None or args.output is None:
    parser.error('--input and --output are required')
  if args.input.resolve() == args.output.resolve():
    parser.error('the original input cannot be overwritten')
  try:
    rows = prepare(load_plan(args.input), simulate=args.simulate)
    # Exclusive creation avoids overwriting previous results. The complete
    # bounded plan is validated before a new output is opened.
    with args.output.open('x') as f:
      for row in rows:
        f.write(json.dumps(row, allow_nan=False) + '\n')
      f.write(json.dumps({'kind': 'offline_fixture_end', 'complete': True, 'records': len(rows)}) + '\n')
  except (OSError, ValueError, TypeError, KeyError, OverflowError, RecursionError) as error:
    parser.error(str(error))
  return 0


if __name__ == '__main__':
  raise SystemExit(main())
