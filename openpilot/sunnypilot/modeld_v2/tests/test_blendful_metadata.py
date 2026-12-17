"""Specification checks use no inference, GPU, camera, or recorded support cache."""
import base64
import json
import pickle
import struct

import pytest

from openpilot.sunnypilot.modeld_v2 import blendful_metadata as mod
from openpilot.sunnypilot.modeld_v2.tests.test_blendful_runner import SLICES


def varint(value):
  data = bytearray()
  while value > 127:
    data.append((value & 127) | 128)
    value >>= 7
  return bytes(data) + bytes([value])


def field(number, value):
  return varint(number * 8 + 2) + varint(len(value)) + value


def encoded_slices(slices):
  # Compiler ONNX properties use base64 with embedded line breaks.
  return base64.encodebytes(pickle.dumps(slices)).decode()


def write_onnx(path, slices=None):
  slices = SLICES if slices is None else slices
  prop = field(1, b'output_slices') + field(2, encoded_slices(slices).encode())
  path.write_bytes(field(7, b'weights are skipped') + field(14, prop))
  return path


def write_plain(path, metadata, *, native=False):
  extras = {'metadata': metadata}
  if native:
    extras['input_specs'] = {}
  blob = pickle.dumps(extras, protocol=4)
  header = json.dumps({'parts': [], 'extras': [0, len(blob)]}).encode()
  start = 16 + len(header)
  path.write_bytes(mod.PLAIN_MAGIC + struct.pack('<Q', len(header)) + header + bytes(-start % 256) + blob)
  return path


@pytest.mark.parametrize('native', [False, True])
@pytest.mark.parametrize('runner', ['stock', 'tinygrad'])
def test_plain_compiler_metadata(native, runner, tmp_path):
  meta = {'metadata': {'output_slices': encoded_slices(SLICES)}} if native else {'model': {'output_slices': SLICES}}
  path = write_plain(tmp_path / 'model.pkl', meta, native=native)
  data, actual_native = mod.read_specification(path)
  assert actual_native == native
  assert mod.specification_contract(data, native, runner).supported


@pytest.mark.parametrize('names', [('policy',), ('off_policy', 'on_policy'), ('on_policy', 'off_policy')])
def test_split_and_multiple_policy_use_existing_merge(names, tmp_path):
  meta = {'vision': {'output_slices': {'lane_lines': SLICES['lane_lines'], 'lane_lines_prob': SLICES['lane_lines_prob']}},
          **{name: {'output_slices': {'plan': SLICES['plan']}} for name in names}, 'warp_dev': 'QCOM'}
  path = write_plain(tmp_path / 'model.pkl', meta)
  data, native = mod.read_specification(path)
  assert mod.specification_contract(data, native, 'tinygrad', True).supported


class Explosive:
  def __reduce__(self):
    return eval, ("__import__('os').environ.__setitem__('BLENDFUL_PICKLE_EXECUTED','yes')",)


def test_stock_oob_header_is_inert_and_weights_are_not_read(tmp_path, monkeypatch):
  monkeypatch.delenv('BLENDFUL_PICKLE_EXECUTED', raising=False)
  header = pickle.dumps({'run': Explosive(), 'metadata': {'metadata': {'output_slices': encoded_slices(SLICES)}}})
  path = tmp_path / 'big.pkl'
  with path.open('wb') as f:
    f.write(struct.pack('<Q', len(header)) + header)
    f.seek(100 << 20)
    f.write(b'not-read')
  data, native = mod.read_specification(path)
  assert mod.specification_contract(data, native, 'stock').supported
  import os
  assert 'BLENDFUL_PICKLE_EXECUTED' not in os.environ
  # Strict metadata rejects executable reducers and extension-cache escapes.
  with pytest.raises(ValueError): mod._unpickle(pickle.dumps(Explosive()))
  with pytest.raises(ValueError): mod._unpickle(b'\x80\x02\x82\x01.', header=True)


@pytest.mark.parametrize('raw', [b'', b'12345678', mod.PLAIN_MAGIC + struct.pack('<Q', mod.MAX_METADATA_BYTES + 1),
                               mod.PLAIN_MAGIC + struct.pack('<Q', 100) + b'{}'])
def test_truncated_oversized_and_lfs_like_files_are_rejected(raw, tmp_path):
  path = tmp_path / 'model.pkl'; path.write_bytes(raw)
  with pytest.raises((ValueError, EOFError)):
    mod.read_specification(path)


@pytest.mark.parametrize('slices', [{}, SLICES | {'plan': slice(-10, 980)}, SLICES | {'plan': slice(1, 2)},
                                  SLICES | {'plan': slice(0, 990, 2)}])
def test_missing_or_wrong_spec_never_uses_runtime_approval(slices, tmp_path):
  path = write_onnx(tmp_path / 'model.onnx', slices)
  data, native = mod.read_specification(path)
  assert not mod.specification_contract(data, native, 'stock').supported


def test_onnx_checks_metadata_bounds_and_duplicate_slices(tmp_path):
  path = write_onnx(tmp_path / 'model.onnx')
  assert mod.specification_contract(*mod.read_specification(path), 'stock').supported
  path.write_bytes(path.read_bytes() + path.read_bytes())
  with pytest.raises(ValueError): mod.read_specification(path)
  path.write_bytes(field(14, b'\x12\x7fshort'))
  with pytest.raises(ValueError): mod.read_specification(path)
