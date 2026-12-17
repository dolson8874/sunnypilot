"""Offline review of model specifications without a runner, weights, or a device.

UI and sunnylink consult models.blendful_support, not this artifact inspector.

Configuration capability is separate from per-frame Blendful eligibility. Only
reviewed parsers establish coordinates/units; array sizes alone do not do that.
"""
import base64
import builtins
import io
import json
import os
from pathlib import Path
import pickle
import pickletools
import struct

from openpilot.sunnypilot.modeld_v2.blendful_runner import (
  effective_output_slices, verify_parser_contract,
)

MAX_METADATA_BYTES = 16 << 20
MAX_HEADER_OPS = 1_000_000
PLAIN_MAGIC = b'SPTGPLN1'


class _Opaque(dict):
  """Discard serialized executable objects; never resolve or call their classes."""
  def __new__(cls, *args, **kwargs): return super().__new__(cls)
  def __init__(self, *args, **kwargs): pass
  def __setstate__(self, state): pass
  def append(self, item): pass
  def extend(self, items): pass
  def add(self, item): pass
  __hash__ = object.__hash__


class _SpecificationUnpickler(pickle.Unpickler):
  def __init__(self, file, *, header=False):
    super().__init__(file)
    self.header = header

  def find_class(self, module, name):
    if module == 'builtins' and name in ('slice', 'tuple', 'list', 'dict', 'set', 'frozenset', 'complex'):
      return getattr(builtins, name)
    if self.header:
      return _Opaque
    raise ValueError('executable metadata')

  def persistent_load(self, pid):
    if self.header:
      return _Opaque()
    raise ValueError('external metadata')


def _unpickle(data, *, header=False):
  # EXT opcodes can consult pickle's global extension cache without find_class.
  for count, (op, _, _) in enumerate(pickletools.genops(data)):
    if count >= MAX_HEADER_OPS or op.name in ('EXT1', 'EXT2', 'EXT4'):
      raise ValueError('unsupported metadata opcode')
  return _SpecificationUnpickler(io.BytesIO(data), header=header).load()


def _read(file, size):
  if not 0 <= size <= MAX_METADATA_BYTES:
    raise ValueError('metadata size')
  data = file.read(size)
  if len(data) != size:
    raise ValueError('truncated metadata')
  return data


def _varint(file):
  value = 0
  for shift in range(0, 70, 7):
    byte = _read(file, 1)[0]
    value |= (byte & 127) << shift
    if not byte & 128:
      return value
  raise ValueError('protobuf varint')


def _fields(file, end):
  count = 0
  while file.tell() < end:
    count += 1
    if count > 4096:
      raise ValueError('metadata fields')
    tag = _varint(file)
    number, wire = tag >> 3, tag & 7
    if not number:
      raise ValueError('protobuf field')
    if wire == 0:
      _varint(file)
      continue
    length = _varint(file) if wire == 2 else {1: 8, 5: 4}.get(wire)
    if length is None or file.tell() + length > end:
      raise ValueError('protobuf length')
    start = file.tell()
    yield number, wire, length
    file.seek(start + length)
  if file.tell() != end:
    raise ValueError('protobuf boundary')


def _onnx_slices(file, size):
  # Seek past graph/weights. Read only ModelProto.metadata_props (field 14).
  encoded = None
  total = 0
  for number, wire, length in _fields(file, size):
    if number != 14 or wire != 2:
      continue
    total += length
    if total > MAX_METADATA_BYTES:
      raise ValueError('metadata size')
    entry = io.BytesIO(_read(file, length))
    strings = {}
    for field, kind, n in _fields(entry, length):
      if field in (1, 2) and kind == 2:
        if field in strings:
          raise ValueError('duplicate metadata property')
        strings[field] = _read(entry, n).decode('utf-8')
    if strings.get(1) == 'output_slices':
      if encoded is not None:
        raise ValueError('duplicate output slices')
      encoded = strings.get(2)
  return _decode_slices(encoded)


def _decode_slices(encoded):
  if not isinstance(encoded, str) or len(encoded) > MAX_METADATA_BYTES:
    raise ValueError('missing output slices')
  return _unpickle(base64.b64decode(''.join(encoded.split()), validate=True))


def read_specification(path):
  """Metadata only: ONNX properties, plain bundle extras, or stock OOB header.

  OOB code objects become inert placeholders. No model pickle is executed, no
  out-of-band weight buffer is read, and no tinygrad/device module is imported.
  """
  with open(path, 'rb') as file:
    size = os.fstat(file.fileno()).st_size
    if Path(path).suffix == '.onnx':
      return {'metadata': {'metadata': {'output_slices': _onnx_slices(file, size)}}}, True
    prefix = _read(file, 8)
    if prefix == PLAIN_MAGIC:
      length = struct.unpack('<Q', _read(file, 8))[0]
      header = json.loads(_read(file, length))
      start = 16 + length
      blob = start + -start % 256
      lo, hi = header['extras']
      if type(lo) is not int or type(hi) is not int or not 0 <= lo < hi or blob + hi > size:
        raise ValueError('metadata bounds')
      file.seek(blob + lo)
      data = _unpickle(_read(file, hi - lo))
      return data, 'input_specs' in data
    length = struct.unpack('<Q', prefix)[0]
    data = _unpickle(_read(file, length), header=True)
    return data, True


def specification_contract(data, native, runner, is20hz=None):
  if not isinstance(data, dict) or not isinstance(metadata := data.get('metadata'), dict):
    raise ValueError('metadata structure')
  if runner == 'stock':
    from openpilot.selfdrive.modeld.constants import ModelConstants as Constants
    from openpilot.selfdrive.modeld.parse_model_outputs import Parser
  else:
    from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
    if is20hz is None:
      is20hz = not native and 'model' not in metadata
    if is20hz:
      from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants as Constants
    else:
      from openpilot.sunnypilot.modeld_v2.constants import ModelConstants as Constants
  if native:
    raw = metadata['metadata']['output_slices']
    slices = raw if isinstance(raw, dict) else _decode_slices(raw)
  elif 'model' in metadata:
    slices = metadata['model']['output_slices']
  else:
    keys = [k for k in metadata if k not in ('vision', 'warp_dev')]
    if not keys:
      raise ValueError('missing policy metadata')
    slices = effective_output_slices(metadata['vision']['output_slices'], [metadata[k]['output_slices'] for k in keys], keys)
  return verify_parser_contract(Parser, slices, Constants)
