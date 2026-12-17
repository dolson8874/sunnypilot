"""Blendful specification review registry, joined to existing model catalogs.

This is permission to configure Blendful, not evidence of successful inference
or a command to apply correction. No model files, weights or devices are read.
"""
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path

from openpilot.cereal import custom
from openpilot.sunnypilot.modeld_v2.blendful_runner import BlendfulContract, CONTRACT_REVISION, verify_parser_contract
from openpilot.sunnypilot.models.fetcher import ModelFetcher, ModelParser
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION, get_selected_bundle
from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL, DEFAULT_MODEL_REF, DEFAULT_BIG_MODEL, DEFAULT_BIG_MODEL_REF

REGISTRY_PATH = Path(__file__).with_suffix('.json')
AXIS_CONTRACT = 'device_x_forward_y_right_z_down_m_33_samples_20hz_v1'


@lru_cache(maxsize=1)
def registry():
  with REGISTRY_PATH.open() as file:
    data = json.load(file)
  if data.get('revision') != CONTRACT_REVISION:
    raise ValueError('Blendful registry revision')
  return data


@lru_cache(maxsize=32)
def _contract_report(key):
  spec = registry()['contracts'][key]
  digest = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()[:16]
  if key != digest or spec.get('axis_contract') != AXIS_CONTRACT:
    return BlendfulContract(False, 'axisContract')
  if spec['parser'] == 'stock':
    from openpilot.selfdrive.modeld.constants import ModelConstants as Constants
    from openpilot.selfdrive.modeld.parse_model_outputs import Parser
  elif spec['parser'] == 'modeld_v2':
    from openpilot.sunnypilot.modeld_v2.constants import ModelConstants as Constants
    from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
  else:
    return BlendfulContract(False, 'parserContract')
  slices, start = {}, 0
  for name, size in spec['output_sizes'].items():
    if type(size) is not int or not 0 < size <= 32768:
      return BlendfulContract(False, f'outputSize:{name}')
    slices[name] = slice(start, start + size)
    start += size
  return verify_parser_contract(Parser, slices, Constants)


def _reviewed(source, catalog, ref, runner, is20hz, sha=None):
  for row in registry()['models']:
    if (row['source'], row['catalog'], row['ref'], row['runner'], row.get('is20hz')) != (source, catalog, ref, runner, is20hz):
      continue
    if sha is not None and row.get('artifact_sha256') != sha:
      return BlendfulContract(False, 'reviewPending:artifactChanged')
    if row['status'] == 'pending':
      return BlendfulContract(False, 'reviewPending:' + row['reason'])
    report = _contract_report(row['contract'])
    expected = 'stock' if runner == 'stock' else 'modeld_v2'
    if registry()['contracts'][row['contract']]['parser'] != expected:
      return BlendfulContract(False, 'parserContract')
    if row['status'] == 'supported' and report.supported:
      return report
    return BlendfulContract(False, row['reason'] if row['status'] == 'unsupported' else report.detail)
  return BlendfulContract(False, 'reviewPending:modelVersion')


def bundle_support(bundle, source, params=None):
  """Use catalog/ref/runner/artifact identity; never grant support by display name."""
  url = ModelFetcher.MODEL_SOURCES[source][0]
  if params is not None:
    active = params.get('ModelManager_ActiveJson')
    if isinstance(active, dict) and active.get(source, url) != url:
      return BlendfulContract(False, 'reviewPending:catalogVersion')
  if registry()['catalogs'].get(source, {}).get('url') != url:
    return BlendfulContract(False, 'reviewPending:catalogVersion')
  if bundle.minimumSelectorVersion != REQUIRED_JSON_VERSION:
    return BlendfulContract(False, 'reviewPending:selectorVersion')
  if str(bundle.runner) != 'tinygrad':
    return BlendfulContract(False, 'parserContract')
  if not bundle.models or not bundle.ref:
    return BlendfulContract(False, 'reviewPending:bundleMetadata')
  artifact = bundle.models[0].artifact
  return _reviewed(source, Path(url).name, bundle.ref, str(bundle.runner), bundle.is20hz, artifact.downloadUri.sha256)


def selected_support(params, source):
  try:
    if source not in ACTIVE_BUNDLE_KEYS:
      return BlendfulContract(False, 'reviewPending:modelSource')
    bundle = get_selected_bundle(params, source)
    if params.get(ACTIVE_BUNDLE_KEYS[source]) and bundle is None:
      return BlendfulContract(False, 'reviewPending:bundleMetadata')
    runner = params.get('ModelRunnerTypeCache', return_default=True)
    if bundle is not None and runner != bundle.runner:
      return BlendfulContract(False, 'reviewPending:runnerTransition')
    if runner == custom.ModelManagerSP.Runner.stock:
      ref = DEFAULT_BIG_MODEL_REF if source == 'chestnut' else DEFAULT_MODEL_REF
      # Names are only labels. The reviewed default ref/runner is the identity.
      return _reviewed(source, 'stock-default', ref, 'stock', None)
    if runner == custom.ModelManagerSP.Runner.tinygrad:
      if os.environ.get('COMBINED_MODEL_PKL'):
        return BlendfulContract(False, 'reviewPending:localOverride')
      if bundle is None:
        return BlendfulContract(False, 'reviewPending:bundleMetadata')
      return bundle_support(bundle, source, params)
    return BlendfulContract(False, 'reviewPending:modelRunner')
  except Exception:
    return BlendfulContract(False, 'reviewPending:registryUnavailable')


def support_status(report):
  return 'supported' if report.supported else 'pending' if report.detail.startswith(('reviewPending:', 'notVerified')) else 'unsupported'


def support_explanation(report):
  if report.supported:
    return 'Model output specification compatible with Blendful'
  if support_status(report) == 'pending':
    return 'Blendful compatibility review is pending for this model version and runner.'
  if report.detail.startswith('outputMissing:'):
    return 'Blendful requires path, lane position, probability and uncertainty outputs.'
  return 'The selected model output specification is incompatible with Blendful.'


def inventory(params):
  """Derive the list from existing cached catalogs, without network or model IO."""
  rows = []
  for source, (_, suffix) in ModelFetcher.MODEL_SOURCES.items():
    name, ref = (DEFAULT_BIG_MODEL, DEFAULT_BIG_MODEL_REF) if source == 'chestnut' else (DEFAULT_MODEL, DEFAULT_MODEL_REF)
    report = _reviewed(source, 'stock-default', ref, 'stock', None)
    rows.append({'name': name, 'source': source, 'catalog': 'stock-default', 'ref': ref, 'runner': 'stock',
                 'status': support_status(report), 'reason': report.detail})
    raw = params.get(f'ModelManager_ModelsCache{suffix}')
    for bundle in ModelParser.parse_models(raw if isinstance(raw, dict) else {}):
      report = bundle_support(bundle, source, params)
      rows.append({'name': bundle.displayName, 'source': source, 'catalog': Path(ModelFetcher.MODEL_SOURCES[source][0]).name,
                   'ref': bundle.ref, 'runner': str(bundle.runner), 'status': support_status(report), 'reason': report.detail})
  return rows


if __name__ == '__main__':
  import argparse
  from openpilot.common.params import Params
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--reviewed', action='store_true', help='List bundled review records instead of the device catalog')
  args = parser.parse_args()
  print(json.dumps(registry()['models'] if args.reviewed else inventory(Params()), indent=2))
