"""Configuration permission is catalog/specification based, never a name gate."""
from copy import deepcopy
import hashlib
import json

import pytest

from openpilot.cereal import custom
from openpilot.sunnypilot.models import blendful_support as mod
from openpilot.sunnypilot.modeld_v2.blendful_runner import selected_model_support, SUPPORT_PARAM
from openpilot.sunnypilot.modeld_v2.tests.test_blendful_runner import Parameters, BlendfulRunner, Streams, output, model, prepare


@pytest.fixture
def context(monkeypatch):
  data = deepcopy(mod.registry())
  monkeypatch.setattr(mod, 'registry', lambda: data)
  mod._contract_report.cache_clear()
  monkeypatch.delenv('COMBINED_MODEL_PKL', raising=False)
  params = Parameters(False)
  params.values['ModelRunnerTypeCache'] = int(custom.ModelManagerSP.Runner.stock)
  yield params, data
  mod._contract_report.cache_clear()


def select(params, data, source='qcom'):
  row = next(r for r in data['models'] if r['source'] == source and r['runner'] == 'tinygrad')
  bundle = {'displayName': row['name'], 'ref': row['ref'], 'runner': row['runner'], 'is20hz': row['is20hz'],
            'minimumSelectorVersion': row['selector_version'],
            'models': [{'artifact': {'fileName': 'selected.pkl', 'downloadUri': {'sha256': row['artifact_sha256']}}}]}
  params.values[mod.ACTIVE_BUNDLE_KEYS[source]] = bundle
  params.values['ModelRunnerTypeCache'] = int(custom.ModelManagerSP.Runner.tinygrad)
  return row, bundle


def test_stock_defaults_are_configurable_offroad_without_model_io_or_runtime_cache(context, monkeypatch):
  params, _ = context
  # Weight/model access or inference is not part of selected_model_support.
  monkeypatch.setattr('builtins.open', lambda *a, **kw: pytest.fail('unexpected model read'))
  assert params.get(SUPPORT_PARAM) is None
  for source in ('qcom', 'chestnut'):
    assert selected_model_support(params, source).supported
  assert not params.get_bool('Blendful') and params.writes == 0


def test_registered_catalog_rows_and_shared_contracts_are_consistent():
  data = mod.registry()
  assert len(data['contracts']) < len(data['models'])
  seen = set()
  for row in data['models']:
    identity = row['source'], row['catalog'], row['ref'], row['runner']
    assert identity not in seen
    seen.add(identity)
    assert row['name'] and row['ref'] and row['selector_version'] == mod.REQUIRED_JSON_VERSION
    report = mod._reviewed(row['source'], row['catalog'], row['ref'], row['runner'], row['is20hz'], row['artifact_sha256'])
    assert mod.support_status(report) == row['status']


def test_display_name_is_not_an_allowlist_and_runtime_cache_is_not_permission(context):
  params, data = context
  _, bundle = select(params, data)
  bundle['displayName'] = 'Completely different label'
  assert selected_model_support(params, 'qcom').supported
  params.values[SUPPORT_PARAM] = {'revision': 1, 'models': {}}
  assert selected_model_support(params, 'qcom').supported
  bundle['ref'] = 'new-unreviewed-version'
  params.values[SUPPORT_PARAM] = {'revision': 1, 'models': {'fake': {'supported': True}}}
  report = selected_model_support(params, 'qcom')
  assert not report.supported and mod.support_status(report) == 'pending'


@pytest.mark.parametrize('change', ['ref', 'hash', 'runner', 'cadence', 'catalog', 'selector'])
def test_identity_changes_require_new_review(context, change):
  params, data = context
  _, bundle = select(params, data)
  assert selected_model_support(params, 'qcom').supported
  if change == 'ref': bundle['ref'] = 'different'
  if change == 'hash': bundle['models'][0]['artifact']['downloadUri']['sha256'] = 'changed'
  if change == 'runner': params.values['ModelRunnerTypeCache'] = int(custom.ModelManagerSP.Runner.stock)
  if change == 'cadence': bundle['is20hz'] = not bundle['is20hz']
  if change == 'catalog': params.values['ModelManager_ActiveJson'] = {'qcom': 'new-version.json'}
  if change == 'selector': bundle['minimumSelectorVersion'] += 1
  before = deepcopy(params.values)
  report = selected_model_support(params, 'qcom')
  assert mod.support_status(report) == 'pending'
  assert params.values == before and params.writes == 0


def test_missing_required_output_is_unsupported_not_pending(context):
  params, data = context
  row, _ = select(params, data)
  spec = deepcopy(data['contracts'][row['contract']])
  del spec['output_sizes']['lane_lines']
  key = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()[:16]
  data['contracts'][key] = spec
  row.update(contract=key, status='unsupported', reason='outputMissing:lane_lines')
  report = selected_model_support(params, 'qcom')
  assert mod.support_status(report) == 'unsupported'
  assert 'requires path' in mod.support_explanation(report)
  row['status'] = 'supported'  # A mistaken table flag cannot override its contract.
  assert not selected_model_support(params, 'qcom').supported


def test_registry_or_parser_contract_failure_cannot_enable_settings(context):
  params, data = context
  row, _ = select(params, data)
  data['contracts'][row['contract']]['axis_contract'] = 'unknown units'
  assert not selected_model_support(params, 'qcom').supported
  row['contract'] = 'not-a-known-contract'
  report = selected_model_support(params, 'qcom')
  assert mod.support_status(report) == 'pending'


def test_source_split_and_local_override_remain_pending(context, monkeypatch):
  params, data = context
  _, small = select(params, data, 'qcom')
  _, big = select(params, data, 'chestnut')
  assert selected_model_support(params, 'qcom').supported and selected_model_support(params, 'chestnut').supported
  big['ref'] = 'unreviewed'
  assert not selected_model_support(params, 'chestnut').supported and selected_model_support(params, 'qcom').supported
  monkeypatch.setenv('COMBINED_MODEL_PKL', '/local/override.pkl')
  assert mod.support_status(selected_model_support(params, 'qcom')) == 'pending'
  assert small['ref'] != big['ref']


def test_derived_inventory_has_names_versions_status_reasons_and_new_models(context):
  params, data = context
  _, bundle = select(params, data)
  params.values['ModelManager_ModelsCache'] = {'bundles': [{
    'index': 1, 'display_name': bundle['displayName'], 'short_name': 'label', 'generation': 10, 'environment': 'release',
    'minimum_selector_version': 21, 'runner': 'tinygrad', 'is_20hz': bundle['is20hz'], 'ref': bundle['ref'],
    'models': [{'type': 'chunked', 'artifact': {'file_name': 'model.pkl', 'download_uri': {
      'url': 'https://example.invalid/model.pkl', 'sha256': bundle['models'][0]['artifact']['downloadUri']['sha256']}}}]}]}
  rows = mod.inventory(params)
  assert len(rows) == 3 and all(r['name'] and r['catalog'] and r['ref'] and r['runner'] and r['reason'] for r in rows)
  assert all(r['status'] == 'supported' for r in rows)
  params.values['ModelManager_ModelsCache']['bundles'][0]['ref'] = 'future-model'
  assert mod.inventory(params)[-2]['status'] == 'pending'


def test_settings_support_does_not_bypass_runtime_frame_guards(context):
  params, _ = context
  assert selected_model_support(params, 'qcom').supported
  params.values['Blendful'] = True
  bridge, sm, source = BlendfulRunner(params, ''), Streams(), model()
  data = output(); data['lane_lines'][0, 1, 1, 0] = float('nan')
  prepare(bridge, source, data, sm)
  assert bridge(.001) == 0 and bridge.controller.reason == 'inputInvalid'
  sm['carControl'].latActive = False
  prepare(bridge, source, output(), sm, tick=2)
  assert bridge(.001) == 0 and bridge.controller.reason == 'inactive'
