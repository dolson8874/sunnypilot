"""Retired CCM trials cannot be re-enabled by legacy settings or observations."""
import json
from pathlib import Path

from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record, source_metadata
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
from openpilot.selfdrive.ui.landrover.tests.test_settings import panel as settings_panel, stored, refresh
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw, NOW, install_all_slots

scene, panel = marker_scene, settings_panel


def test_old_ccm_state_cannot_restore_calculations_or_change_corrected_values(scene):
  scene.widget.ccm_comparison_mode = 2  # Legacy harness state is inert.
  scene.widget._snapshot[8]['ccm_alignment'] = {'horizontal_deg': 20., 'vertical_deg': 15.}
  draw(scene)
  record = bounded_record(scene.widget._journal_pending)
  assert 'ccm_primary_comparison' not in record and 'ccm_primary_comparison' not in record['context']
  assert not hasattr(scene.widget, '_ccm_comparison')
  assert record['radar_distance_basis']['offset_m'] == 4.82
  assert next(c for c in record['context']['readout_cells'] if c['role']=='radar' and c['quantity']=='distance')['text']=='25.2'


def test_old_setting_is_preserved_but_no_menu_reads_or_updates_it(panel):
  view,state=panel
  state.params.put('DefenderCcmComparison',2,block=True)
  before=stored(state.params)
  refresh(view)
  assert stored(state.params)==before
  assert not hasattr(view,'_ccm_comparison_mode')
  assert state.params.get('DefenderCcmComparison')==2


def test_receiver_no_longer_decodes_alignment_experiments(monkeypatch):
  core=receiver_scene(monkeypatch)
  snap=core.snapshot(NOW)
  assert snap[0] and snap[3].state=='complete'
  assert 'ccm_alignment' not in snap[8]


def test_all_slots_and_source_metadata_have_no_ccm_trials(scene):
  install_all_slots(scene);draw(scene,all_slots=True)
  record=bounded_record(scene.widget._journal_pending)
  assert len(record['render']['latest']['items'])==41
  assert 'ccm_primary_comparison' not in record
  assert len(json.dumps(record,allow_nan=False).encode())<131072
  metadata=source_metadata()
  assert not any('ccm_comparison' in name for name in metadata['runtime_file_sha256'])
  assert not (Path(__file__).parents[1]/'ccm_comparison.py').exists()
