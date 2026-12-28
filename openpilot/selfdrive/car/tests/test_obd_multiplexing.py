from types import SimpleNamespace

import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.car import card


@pytest.mark.parametrize("requested", [False, True])
def test_obd_callback_waits_for_matching_panda_mode(tmp_path, monkeypatch, requested):
  params = Params(str(tmp_path))
  params.put_bool("ObdMultiplexingEnabled", not requested, block=True)
  params.put_bool("ObdMultiplexingApplied", not requested, block=True)
  waits = []

  def sleep(_):
    waits.append(params.get("ObdMultiplexingApplied"))
    assert params.get("ObdMultiplexingEnabled") == requested
    # A reconnect can acknowledge the previous mode before it applies the new request.
    params.put_bool("ObdMultiplexingApplied", requested if len(waits) == 2 else not requested, block=True)

  monkeypatch.setattr(card, "time", SimpleNamespace(monotonic=lambda: 0.0, sleep=sleep))
  card.obd_callback(params)(requested)
  assert waits == [None, not requested]


def test_obd_callback_rejects_unconfirmed_existing_request(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  params.put_bool("ObdMultiplexingEnabled", False, block=True)
  times = iter((0.0, 11.0))
  monkeypatch.setattr(card, "time", SimpleNamespace(monotonic=lambda: next(times)))

  with pytest.raises(TimeoutError, match="did not confirm"):
    card.obd_callback(params)(False)
  assert params.get("FirmwareQueryDone") is None


@pytest.mark.parametrize("old_enabled", [False, True])
def test_defender_requires_new_confirmation_even_with_old_ack(tmp_path, monkeypatch, old_enabled):
  from opendbc.car.landrover.diagnostic_query import get_fw_query_policy
  from opendbc.car.landrover.values import CAR
  params = Params(str(tmp_path))
  params.put_bool("ObdMultiplexingEnabled", old_enabled, block=True)
  params.put_bool("ObdMultiplexingApplied", old_enabled, block=True)
  waits = []

  def sleep(_):
    waits.append(params.get("ObdMultiplexingApplied"))
    assert params.get("ObdMultiplexingEnabled") is False
    params.put_bool("ObdMultiplexingApplied", False, block=True)

  monkeypatch.setattr(card, "time", SimpleNamespace(monotonic=lambda: 0.0, sleep=sleep))
  callback = card.obd_callback(params, get_fw_query_policy(CAR.LANDROVER_DEFENDER_2023))
  callback(False)
  callback(False)
  assert waits == [None]
  # Reconnect removes the acknowledgement; the same callback must await the new one.
  params.remove("ObdMultiplexingApplied")
  callback(False)
  assert waits == [None, None]
  with pytest.raises(ValueError, match="reserved"):
    callback(True)
  assert params.get("ObdMultiplexingEnabled") is False


def test_defender_never_accepts_stale_ack_or_failed_apply(tmp_path, monkeypatch):
  from opendbc.car.landrover.diagnostic_query import get_fw_query_policy
  from opendbc.car.landrover.values import CAR
  params = Params(str(tmp_path))
  params.put_bool("ObdMultiplexingApplied", False, block=True)
  params.put_bool("FirmwareQueryDone", True, block=True)
  times = iter((0., 11.))
  monkeypatch.setattr(card, "time", SimpleNamespace(monotonic=lambda: next(times)))
  with pytest.raises(TimeoutError):
    card.obd_callback(params, get_fw_query_policy(CAR.LANDROVER_DEFENDER_2023))(False)
  assert params.get("ObdMultiplexingApplied") is None
  assert params.get("FirmwareQueryDone") is None
