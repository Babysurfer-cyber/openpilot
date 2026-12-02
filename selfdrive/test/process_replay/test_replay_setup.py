import os

import pytest

from cereal import car
from opendbc.car.mock.values import CAR
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.test.process_replay.process_replay import (
  _replay_multi_process,
  generate_params_config,
  get_car_params_callback,
  get_process_config,
)


def test_longitudinal_replay_uses_registered_params():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True)
  replay_params = generate_params_config(CP=cp)
  params = Params()
  for key, value in replay_params.items():
    params.put_bool(key, value)
  assert params.get_bool("AlphaLongitudinalEnabled")


def test_fingerprint_override_uses_interface_class():
  get_car_params_callback(None, None, [], CAR.MOCK)
  with car.CarParams.from_bytes(Params().get("CarParams")) as cp:
    assert cp.carFingerprint == CAR.MOCK


def test_params_failure_restores_environment(monkeypatch):
  monkeypatch.setenv("PROC_NAME", "caller")
  monkeypatch.setenv("SIMULATION", "caller")
  monkeypatch.delenv("REPLAY", raising=False)
  original_env = dict(os.environ)
  output = {}
  with pytest.raises(UnknownKeyName, match="ReplaySetupUnknownKey"):
    _replay_multi_process([get_process_config("controlsd")], [], None, None, {"ReplaySetupUnknownKey": True}, output, True)
  assert os.environ == original_env
  assert output == {}
