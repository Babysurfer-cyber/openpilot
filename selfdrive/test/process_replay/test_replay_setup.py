import os

import pytest

from cereal import car
import cereal.messaging as messaging
from opendbc.car.mock.values import CAR
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner, DrivingMode
from openpilot.selfdrive.test.process_replay.process_replay import (
  ProcessContainer,
  _replay_multi_process,
  generate_params_config,
  get_car_params_callback,
  get_process_config,
  replay_process,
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


@pytest.mark.parametrize(("custom_params", "expected_mode"), [
  ({}, DrivingMode.Normal),
  ({"MyDrivingMode": DrivingMode.Safe.value}, DrivingMode.Safe),
])
def test_plannerd_replay_seeds_manager_defaults(tmp_path, custom_params, expected_mode):
  container = ProcessContainer(get_process_config("plannerd"))
  try:
    with container.prefix:
      container._setup_env(generate_params_config(custom_params=custom_params), {"PARAMS_ROOT": str(tmp_path)})
      assert CarrotPlanner().myDrivingMode == expected_mode
  finally:
    container.stop()


def test_calibrationd_replay_starts_with_car_params():
  messages = [messaging.new_message("carState", valid=True).as_reader()]
  for _ in range(6):
    odometry = messaging.new_message("cameraOdometry", valid=True)
    odometry.cameraOdometry.trans = [0.0, 0.0, 0.0]
    odometry.cameraOdometry.transStd = [0.0, 0.0, 0.0]
    messages.append(odometry.as_reader())

  output = replay_process(get_process_config("calibrationd"), messages, fingerprint=CAR.MOCK, disable_progress=True)
  assert output
  assert all(msg.which() == "liveCalibration" and msg.liveCalibration.calStatus == "uncalibrated" for msg in output)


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
