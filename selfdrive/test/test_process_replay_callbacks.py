"""Replay startup contracts without launching native managed processes.

Only the tested replay definitions are loaded so these regressions can also run
before the native IPC build. Parameter messages still use the real Cereal schema.
"""
import ast
import os
import re
import signal
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from cereal import car, log
from opendbc.safety import ALTERNATIVE_EXPERIENCE


ROOT = Path(__file__).resolve().parents[2]
REPLAY = Path(__file__).with_name("process_replay") / "process_replay.py"
REGISTERED_KEYS = set(re.findall(r'\{"([^"]+)"\s*,', (ROOT / "common/params_keys.h").read_text()))


def replay_definitions(**dependencies):
  tree = ast.parse(REPLAY.read_text())
  functions = {"get_car_params_callback", "calibration_car_params_callback", "generate_params_config"}
  classes = {"DummySocket", "ProcessContainer"}
  methods = {"_setup_env", "_clean_env", "stop"}
  selected = []
  for node in tree.body:
    if isinstance(node, ast.FunctionDef) and node.name in functions:
      selected.append(node)
    elif isinstance(node, ast.ClassDef) and node.name in classes:
      if node.name == "ProcessContainer":
        node.body = [method for method in node.body if isinstance(method, ast.FunctionDef) and method.name in methods]
      selected.append(node)
  tree.body = selected
  namespace = {"Any": Any, "os": os, "signal": signal, "car": car,
               "ALTERNATIVE_EXPERIENCE": ALTERNATIVE_EXPERIENCE, **dependencies}
  exec(compile(tree, str(REPLAY), "exec"), namespace)
  return namespace


class ReplayParams:
  def __init__(self, values=None, defaults=None):
    self.values = {} if values is None else values.copy()
    self.defaults = {} if defaults is None else defaults.copy()

  def _check(self, key):
    assert key in REGISTERED_KEYS, f"Replay used an unregistered parameter: {key}"

  def get(self, key):
    self._check(key)
    return self.values.get(key)

  def get_bool(self, key):
    self._check(key)
    value = self.values.get(key, False)
    assert isinstance(value, bool)
    return value

  def put(self, key, value):
    self._check(key)
    self.values[key] = value

  def put_bool(self, key, value):
    assert isinstance(value, bool)
    self.put(key, value)

  def all_keys(self):
    return self.defaults.keys()

  def get_default_value(self, key):
    self._check(key)
    return self.defaults[key]


@pytest.mark.parametrize("callback_name", ["get_car_params_callback", "calibration_car_params_callback"])
def test_explicit_fingerprint_uses_class_registry_and_persists_parameters(callback_name):
  params = ReplayParams()
  calls = []

  class CarInterface:
    @staticmethod
    def get_non_essential_params(fingerprint):
      calls.append(fingerprint)
      return car.CarParams.new_message(carFingerprint=fingerprint, mass=1700.)

  functions = replay_definitions(Params=lambda: params, interfaces={"TEST_CAR": CarInterface})
  functions[callback_name](None, None, (), "TEST_CAR")
  assert calls == ["TEST_CAR"]
  with car.CarParams.from_bytes(params.values["CarParams"]) as decoded:
    assert decoded.carFingerprint == "TEST_CAR"
    assert decoded.mass == 1700.


@pytest.mark.parametrize("alpha_long,is_release", [(False, False), (False, True), (True, False), (True, True)])
@pytest.mark.parametrize("callback_name", ["get_car_params_callback", "calibration_car_params_callback"])
def test_cached_fingerprint_passes_current_flags_and_preserves_parameters(alpha_long, is_release, callback_name):
  recorded = car.CarParams.new_message(carFingerprint="RECORDED_CAR", mass=1840., wheelbase=2.75)
  recorded_bytes = recorded.to_bytes()
  params = ReplayParams({"CarParamsCache": recorded_bytes, "AlphaLongitudinalEnabled": alpha_long,
                         "IsReleaseBranch": is_release, "DisengageOnAccelerator": True})
  can_message = log.Event.new_message()
  can_message.init("can", 1)
  can_message.can[0].address = 0x123
  calls = []

  def can_callbacks(can, sendcan):
    assert can.data == [can_message.to_bytes()]
    return can, sendcan

  def get_car(can_recv, can_send, set_obd_multiplexing, alpha_long_allowed, is_release, num_pandas=1, cached_params=None):
    calls.append((alpha_long_allowed, is_release, num_pandas))
    assert cached_params.carFingerprint == "RECORDED_CAR"
    assert cached_params.mass == 1840.
    assert cached_params.wheelbase == 2.75
    assert set_obd_multiplexing(False) is None
    return SimpleNamespace(CP=cached_params.as_builder())

  functions = replay_definitions(Params=lambda: params, can_comm_callbacks=can_callbacks, get_car=get_car)
  functions[callback_name](None, None, [can_message.as_reader()], None)
  assert calls == [(alpha_long, is_release, 1)]
  assert params.values["CarParams"] == recorded_bytes


@pytest.mark.parametrize("not_car", [False, True])
def test_calibration_stores_the_recorded_parameters_without_refingerprinting(not_car):
  params = ReplayParams()
  recorded = car.CarParams.new_message(carFingerprint="RECORDED_CAR", mass=1840., wheelbase=2.75, notCar=not_car)
  recorded_bytes = recorded.as_reader().as_builder().to_bytes()
  messages = [SimpleNamespace(which=lambda: "carParams", carParams=recorded.as_reader())]
  functions = replay_definitions(Params=lambda: params, interfaces={})
  functions["calibration_car_params_callback"](None, None, messages, None)
  assert params.values["CarParams"] == recorded_bytes


def test_calibration_explicit_fingerprint_overrides_recorded_parameters():
  params = ReplayParams()
  calls = []

  class CarInterface:
    @staticmethod
    def get_non_essential_params(fingerprint):
      calls.append(fingerprint)
      return car.CarParams.new_message(carFingerprint=fingerprint, mass=1700.)

  recorded = car.CarParams.new_message(carFingerprint="RECORDED_CAR", mass=1840.)
  messages = [SimpleNamespace(which=lambda: "carParams", carParams=recorded.as_reader())]
  functions = replay_definitions(Params=lambda: params, interfaces={"TEST_CAR": CarInterface})
  functions["calibration_car_params_callback"](None, None, messages, "TEST_CAR")
  assert calls == ["TEST_CAR"]
  with car.CarParams.from_bytes(params.values["CarParams"]) as decoded:
    assert decoded.carFingerprint == "TEST_CAR"
    assert decoded.mass == 1700.


def test_calibration_without_recorded_parameters_or_can_fails_clearly():
  params = ReplayParams()
  functions = replay_definitions(Params=lambda: params)
  with pytest.raises(AssertionError, match="CAN messages are required for fingerprinting"):
    functions["calibration_car_params_callback"](None, None, (), None)
  assert "CarParams" not in params.values


@pytest.mark.parametrize("openpilot_long", [False, True])
def test_generated_parameters_use_registered_longitudinal_key(openpilot_long):
  params = car.CarParams.new_message(carFingerprint="TEST_CAR", openpilotLongitudinalControl=openpilot_long)
  result = replay_definitions()["generate_params_config"](CP=params)
  assert set(result) <= REGISTERED_KEYS
  assert "ExperimentalLongitudinalEnabled" not in result
  assert result.get("AlphaLongitudinalEnabled", False) is openpilot_long
  assert result["DisengageOnAccelerator"] is True


def test_setup_loads_missing_registered_defaults_and_preserves_explicit_values(monkeypatch):
  params = ReplayParams({"LaneChangeDelay": 7.0}, {"LaneChangeDelay": 3.0, "MyDrivingMode": 3,
                        "AlphaLongitudinalEnabled": False, "LaneLineCheck": 2, "CarParamsCache": None})
  functions = replay_definitions(Params=lambda: params)
  container = functions["ProcessContainer"]()
  container.cfg = SimpleNamespace(proc_name="plannerd", simulation=True)
  monkeypatch.setenv("PROC_NAME", "original")
  monkeypatch.setenv("SIMULATION", "0")
  container._setup_env({"MyDrivingMode": 5, "AlphaLongitudinalEnabled": True}, {})
  assert params.values == {"LaneChangeDelay": 7.0, "MyDrivingMode": 5,
                           "AlphaLongitudinalEnabled": True, "LaneLineCheck": 2}
  assert os.environ["PROC_NAME"] == "plannerd"
  assert os.environ["SIMULATION"] == "1"


@pytest.mark.parametrize("context_started", [False, True])
def test_cleanup_preserves_original_startup_exception(context_started):
  calls = []
  functions = replay_definitions()
  container = functions["ProcessContainer"]()
  container.prefix = nullcontext()
  container.prefix.clean_dirs = lambda: calls.append("clean_dirs")
  container.process = SimpleNamespace(signal=lambda value: calls.append(value), stop=lambda: calls.append("stop"))
  container.rc = SimpleNamespace(close_context=lambda: calls.append("close_context")) if context_started else None
  container.environ_config = {"REPLAY_CONTRACT_TEST": "1"} if context_started else None
  clean_env = container._clean_env

  def clean_environment():
    calls.append("clean_env")
    clean_env()

  container._clean_env = clean_environment
  original = RuntimeError("startup failed before IPC was ready")
  with pytest.MonkeyPatch.context() as monkeypatch:
    monkeypatch.setenv("PROC_NAME", "plannerd")
    monkeypatch.setenv("SIMULATION", "1")
    if context_started:
      monkeypatch.setenv("REPLAY_CONTRACT_TEST", "1")
    with pytest.raises(RuntimeError) as caught:
      try:
        raise original
      finally:
        container.stop()
    assert "PROC_NAME" not in os.environ
    assert "SIMULATION" not in os.environ
    if context_started:
      assert "REPLAY_CONTRACT_TEST" not in os.environ
  assert caught.value is original
  assert calls == [signal.SIGKILL, "stop", *(["close_context"] if context_started else []), "clean_dirs", "clean_env"]


def test_failed_parameter_setup_still_cleans_replay_environment():
  params = ReplayParams()
  functions = replay_definitions(Params=lambda: params)
  container = functions["ProcessContainer"]()
  container.cfg = SimpleNamespace(proc_name="plannerd", simulation=True)
  container.environ_config = None
  with pytest.MonkeyPatch.context() as monkeypatch:
    monkeypatch.setenv("PROC_NAME", "before")
    monkeypatch.setenv("SIMULATION", "0")
    monkeypatch.setenv("REPLAY_CONTRACT_TEST", "before")
    with pytest.raises(AssertionError, match="unregistered parameter"):
      try:
        container._setup_env({"ExperimentalLongitudinalEnabled": True}, {"REPLAY_CONTRACT_TEST": "1"})
      finally:
        container._clean_env()
    assert "REPLAY_CONTRACT_TEST" not in os.environ
    assert "PROC_NAME" not in os.environ
    assert "SIMULATION" not in os.environ
