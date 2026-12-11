"""Car-model replay fixture contracts without fetching vehicle logs."""
import ast
import unittest  # noqa: TID251
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import pytest
import requests

from cereal import car


SOURCE = Path(__file__).with_name("test_models.py")


def car_model_fixture(**dependencies):
  tree = ast.parse(SOURCE.read_text())
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "TestCarModelBase")
  cls.decorator_list = []
  methods = {"get_testing_data", "setUp", "test_panda_safety_tx_cases"}
  cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name in methods]
  namespace = {"unittest": unittest, "partial": partial, "DT_CTRL": 0.01,
               "structs": SimpleNamespace(CarControl=car.CarControl), **dependencies}
  exec(compile(ast.Module(body=[cls], type_ignores=[]), str(SOURCE), "exec"), namespace)
  return namespace["TestCarModelBase"]


class Unavailable(Exception):
  pass


@pytest.mark.parametrize("internal", [False, True])
@pytest.mark.parametrize("segment", [None, 7])
def test_logreader_uses_source_callback_and_preserves_source_order(internal, segment):
  calls = []
  source_calls = []
  public, api, public_zst, private = object(), object(), object(), object()
  expected = [private] if internal else [public, api]

  def auto_source(segment_range, mode, sources):
    source_calls.append(sources)
    return [segment_range, mode]

  def logreader(identifier, *, source, sort_by_time):
    assert sort_by_time is True
    assert source("synthetic_range", "rlog") == ["synthetic_range", "rlog"]
    calls.append(identifier)
    if len(calls) == 1 or segment is not None:
      raise Unavailable("synthetic unavailable segment")
    return "synthetic_reader"

  cls = car_model_fixture(LogReader=logreader, LogsUnavailable=Unavailable, auto_source=auto_source,
                          INTERNAL_SEG_LIST="internal" if internal else "", openpilotci_source=public,
                          comma_api_source=api, openpilotci_source_zst=public_zst, internal_source=private,
                          requests=requests)
  cls.test_route = SimpleNamespace(route="synthetic", segment=segment, use_public_dataset=False)
  cls.get_testing_data_from_logreader = staticmethod(lambda reader: (reader, "CAN", False))
  if segment is None:
    assert cls.get_testing_data() == ("synthetic_reader", "CAN", False)
    assert calls == ["synthetic/2", "synthetic/1"]
    assert source_calls == [expected, expected]
  else:
    with pytest.raises(Exception, match="not found or no CAN msgs found"):
      cls.get_testing_data()
    assert calls == ["synthetic/7"] * (1 if internal else 2)
    assert source_calls == ([expected] if internal else [expected, [public_zst]])


def test_logreader_tries_zstd_only_after_all_existing_segment_candidates():
  calls = []
  public, api, public_zst = object(), object(), object()

  def auto_source(segment_range, mode, sources):
    assert mode == "rlog"
    calls.append((segment_range, sources))
    if sources != [public_zst] or segment_range != "synthetic/1":
      raise Unavailable("synthetic unavailable segment")
    return "synthetic_reader"

  def logreader(identifier, *, source, sort_by_time):
    assert sort_by_time is True
    return source(identifier, "rlog")

  cls = car_model_fixture(LogReader=logreader, LogsUnavailable=Unavailable, auto_source=auto_source,
                          INTERNAL_SEG_LIST="", openpilotci_source=public,
                          comma_api_source=api, openpilotci_source_zst=public_zst, requests=requests)
  cls.test_route = SimpleNamespace(route="synthetic", segment=None, use_public_dataset=False)
  cls.get_testing_data_from_logreader = staticmethod(lambda reader: (reader, "CAN", False))
  assert cls.get_testing_data() == ("synthetic_reader", "CAN", False)
  assert calls == [
    ("synthetic/2", [public, api]),
    ("synthetic/1", [public, api]),
    ("synthetic/0", [public, api]),
    ("synthetic/2", [public_zst]),
    ("synthetic/1", [public_zst]),
  ]


def controller_fixture(*, reject=False, silent=False):
  parameters = {}
  instances = []

  class Params:
    def put(self, key, value):
      parameters[key] = value

    def put_bool(self, key, value):
      assert isinstance(value, bool)
      parameters[key] = value

  class Controller:
    def __init__(self, params):
      assert parameters["FingerPrints"] == repr({0: {0x123: 8}})
      assert parameters["ControlsReady"] is True
      self.updated = []
      self.applied = []
      instances.append(self)

    def update(self, message):
      assert message and message[1], "OEM templates require actual input traffic"
      self.updated.append(message)

    def apply(self, control, now_nanos):
      assert len(self.updated) > 200, "capture OEM templates before asking for TX"
      assert now_nanos == self.updated[-1][0]
      self.applied.append((control.cruiseControl.cancel, control.cruiseControl.resume, now_nanos))
      return None, [] if silent else [(0x123, b"\x00" * 8, 0)]

  safety = SimpleNamespace(set_safety_hooks=lambda *_: 0, init_tests=lambda: None,
                           safety_tx_hook=lambda _: not reject, set_cruise_engaged_prev=lambda _: None,
                           set_controls_allowed=lambda _: None)
  library = SimpleNamespace(libsafety=safety, make_CANPacket=lambda addr, bus, dat: (addr, bus, dat))
  cls = car_model_fixture(Params=Params, libsafety_py=library)
  instance = cls()
  instance.fingerprint = {0: {0x123: 8}}
  instance.CP = car.CarParams.new_message()
  instance.CP.init("safetyConfigs", 1)
  instance.CarInterface = Controller
  instance.can_msgs = [(1_000_000_000 + index * 10_000_000, [(0x123, b"\x00" * 8, 0)]) for index in range(1300)]
  instance.setUp()
  return instance, instances


def test_tx_checks_replay_templates_and_cover_all_three_control_cases():
  instance, controllers = controller_fixture()
  instance.test_panda_safety_tx_cases()
  # The initial setUp controller is separate from each inactive/cancel/resume run.
  assert len(controllers) == 4
  for controller, flags in zip(controllers[1:], [(False, False), (True, False), (False, True)], strict=True):
    assert controller.updated == instance.can_msgs[:1250]
    assert len(controller.applied) == 1000
    assert [(cancel, resume) for cancel, resume, _ in controller.applied] == [flags] * 1000
    assert [timestamp for _, _, timestamp in controller.applied] == [message[0] for message in instance.can_msgs[250:1250]]


@pytest.mark.parametrize("failure", ["rejected_packet", "no_transmissions"])
def test_tx_checks_still_reject_unsafe_or_missing_transmissions(failure):
  instance, _ = controller_fixture(reject=failure == "rejected_packet", silent=failure == "no_transmissions")
  with pytest.raises(AssertionError):
    instance.test_panda_safety_tx_cases()


def test_tx_checks_reject_a_route_too_short_for_warmup_and_ten_seconds():
  instance, controllers = controller_fixture()
  instance.can_msgs = instance.can_msgs[:1249]
  with pytest.raises(AssertionError, match="1250"):
    instance.test_panda_safety_tx_cases()
  assert controllers[-1].applied == []
