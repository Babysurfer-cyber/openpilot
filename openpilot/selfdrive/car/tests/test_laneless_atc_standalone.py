"""Standalone regression tests: run without openpilot native build dependencies.

Loads the actual production method syntax from the working tree, so ATC
mode persistence and LFA press cadence are exercised without hardware.
"""
import ast
import math
import unittest
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace


REPO = Path(__file__).resolve().parents[3]
# update_params reads the optional stock-navigation keys through the two helpers.
RETIRED_LANE_MODE_KEYS = ("UseLaneLineSpeed", "UseLaneLineCurveSpeed", "ShowPathModeLane", "ShowPathColorLane", "PathOffset", "AdjustLaneOffset",
                          "LatMpcInputOffset", "LatMpcPathCost", "LatMpcMotionCost", "LatMpcAccelCost", "LatMpcJerkCost", "LatMpcSteeringRateCost")
CARROT_SERV_PARAMS_METHODS = {"update_params", "_get_bool_param", "_get_int_param"}


class UnknownKeyName(Exception):
  """Stands in for openpilot.common.params.UnknownKeyName (native build not needed)."""


class ButtonType(IntEnum):
  unknown = 0
  accelCruise = 1
  decelCruise = 2
  gapAdjustCruise = 3
  cancel = 4
  lfaButton = 5
  paddleLeft = 6
  paddleRight = 7


class FakeParams:
  def __init__(self, mode=2, enabled=True):
    self.values = {"AutoTurnControl": mode, "AutoTurnControlEnabled": enabled}
    self.writes = []

  def get_int(self, key):
    return self.values.get(key, 0)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get_float(self, key):
    return float(self.get_int(key))

  def get(self, key, encoding=None):
    return "30" if key == "AutoCurveSpeedLowerLimit" else None

  def put_bool_nonblocking(self, key, value):
    self.values[key] = value
    self.writes.append((key, value))


def read_ast(path):
  return ast.parse((REPO / path).read_text(encoding="utf-8"))


def load_real_methods(path, class_name, names):
  """Compile the unchanged target methods with narrow test-only globals."""
  source = read_ast(path)
  cls = next(node for node in source.body if isinstance(node, ast.ClassDef) and node.name == class_name)
  methods = [node for node in cls.body if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name in names]
  assert {node.name for node in methods} == set(names), (class_name, names)
  test_cls = ast.ClassDef(name="ProductionMethods", bases=[], keywords=[], body=methods, decorator_list=[])
  module = ast.fix_missing_locations(ast.Module(body=[test_cls], type_ignores=[]))
  namespace = {"math": math, "ButtonType": ButtonType, "CV": SimpleNamespace(MPH_TO_KPH=1.60934),
               "UnknownKeyName": UnknownKeyName}
  exec(compile(module, str(path), "exec"), namespace)
  return namespace["ProductionMethods"]


class LanelessAtcStandalone(unittest.TestCase):
  def test_effective_atc_off_matches_menu_zero_and_restores_saved_mode(self):
    impl = load_real_methods("selfdrive/carrot/carrot_serv.py", "CarrotServ", CARROT_SERV_PARAMS_METHODS)
    for mode in range(4):
      for enabled in (False, True):
        with self.subTest(configured=mode, enabled=enabled):
          obj = impl()
          obj.params = FakeParams(mode, enabled)
          obj.update_params()
          self.assertEqual(obj.autoTurnControl, mode if enabled else 0)
          self.assertEqual(obj.params.values["AutoTurnControl"], mode)

  def test_toggle_never_writes_saved_atc_mode(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_toggle_atc_enabled"})
    for mode in range(4):
      with self.subTest(configured=mode):
        obj = impl()
        obj.params = FakeParams(mode, True)
        obj._atc_toggle_enabled = True
        logs = []
        obj._add_log = logs.append
        obj._toggle_atc_enabled()
        self.assertFalse(obj._atc_toggle_enabled)
        self.assertEqual(obj.params.writes, [("AutoTurnControlEnabled", False)])
        self.assertEqual(obj.params.values["AutoTurnControl"], mode)
        self.assertEqual(logs[-1], "ATC OFF")
        obj._toggle_atc_enabled()
        self.assertTrue(obj._atc_toggle_enabled)
        self.assertEqual(obj.params.values["AutoTurnControl"], mode)
        self.assertEqual(obj.params.writes[-1], ("AutoTurnControlEnabled", True))
        self.assertEqual(logs[-1], "ATC ON" if mode else "ATC OFF")

  def test_mode_zero_overtake_toggle_feedback(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_toggle_atc_enabled"})
    obj = impl()
    obj.params = FakeParams(mode=0, enabled=False)
    obj.params.values["AutoOvertake"] = 1
    obj._atc_toggle_enabled = False
    logs = []
    obj._add_log = logs.append
    obj._toggle_atc_enabled()
    self.assertTrue(obj.params.get_bool("AutoTurnControlEnabled"))
    self.assertEqual(logs[-1], "ATC OFF / OVT ON")
    obj._toggle_atc_enabled()
    self.assertFalse(obj.params.get_bool("AutoTurnControlEnabled"))
    self.assertEqual(logs[-1], "ATC OFF")
    self.assertEqual(obj.params.get_int("AutoTurnControl"), 0)

  def test_lfa_press_emits_one_long_event_and_no_release_short_event(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_prepare_buttons"})
    obj = impl()
    obj.button_cnt = 0
    obj.button_prev = ButtonType.unknown
    obj.long_pressed = False
    obj._cruise_button_long_delay = 40
    obj.button_long_time = 50
    obj._cruise_speed_unit_basic = 1
    obj._cruise_speed_unit = 10
    obj._cruise_button_mode = 0
    obj.is_metric = True
    press = SimpleNamespace(type=ButtonType.lfaButton, pressed=True)
    release = SimpleNamespace(type=ButtonType.lfaButton, pressed=False)

    for _ in range(2):
      emitted = []
      for events in ([press],) + ([],) * 120 + ([release],):
        speed, event, long_press = obj._prepare_buttons(SimpleNamespace(buttonEvents=events), 80)
        self.assertEqual(speed, 80)
        if event:
          emitted.append((event, long_press))
      self.assertEqual(emitted, [(ButtonType.lfaButton, True)])

  def test_lfa_long_press_boundary_and_held_ten_seconds(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_prepare_buttons"})
    for duration in (1, 5, 20, 50, 67, 68, 69, 70, 71, 150, 300, 1000):
      with self.subTest(hold_cycles=duration):
        obj = impl()
        obj.button_cnt = 0
        obj.button_prev = ButtonType.unknown
        obj.long_pressed = False
        obj._cruise_button_long_delay = 40
        obj.button_long_time = 50
        obj._cruise_speed_unit_basic = 1
        obj._cruise_speed_unit = 10
        obj._cruise_button_mode = 0
        obj.is_metric = True

        press = SimpleNamespace(type=ButtonType.lfaButton, pressed=True)
        release = SimpleNamespace(type=ButtonType.lfaButton, pressed=False)
        events = []
        for button_events in ([press],) + ([],) * duration + ([release],):
          speed, button, long_pressed = obj._prepare_buttons(
            SimpleNamespace(buttonEvents=button_events), 80.)
          self.assertEqual(speed, 80.)
          if button:
            events.append((button, long_pressed))
        self.assertEqual(events, [(ButtonType.lfaButton, duration >= 70)])

  def test_atc_switch_repeatedly_persists_across_restart(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_toggle_atc_enabled"})
    svc_impl = load_real_methods("selfdrive/carrot/carrot_serv.py", "CarrotServ", CARROT_SERV_PARAMS_METHODS)
    for mode in range(4):
      for initially_enabled in (False, True):
        with self.subTest(mode=mode, initially_enabled=initially_enabled):
          params = FakeParams(mode, initially_enabled)
          enabled = initially_enabled
          for _ in range(10):
            svc = svc_impl()
            svc.params = params
            svc.update_params()
            self.assertEqual(svc.autoTurnControl, mode if enabled else 0)

            controller = impl()
            controller.params = params
            controller._atc_toggle_enabled = params.get_bool("AutoTurnControlEnabled")
            controller._add_log = lambda _: None
            controller._toggle_atc_enabled()
            enabled = not enabled
            self.assertEqual(params.get_bool("AutoTurnControlEnabled"), enabled)
            self.assertEqual(params.get_int("AutoTurnControl"), mode)

  def test_short_lfa_press_remains_short(self):
    impl = load_real_methods("selfdrive/car/cruise.py", "VCruiseCarrot", {"_prepare_buttons"})
    obj = impl()
    obj.button_cnt = 0
    obj.button_prev = ButtonType.unknown
    obj.long_pressed = False
    obj._cruise_button_long_delay = 40
    obj.button_long_time = 50
    obj._cruise_speed_unit_basic = 1
    obj._cruise_speed_unit = 10
    obj._cruise_button_mode = 0
    obj.is_metric = True
    obj._prepare_buttons(SimpleNamespace(buttonEvents=[
      SimpleNamespace(type=ButtonType.lfaButton, pressed=True)]), 80)
    _, event, long_press = obj._prepare_buttons(SimpleNamespace(buttonEvents=[
      SimpleNamespace(type=ButtonType.lfaButton, pressed=False)]), 80)
    self.assertEqual(event, ButtonType.lfaButton)
    self.assertFalse(long_press)

  def test_retired_lane_mode_switches_are_removed(self):
    for path in ("selfdrive/controls/lib/lateral_planner.py",
                 "selfdrive/controls/lib/lane_planner_2.py", "selfdrive/car/cruise.py"):
      with self.subTest(path=path):
        source = read_ast(path)
        retired_attributes = {"useLaneLineMode", "lanefull_mode", "useLaneLineSpeed", "useLaneLineSpeedApply"}
        self.assertFalse(any(isinstance(node, ast.Attribute) and node.attr in retired_attributes
                             for node in ast.walk(source)))
        retired_keys = RETIRED_LANE_MODE_KEYS
        self.assertFalse(any(isinstance(node, ast.Constant) and node.value in retired_keys
                             for node in ast.walk(source) if isinstance(node, ast.Constant) and isinstance(node.value, str)))

  def test_old_lane_settings_hidden_but_lane_change_safety_options_stay(self):
    # ms-xy1.0: settings live in the web catalogue and the HUD is the raylib Python one.
    import json
    names = {p["name"] for p in json.loads((REPO / "selfdrive/carrot_settings.json").read_text())["params"]}
    params = (REPO / "common/params_keys.h").read_text()
    for old_key in RETIRED_LANE_MODE_KEYS:
      self.assertNotIn(old_key, names)
      self.assertNotIn(f'"{old_key}"', params)
    for safety_key in ("LaneChangeNeedTorque", "LaneChangeBsd", "LaneLineCheck"):
      self.assertIn(safety_key, names)
    ui = (REPO / "selfdrive/ui/onroad/hud_renderer.py").read_text()
    self.assertIn('atc_enabled = ui_state.params.get_bool("AutoTurnControlEnabled")', ui)
    self.assertIn('rl.Color(169, 118, 0, 210)', ui)
    self.assertIn('rl.Color(255, 228, 158, 210)', ui)
    self.assertIn('"AutoTurnControlEnabled", {PERSISTENT, BOOL, "1"}', params)


if __name__ == "__main__":
  unittest.main()
