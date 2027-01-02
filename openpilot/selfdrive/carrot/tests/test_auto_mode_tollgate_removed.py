"""Standalone regression tests for removing mode-5 tollgate speed changes.

Extract the real Auto Mode method with ast so these tests don't import the
vehicle hardware/CAN dependencies required by the complete cruise module.
"""
import ast
import math
from pathlib import Path
from types import MethodType, SimpleNamespace as NS
import unittest


CRUISE_PATH = Path(__file__).resolve().parents[2] / "car" / "cruise.py"


HELPER_METHODS = ("_update_auto_mode_target", "_hda_camera_decel_complete",
                  "_auto_camera_log", "_update_auto_camera_hold_reason", "_auto_pure_source",
                  "_auto_on_ramp")


class CloudlogRecorder:
  def __init__(self):
    self.events = []

  def event(self, name, **fields):
    self.events.append((name, fields))


def load_auto_mode_methods():
  source = CRUISE_PATH.read_text(encoding="utf-8")
  module = ast.parse(source, str(CRUISE_PATH))
  cls = next(item for item in module.body
             if isinstance(item, ast.ClassDef) and item.name == "VCruiseCarrot")
  methods = [item for item in cls.body
             if isinstance(item, ast.FunctionDef) and item.name in HELPER_METHODS]
  # Module-level camera hold constants (release dwell and hold reasons) used by the methods.
  constants = {node.targets[0].id: ast.literal_eval(node.value) for node in module.body
               if isinstance(node, ast.Assign) and len(node.targets) == 1
               and isinstance(node.targets[0], ast.Name) and node.targets[0].id.startswith("AUTO_CAMERA_")}
  cloudlog = CloudlogRecorder()
  namespace = {}
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(CRUISE_PATH), "exec"),
       {"math": math, "ButtonType": NS(cancel="cancel"), "GearShifter": NS(drive=3),
        "CV": NS(MS_TO_KPH=3.6), "cloudlog": cloudlog, **constants}, namespace)
  return {name: namespace[name] for name in HELPER_METHODS}, constants, cloudlog


class TestAutoModeTollgateRemoved(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    methods, cls.constants, cls.cloudlog = load_auto_mode_methods()
    cls.target = staticmethod(methods["_update_auto_mode_target"])
    cls.helper_methods = {name: f for name, f in methods.items() if name != "_update_auto_mode_target"}

  def setUp(self):
    self.logs = []
    self.prompts = []
    self.cloudlog.events.clear()
    self.helper = NS(
      button_prev="none", button_cnt=0, _cruise_cancel_state=False,
      _activate_cruise=0, _auto_mode_active_last=True, enabled_last=True,
      auto_engage_timer=0, auto_can_resume=False, auto_camera_override=False,
      auto_camera_seen=False, auto_camera_section_seen=False,
      auto_source_high=True, auto_baseline_pending=False,
      auto_prev_limit=100., auto_mode_needs_sync=False, auto_sync_speed=None,
      auto_speed_offset=10., camera_pending=False, memorized_nav_limit=100.,
      nav_limit_timer=0, carrot_cruise_active=False,
      can_cruise_recovery=NS(status="idle"),
      _auto_road_limit=lambda value: float(value) if 30 <= value <= 160 else 0.,
      _add_log=lambda msg: self.logs.append(msg),
      _auto_mode_prompt=lambda msg: self.prompts.append(msg),
    )
    for name, method in self.helper_methods.items():
      setattr(self.helper, name, MethodType(method, self.helper))
    self.car = NS(
      gearShifter=3, cruiseState=NS(available=True),
      brakePressed=False, regenBraking=False, canValid=True,
      navDataValid=True, buttonEvents=[], gasPressed=False,
      navTollExist=0, navLinkClass=1,
      mapSource=0, navSpeedLimit=100., speedLimit=40.,
      speedLimitDataValid=True, navSectionValid=False, navSectionActive=False, vEgo=110 / 3.6,
    )
    self.control = NS(enabled=True)

  def run_mode(self, speed=110., *, manual=False, physical=False):
    return self.target(self.helper, self.car, self.control, speed, physical_speed_button=physical,
                       manual_speed_change=manual, restore_speed=None)

  def test_tollgate_enter_dwell_exit_no_deceleration_or_restore(self):
    for toll in (0, 1, 1, 0, 1, 0):
      with self.subTest(toll=toll):
        self.car.navTollExist = toll
        self.assertEqual(self.run_mode(110.), 110.)
    self.assertFalse(self.prompts)
    self.assertFalse(any("Tollgate" in line or "톨게이트" in line for line in self.logs))

  def test_tollgate_does_not_override_manual_setpoint(self):
    self.car.navTollExist = 1
    self.assertEqual(self.run_mode(105., manual=True), 105.)
    self.assertEqual(self.run_mode(105.), 105.)
    self.car.navTollExist = 0
    self.assertEqual(self.run_mode(105.), 105.)

  def test_toll_signal_does_not_switch_mainline_4a3_to_4be(self):
    self.car.navTollExist = 1
    self.car.navSpeedLimit = 100.  # mainline 4A3
    self.car.speedLimit = 40.  # lower 4BE value must not become a toll cap
    self.assertEqual(self.run_mode(110.), 110.)

  def test_actual_road_limit_change_still_updates_auto_mode(self):
    self.car.navTollExist = 1
    self.car.navSpeedLimit = 80.
    self.assertEqual(self.run_mode(110.), 95.)
    self.assertEqual(len(self.prompts), 1)
    self.car.navTollExist = 0
    self.assertEqual(self.run_mode(95.), 95.)
    self.assertEqual(len(self.prompts), 1)

  def test_camera_hold_remains_active_at_tollgate(self):
    self.car.navTollExist = 1
    self.car.mapSource = 2
    self.car.navSpeedLimit = 60.
    self.assertEqual(self.run_mode(110.), 110.)
    self.assertTrue(self.helper.camera_pending)
    self.assertFalse(self.prompts)
    # The toll flag is not a section status: an unknown section state keeps the hold closed.
    self.assertEqual(self.helper.auto_camera_hold_reason, self.constants["AUTO_CAMERA_HOLD_SECTION"])

  def test_no_tollgate_speed_state_is_reintroduced(self):
    code = CRUISE_PATH.read_text(encoding="utf-8")
    for removed in ("Tollgate IN:", "Tollgate OUT:", "self.tollgate_speed_changed",
                    "self.v_cruise_before_tollgate", "self.expected_tollgate_speed"):
      self.assertNotIn(removed, code)


if __name__ == "__main__":
  unittest.main()
