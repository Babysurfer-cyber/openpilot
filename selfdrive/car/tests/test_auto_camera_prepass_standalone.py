"""Dependency-free regression of production Auto Mode methods; not a vehicle integration test."""
import ast
import unittest
from pathlib import Path
from types import SimpleNamespace

if __package__:
  from openpilot.selfdrive.car.tests.test_laneless_atc_standalone import ButtonType, load_real_methods
else:
  from test_laneless_atc_standalone import ButtonType, load_real_methods

ROOT = Path(__file__).resolve().parents[3]
CRUISE = "selfdrive/car/cruise.py"
CARSTATE = "opendbc_repo/opendbc/car/hyundai/carstate.py"


def helper(speed_limit=100., *, hda_limit=70., hda_distance=10.):
  cls = load_real_methods(CRUISE, "VCruiseCarrot", {
    "_reset_auto_mode_session", "_auto_road_limit", "_update_auto_mode_target",
    "_hda_camera_decel_complete",
  })
  cls._update_auto_mode_target.__globals__.update(
    GearShifter=SimpleNamespace(drive="drive"),
    np=SimpleNamespace(clip=lambda v, lo, hi: min(hi, max(lo, v))),
    CV=SimpleNamespace(MS_TO_KPH=3.6),
  )
  h = cls()
  h._reset_auto_mode_session()
  h.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  h._hda_camera_snapshot = (hda_limit, hda_distance, int(hda_limit))
  h.autoNaviSpeedSafetyFactor = 1.0
  h.autoNaviSpeedCtrlEnd = 5.0
  h._auto_mode_active_last = True
  h.enabled_last = True
  h.auto_mode_needs_sync = False
  h.auto_prev_limit = speed_limit
  h.auto_speed_offset = 10.
  h.auto_source_high = True
  h.button_prev = ButtonType.unknown
  h.button_cnt = 0
  h._cruise_cancel_state = False
  h._activate_cruise = 0
  h.carrot_cruise_active = False
  h.can_cruise_recovery = SimpleNamespace(status="idle")
  h.logs, h.prompts = [], []
  h._add_log = h.logs.append
  h._auto_mode_prompt = h.prompts.append
  return h


def state(**kw):
  values = dict(canValid=True, navDataValid=True, speedLimitDataValid=True,
                gearShifter="drive", cruiseState=SimpleNamespace(available=True),
                brakePressed=False, regenBraking=False, buttonEvents=[],
                gasPressed=False, mapSource=2, navSectionValid=True,
                navSectionActive=False, navLinkClass=1, navSpeedLimit=70.,
                speedLimit=70., navCameraDistance=10., speedLimitDistance=10., vEgo=70. / 3.6)
  values.update(kw)
  return SimpleNamespace(**values)


def update(h, cs, speed, **kw):
  args = dict(physical_speed_button=False, manual_speed_change=False,
              restore_speed=None)
  args.update(kw)
  return h._update_auto_mode_target(cs, SimpleNamespace(enabled=True, longActive=True), speed, **args)


class AutoCameraPrepass(unittest.TestCase):
  def test_boundary_and_once(self):
    for link, start, limit, expected in ((1, 100., 70., 85.), (0, 80., 50., 65.),
                                         (2, 80., 50., 65.)):
      with self.subTest(link=link):
        # Prepass follows the live HDA final-speed plateau, not a fixed
        # ten-metre proximity threshold. Both sensors must report it.
        boundary = limit / 3.6 * 5.0
        h = helper(limit, hda_limit=limit, hda_distance=boundary + .01)
        h.auto_source_high = start >= 90
        cs = state(navLinkClass=link, navSpeedLimit=limit, speedLimit=limit,
                   navCameraDistance=boundary + .01, speedLimitDistance=boundary + .01,
                   vEgo=limit / 3.6)
        self.assertEqual(update(h, cs, start), start)
        cs.navCameraDistance = cs.speedLimitDistance = boundary
        h._hda_camera_snapshot = (limit, boundary, int(limit))
        self.assertEqual(update(h, cs, start), expected)
        self.assertTrue(h.camera_pending)
        self.assertTrue(h.auto_camera_prepass_done)
        for _ in range(50):
          cs.navCameraDistance = cs.speedLimitDistance = 1.
          h._hda_camera_snapshot = (limit, 1., int(limit))
          self.assertEqual(update(h, cs, expected), expected)
        cs.mapSource, cs.navCameraDistance = 1, 0.
        self.assertEqual(update(h, cs, expected), expected)
        self.assertEqual(len(h.prompts), 1)

  def test_invalid_inputs_fail_closed(self):
    for field, value in (("canValid", False), ("navDataValid", False),
                         ("navCameraDistance", 0.), ("navCameraDistance", -1.),
                         ("vEgo", 70.01 / 3.6), ("navCameraDistance", float("nan")),
                         ("navCameraDistance", float("inf")), ("navSpeedLimit", 0.),
                         ("navSectionValid", False), ("gasPressed", True),
                         ("brakePressed", True), ("regenBraking", True)):
      with self.subTest(field=field, value=value):
        h, cs = helper(), state(**{field: value})
        self.assertEqual(update(h, cs, 100.), 100.)
        self.assertFalse(h.auto_camera_prepass_done)

  def test_camera_proximity_without_live_hda_completion_fails_closed(self):
    for snapshot in (None, (60., 10., 60), (70., 10., 71),
                     (70., 30., 70), (70., float("nan"), 70)):
      with self.subTest(snapshot=snapshot):
        h, cs = helper(), state()
        h._hda_camera_snapshot = snapshot
        self.assertEqual(update(h, cs, 100.), 100.)
        self.assertFalse(h.auto_camera_prepass_done)

    h, cs = helper(), state()
    h.CP.openpilotLongitudinalControl = False
    self.assertEqual(update(h, cs, 100.), 100.)
    self.assertFalse(h.auto_camera_prepass_done)

    h = helper()
    control = SimpleNamespace(enabled=True, longActive=False)
    self.assertEqual(h._update_auto_mode_target(
      cs, control, 100., physical_speed_button=False,
      manual_speed_change=False, restore_speed=None), 100.)
    self.assertFalse(h.auto_camera_prepass_done)

  def test_clear_zero_and_new_camera(self):
    h, cs = helper(), state()
    self.assertEqual(update(h, cs, 100.), 85.)
    cs.mapSource, cs.navCameraDistance = 1, 0.
    cs.navSpeedLimit = cs.speedLimit = 0.
    self.assertEqual(update(h, cs, 85.), 85.)
    self.assertEqual(h.memorized_nav_limit, 0.)
    self.assertFalse(h.auto_camera_seen)
    cs.mapSource, cs.navCameraDistance = 2, 9.
    cs.navSpeedLimit = cs.speedLimit = 50.
    cs.speedLimitDistance, cs.vEgo = 9., 50. / 3.6
    h._hda_camera_snapshot = (50., 9., 50)
    self.assertEqual(update(h, cs, 85.), 70.)
    self.assertEqual(len(h.prompts), 2)

  def test_no_acceleration_before_clear_or_on_same_limit_clear(self):
    h, cs = helper(), state()
    self.assertEqual(update(h, cs, 60.), 60.)
    cs.mapSource, cs.navCameraDistance = 1, 0.
    self.assertEqual(update(h, cs, 60.), 60.)
    self.assertEqual(h.prompts, [])

  def test_active_section_and_exit_preserve_old_behavior(self):
    h, cs = helper(), state(navSectionActive=True, navSpeedLimit=80., speedLimit=50.)
    self.assertEqual(update(h, cs, 110.), 95.)
    self.assertFalse(h.auto_camera_prepass_done)
    cs.navSectionActive, cs.navSpeedLimit = False, 60.
    self.assertEqual(update(h, cs, 95.), 95.)
    self.assertFalse(h.auto_camera_prepass_done)

  def test_manual_and_carrot_cruise_exclusions(self):
    h, cs = helper(), state()
    self.assertEqual(update(h, cs, 100., physical_speed_button=True,
                            manual_speed_change=True), 100.)
    self.assertTrue(h.auto_camera_override)
    self.assertFalse(h.auto_camera_prepass_done)
    h = helper()
    h.carrot_cruise_active = True
    self.assertEqual(update(h, cs, 100.), 100.)
    self.assertFalse(h.auto_camera_prepass_done)

  def test_distance_source_validation(self):
    cls = load_real_methods(CARSTATE, "CarState", {"_matched_vehicle_navi_camera_distance"})
    cls._matched_vehicle_navi_camera_distance.__globals__["VEHICLE_NAVI_MAX_EVENT_DISTANCE"] = 2500.
    cases = [(True, 2, 70, 70, 10, 10), (True, 2, 70, 60, 10, 0),
             (False, 2, 70, 70, 10, 0), (True, 1, 70, 70, 10, 0),
             (True, 2, 70, 70, 0, 0), (True, 2, 70, 70, -1, 0),
             (True, 2, 70, 70, float("nan"), 0)]
    for valid, source, pure, limit, dist, expected in cases:
      with self.subTest(valid=valid, source=source, pure=pure, limit=limit, dist=dist):
        cs = state(navDataValid=valid, mapSource=source, navSpeedLimit=pure)
        self.assertEqual(cls._matched_vehicle_navi_camera_distance(cs, limit, dist), expected)

  def test_blinker_no_longer_selects_mixed_limit(self):
    tree = ast.parse((ROOT / CARSTATE).read_text(encoding="utf-8"))
    self.assertFalse(any(isinstance(n, ast.Attribute) and n.attr == "right_blinker_timer"
                         for n in ast.walk(tree)))
    gates = [n.test for n in ast.walk(tree) if isinstance(n, ast.If)
             and "cam_limit > 0 and" in ast.unparse(n.test)
             and "is_ic_jc" in ast.unparse(n.test)]
    self.assertEqual(len(gates), 1)
    expr = compile(ast.Expression(gates[0]), CARSTATE, "eval")
    for blink in (False, True):
      for distance, toll, pure, ic, expected in ((0, 0, 100, False, False),
          (10, 0, 100, False, True), (0, 1, 100, False, True),
          (0, 0, 0, False, True), (0, 0, 100, True, True)):
        with self.subTest(blink=blink, distance=distance, toll=toll, pure=pure, ic=ic):
          env = dict(cam_limit=60, cam_dist=distance, nav_toll_exist=toll,
                     ret=SimpleNamespace(speedLimit=pure, rightBlinker=blink),
                     is_ic_jc=ic)
          self.assertEqual(eval(expr, {"__builtins__": {}}, env), expected)


if __name__ == "__main__":
  unittest.main()
