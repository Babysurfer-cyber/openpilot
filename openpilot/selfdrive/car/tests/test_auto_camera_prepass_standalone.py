"""Dependency-free regression of production Auto Mode methods; not a vehicle integration test."""
import ast
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import TYPE_CHECKING

if TYPE_CHECKING or __package__:
  from openpilot.selfdrive.car.tests.test_laneless_atc_standalone import ButtonType, load_real_methods
else:
  from test_laneless_atc_standalone import ButtonType, load_real_methods

ROOT = Path(__file__).resolve().parents[3]
CRUISE = "selfdrive/car/cruise.py"
CARSTATE = "../opendbc_repo/opendbc/car/hyundai/carstate.py"  # ms-xy1.0: opendbc_repo sits beside the openpilot package


def cruise_constants(prefix="AUTO_CAMERA_"):
  """The production module-level constants of the camera hold, read from cruise.py."""
  tree = ast.parse((ROOT / CRUISE).read_text(encoding="utf-8"))
  constants = {}
  for node in tree.body:
    if (isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)
        and node.targets[0].id.startswith(prefix)):
      constants[node.targets[0].id] = ast.literal_eval(node.value)
  return constants


CONST = cruise_constants()
FRAMES = CONST["AUTO_CAMERA_RELEASE_FRAMES"]


class CloudlogRecorder:
  def __init__(self):
    self.events = []

  def event(self, name, **fields):
    self.events.append((name, fields))


def helper(speed_limit=100., *, hda_limit=70., hda_distance=10.):
  cls = load_real_methods(CRUISE, "VCruiseCarrot", {
    "_reset_auto_mode_session", "_auto_road_limit", "_update_auto_mode_target", "_auto_pure_source", "_auto_on_ramp",
    "_hda_camera_decel_complete", "_auto_camera_log", "_update_auto_camera_hold_reason",
  })
  cloudlog = CloudlogRecorder()
  cls._update_auto_mode_target.__globals__.update(
    GearShifter=SimpleNamespace(drive="drive"),
    np=SimpleNamespace(clip=lambda v, lo, hi: min(hi, max(lo, v))),
    CV=SimpleNamespace(MS_TO_KPH=3.6),
    cloudlog=cloudlog,
    **CONST,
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
  h.cloudlog = cloudlog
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


def settle(h, cs, speed, frames=FRAMES, **kw):
  """Run `frames` updates from `speed`, feeding each result back like the real set speed."""
  for _ in range(frames):
    speed = update(h, cs, speed, **kw)
  return speed


class AutoCameraPrepass(unittest.TestCase):
  def test_dwell_and_once(self):
    for link, start, limit, expected in ((1, 100., 70., 85.), (0, 80., 50., 65.),
                                         (2, 80., 50., 65.)):
      with self.subTest(link=link):
        # The release follows the live HDA final-target plateau and the
        # car's speed, held for the dwell; the camera distance is not used.
        h = helper(limit, hda_limit=limit, hda_distance=1.)
        h.auto_source_high = start >= 90
        cs = state(navLinkClass=link, navSpeedLimit=limit, speedLimit=limit,
                   navCameraDistance=0., speedLimitDistance=1., vEgo=limit / 3.6)
        self.assertEqual(settle(h, cs, start, FRAMES - 1), start)
        self.assertFalse(h.auto_camera_prepass_done)
        self.assertEqual(update(h, cs, start), expected)
        self.assertTrue(h.camera_pending)
        self.assertTrue(h.auto_camera_prepass_done)
        for distance in (1., 400., 0., 30.):
          cs.navCameraDistance = cs.speedLimitDistance = distance
          self.assertEqual(settle(h, cs, expected, 50), expected)
        cs.mapSource, cs.navCameraDistance = 1, 0.
        self.assertEqual(update(h, cs, expected), expected)
        self.assertEqual(len(h.prompts), 1)
        released = [f for name, f in h.cloudlog.events if f.get("released")]
        self.assertEqual(len(released), 1)
        self.assertEqual(released[0]["v_cruise_before_kph"], start)
        self.assertEqual(released[0]["v_cruise_after_kph"], expected)
        self.assertEqual(released[0]["limit_4a3"], limit)
        self.assertEqual(released[0]["hda_target_kph"], limit)

  def test_invalid_inputs_fail_closed(self):
    for field, value in (("canValid", False), ("navDataValid", False),
                         ("vEgo", 70.01 / 3.6), ("vEgo", 0.), ("vEgo", float("nan")),
                         ("navSpeedLimit", 0.), ("navSpeedLimit", 200.),
                         ("navSectionValid", False), ("navSectionActive", True),
                         ("gasPressed", True), ("brakePressed", True), ("regenBraking", True)):
      with self.subTest(field=field, value=value):
        h, cs = helper(), state(**{field: value})
        # An active section applies its limit through the existing section path instead.
        self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100. if field != "navSectionActive" else 85.)
        self.assertFalse(h.auto_camera_prepass_done)

  def test_4be_and_distance_are_not_release_inputs(self):
    for field, value in (("navCameraDistance", 0.), ("navCameraDistance", -1.),
                         ("navCameraDistance", float("nan")), ("navCameraDistance", float("inf")),
                         ("speedLimitDistance", 0.), ("speedLimitDataValid", False),
                         ("speedLimit", 50.), ("speedLimit", 0.)):
      with self.subTest(field=field, value=value):
        h, cs = helper(), state(**{field: value})
        self.assertEqual(settle(h, cs, 100.), 85.)
        self.assertTrue(h.auto_camera_prepass_done)

  def test_camera_without_live_hda_completion_fails_closed(self):
    # (HDA limit, HDA distance, HDA desiredSpeed) from a fresh HDA carrotMan.
    for snapshot in (None, (80., 10., 80), (70., 10., 71), (70., 10., 69),
                     (20., 10., 20), (70., 10., float("nan")), (float("nan"), 10., 70)):
      with self.subTest(snapshot=snapshot):
        h, cs = helper(), state()
        h._hda_camera_snapshot = snapshot
        self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100.)
        self.assertFalse(h.auto_camera_prepass_done)

    h, cs = helper(), state()
    h.CP.openpilotLongitudinalControl = False
    self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100.)
    self.assertFalse(h.auto_camera_prepass_done)

    h = helper()
    control = SimpleNamespace(enabled=True, longActive=False)
    for _ in range(3 * FRAMES):
      self.assertEqual(h._update_auto_mode_target(
        cs, control, 100., physical_speed_button=False,
        manual_speed_change=False, restore_speed=None), 100.)
    self.assertFalse(h.auto_camera_prepass_done)
    self.assertEqual(h.auto_camera_hold_reason, CONST["AUTO_CAMERA_HOLD_LONG"])

  def test_lower_hda_camera_limit_uses_its_own_final_target(self):
    # HDA on a lower 4BE camera (60) inside the 4A3 70 announcement.
    h, cs = helper(), state(speedLimit=60., vEgo=65. / 3.6)
    h._hda_camera_snapshot = (60., 40., 60)
    # 65 km/h is below the 4A3 camera's 70 but not HDA's final 60 target.
    self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100.)
    self.assertEqual(h.auto_camera_hold_reason, CONST["AUTO_CAMERA_HOLD_TARGET"])
    cs.vEgo = 59.9 / 3.6
    self.assertEqual(settle(h, cs, 100.), 85.)

  def test_dwell_restarts_on_any_interruption(self):
    for field, value in (("vEgo", 72. / 3.6), ("navDataValid", False), ("canValid", False),
                         ("gasPressed", True), ("snapshot", None), ("navSpeedLimit", 0.)):
      with self.subTest(field=field):
        h, cs = helper(), state()
        self.assertEqual(settle(h, cs, 100., FRAMES - 1), 100.)
        saved = h._hda_camera_snapshot
        if field == "snapshot":
          h._hda_camera_snapshot = value
        else:
          original = getattr(cs, field)
          setattr(cs, field, value)
        self.assertEqual(update(h, cs, 100.), 100.)
        if field == "snapshot":
          h._hda_camera_snapshot = saved
        else:
          setattr(cs, field, original)
        self.assertEqual(settle(h, cs, 100., FRAMES - 1), 100.)
        self.assertFalse(h.auto_camera_prepass_done)
        self.assertEqual(update(h, cs, 100.), 85.)

  def test_oscillating_speed_releases_once(self):
    h, cs = helper(), state()
    speed = 100.
    for cycle in range(20):
      cs.vEgo = (65. if cycle % 2 else 75.) / 3.6
      speed = settle(h, cs, speed, FRAMES - 5)
    self.assertEqual(speed, 100.)
    self.assertFalse(h.auto_camera_prepass_done)
    cs.vEgo = 65. / 3.6
    speed = settle(h, cs, speed)
    self.assertEqual(speed, 85.)
    for cycle in range(20):
      cs.vEgo = (65. if cycle % 2 else 75.) / 3.6
      speed = settle(h, cs, speed, FRAMES + 7)
    self.assertEqual(speed, 85.)
    self.assertEqual(len(h.prompts), 1)

  def test_hold_reason_logged_on_change_only(self):
    h, cs = helper(), state(vEgo=80. / 3.6)
    settle(h, cs, 100., 100)
    cs.navDataValid = False
    settle(h, cs, 100., 100)
    cs.navDataValid = True
    settle(h, cs, 100., 100)
    reasons = [f["reason"] for _, f in h.cloudlog.events if "reason" in f]
    self.assertEqual(reasons, [CONST["AUTO_CAMERA_HOLD_TARGET"], CONST["AUTO_CAMERA_HOLD_4A3"],
                               CONST["AUTO_CAMERA_HOLD_TARGET"]])

  def test_temporary_4a3_loss_or_zero_keeps_done_camera(self):
    h, cs = helper(), state()
    self.assertEqual(settle(h, cs, 100.), 85.)
    for field, value in (("navDataValid", False), ("canValid", False), ("navSpeedLimit", 0.)):
      with self.subTest(field=field):
        original = getattr(cs, field)
        setattr(cs, field, value)
        self.assertEqual(settle(h, cs, 85., 3 * FRAMES), 85.)
        setattr(cs, field, original)
        self.assertTrue(h.auto_camera_prepass_done)
        self.assertTrue(h.auto_camera_seen)
        self.assertEqual(settle(h, cs, 85., 3 * FRAMES), 85.)
    self.assertEqual(len(h.prompts), 1)

  def test_clear_zero_and_new_camera(self):
    h, cs = helper(), state()
    self.assertEqual(settle(h, cs, 100.), 85.)
    cs.mapSource, cs.navCameraDistance = 1, 0.
    cs.navSpeedLimit = cs.speedLimit = 0.
    self.assertEqual(update(h, cs, 85.), 85.)
    self.assertEqual(h.memorized_nav_limit, 0.)
    self.assertFalse(h.auto_camera_seen)
    cs.mapSource, cs.navCameraDistance = 2, 0.
    cs.navSpeedLimit = cs.speedLimit = 50.
    cs.speedLimitDistance, cs.vEgo = 1., 50. / 3.6
    h._hda_camera_snapshot = (50., 1., 50)
    self.assertEqual(settle(h, cs, 85.), 70.)
    self.assertEqual(len(h.prompts), 2)

  def test_no_acceleration_before_clear_or_on_same_limit_clear(self):
    h, cs = helper(), state()
    self.assertEqual(settle(h, cs, 60.), 60.)
    self.assertTrue(h.auto_camera_prepass_done)
    cs.mapSource, cs.navCameraDistance = 1, 0.
    self.assertEqual(update(h, cs, 60.), 60.)
    self.assertEqual(h.prompts, [])

  def test_active_section_and_exit_preserve_old_behavior(self):
    h, cs = helper(), state(navSectionActive=True, navSpeedLimit=80., speedLimit=50.)
    self.assertEqual(settle(h, cs, 110.), 95.)
    self.assertFalse(h.auto_camera_prepass_done)
    cs.navSectionActive, cs.navSpeedLimit = False, 60.
    self.assertEqual(settle(h, cs, 95., 3 * FRAMES), 95.)
    self.assertFalse(h.auto_camera_prepass_done)

  def test_manual_and_carrot_cruise_exclusions(self):
    h, cs = helper(), state()
    self.assertEqual(update(h, cs, 100., physical_speed_button=True,
                            manual_speed_change=True), 100.)
    self.assertTrue(h.auto_camera_override)
    self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100.)
    self.assertFalse(h.auto_camera_prepass_done)
    self.assertEqual(h.auto_camera_hold_reason, CONST["AUTO_CAMERA_HOLD_DRIVER"])
    h = helper()
    h.carrot_cruise_active = True
    self.assertEqual(settle(h, cs, 100., 3 * FRAMES), 100.)
    self.assertFalse(h.auto_camera_prepass_done)
    self.assertEqual(h.auto_camera_hold_reason, CONST["AUTO_CAMERA_HOLD_CARROT"])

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
