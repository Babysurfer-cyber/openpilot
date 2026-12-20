from types import SimpleNamespace as NS
import unittest

from opendbc.car.hyundai.hyundaicanfd import cluster_lane_display_value, read_atc_lane_blink


class HudMessages(dict):
  def __init__(self):
    super().__init__(uiDebug=NS(atcLaneDirection=1, atcIconVisible=False))
    self.seen = {"uiDebug": True}
    self.valid = {"uiDebug": True}
    self.recv_time = {"uiDebug": 4.0}


class TestAtcClusterBlink(unittest.TestCase):
  def setUp(self):
    self.sm = HudMessages()
    self.cc = NS(enabled=True)
    self.cs = NS(out=NS(blinkerLever=0), MD_valid=True, MD=NS(meta=NS(clusterLaneIntentDirection=0)))

  def value(self, frame=0, now=4.01):
    self.cs.atc_lane_blink = read_atc_lane_blink(self.sm, now)
    self.cc.enabled = False
    disabled = cluster_lane_display_value(self.cc, self.cs, frame)
    self.cc.enabled = True
    enabled = cluster_lane_display_value(self.cc, self.cs, frame)
    self.assertEqual(disabled, enabled)
    return enabled

  def test_hud_phase_before_and_during_lane_change(self):
    for direction in (1, 2):
      self.sm["uiDebug"].atcLaneDirection = direction
      for intent in (0, direction):
        self.cs.MD.meta.clusterLaneIntentDirection = intent
        for visible in (False, True):
          self.sm["uiDebug"].atcIconVisible = visible
          for frame in (0, 34, 35, 69):
            self.assertEqual(self.value(frame), direction if visible else 0)

  def test_stale_invalid_and_steady(self):
    self.sm["uiDebug"].atcIconVisible = True
    self.assertEqual(self.value(), 1)
    self.assertEqual(self.value(now=4.21), 0)
    self.assertEqual(self.value(now=3.9), 0)
    for flag in (self.sm.seen, self.sm.valid):
      flag["uiDebug"] = False
      self.assertEqual(self.value(), 0)
      flag["uiDebug"] = True
    for turn in (0, 3, 7, 8):
      self.sm["uiDebug"].atcLaneDirection = turn
      self.assertEqual(self.value(), 0)

  def test_disabled_and_opposite_request(self):
    self.sm["uiDebug"].atcIconVisible = True
    self.assertEqual(self.value(), 1)
    self.cs.MD.meta.clusterLaneIntentDirection = 2
    self.assertEqual(self.value(0), 0)
    self.assertEqual(self.value(35), 2)
    self.cs.MD.meta.clusterLaneIntentDirection = 0
    self.cs.out.blinkerLever = 1
    self.cs.blinker_stalks = {"RIGHT_BLINKER_TAP": True}
    self.assertEqual(self.value(0), 0)
    self.assertEqual(self.value(35), 2)
    self.cs.blinker_stalks["LEFT_BLINKER_TAP"] = True
    self.assertEqual(self.value(), 0)

  def test_grey_idle_and_single_side_pulse(self):
    self.sm["uiDebug"].atcLaneDirection = 0
    for frame in range(140):
      self.assertEqual(self.value(frame), 0)
    for direction, side in ((1, "LEFT"), (2, "RIGHT")):
      for lever, suffix in ((0, ""), (1, "_TAP"), (2, "")):
        self.cs.out.blinkerLever = lever
        self.cs.blinker_stalks = {side + "_BLINKER" + suffix: bool(lever)}
        self.cs.MD.meta.clusterLaneIntentDirection = 0 if lever else direction
        for frame in range(140):
          self.assertEqual(self.value(frame), 0 if frame % 70 < 35 else direction)
