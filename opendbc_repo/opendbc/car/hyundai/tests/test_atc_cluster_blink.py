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
    return cluster_lane_display_value(self.cc, self.cs, frame)

  def test_hud_phase_before_and_during_lane_change(self):
    for direction in (1, 2):
      self.sm["uiDebug"].atcLaneDirection = direction
      for intent in (0, direction):
        self.cs.MD.meta.clusterLaneIntentDirection = intent
        for visible in (False, True):
          self.sm["uiDebug"].atcIconVisible = visible
          for frame in (0, 34, 35, 69):
            self.assertEqual(self.value(frame), 3 if visible else 3 & ~direction)

  def test_stale_invalid_and_steady(self):
    self.assertEqual(self.value(), 2)
    self.assertEqual(self.value(now=4.21), 3)
    self.assertEqual(self.value(now=3.9), 3)
    for flag in (self.sm.seen, self.sm.valid):
      flag["uiDebug"] = False
      self.assertEqual(self.value(), 3)
      flag["uiDebug"] = True
    for turn in (0, 3, 7, 8):
      self.sm["uiDebug"].atcLaneDirection = turn
      self.assertEqual(self.value(), 3)

  def test_disabled_and_opposite_request(self):
    self.cc.enabled = False
    self.assertEqual(self.value(), 0)
    self.cc.enabled = True
    self.cs.MD.meta.clusterLaneIntentDirection = 2
    self.assertEqual(self.value(0), 1)
    self.assertEqual(self.value(35), 3)
    self.cs.MD.meta.clusterLaneIntentDirection = 0
    self.cs.out.blinkerLever = 1
    self.cs.blinker_stalks = {"RIGHT_BLINKER_TAP": True}
    self.assertEqual(self.value(0), 1)
    self.cs.blinker_stalks["LEFT_BLINKER_TAP"] = True
    self.assertEqual(self.value(), 3)
