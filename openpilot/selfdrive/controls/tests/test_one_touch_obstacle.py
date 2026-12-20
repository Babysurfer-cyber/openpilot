from types import SimpleNamespace as NS
import unittest

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState


class TestOneTouchObstacle(unittest.TestCase):
  def test_display_does_not_change_blinker_hold(self):
    dh = NS(maneuver_type="none", lane_change_state=LaneChangeState.preLaneChange, one_touch_triggered=True, one_touch_completed=False,
            bsd_stalk_cancelled=False, stalk_max_level=1, stalk_direction=1, lane_change_delay=0,
            laneChangeNeedTorque=0, next_lane_change=False, laneChangeBsd=1, laneLineCheck=1)
    car = NS(blinkerLever=0, vEgo=20, steeringTorque=0, steeringPressed=False)
    side = NS(lane_available=True, lane_change_available_geom=True, bsd_hold_counter=0, bsd_detected_now=False,
              side_object_detected=True, object_detected_count=2, lane_line_info_mod=5)

    def check(driver=True, denied=True):
      dh.lane_change_blocked = 0
      DesireHelper._update_lane_change_blocked(dh, car, side, driver, dh.stalk_direction, bsd_start_denied=denied)
      return dh.one_touch_obstacle_direction, dh.lane_change_blocked

    self.assertEqual(check(), (0, 0))  # lead alone
    side.bsd_hold_counter = 12
    side.bsd_detected_now = True
    for direction in (1, 2):
      dh.stalk_direction = direction
      self.assertEqual(check(), (direction, 1))
      self.assertEqual(check(denied=False), (0, 1))
      self.assertEqual(check(driver=False), (0, 0))
      dh.maneuver_type = "turn"
      self.assertEqual(check(), (0, 1))
      dh.maneuver_type = "none"
      for obj, key, value in ((dh, "laneChangeNeedTorque", 1), (dh, "lane_change_delay", 0.2),
                              (dh, "one_touch_completed", True), (dh, "bsd_stalk_cancelled", True),
                              (dh, "one_touch_triggered", False), (car, "blinkerLever", 2)):
        with self.subTest(direction=direction, key=key):
          old = getattr(obj, key)
          setattr(obj, key, value)
          self.assertEqual(check(), (0, 0))
          setattr(obj, key, old)
    side.bsd_detected_now = False
    self.assertEqual(check(), (0, 1))
    side.bsd_detected_now = True
    side.lane_change_available_geom = False
    self.assertEqual(check(), (0, 1))
    dh.lane_change_state = LaneChangeState.laneChangeStarting
    self.assertEqual(check(), (0, 0))
