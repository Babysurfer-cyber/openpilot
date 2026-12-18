from types import SimpleNamespace as NS
import unittest

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState


class TestOneTouchObstacle(unittest.TestCase):
  def test_display_does_not_change_blinker_hold(self):
    dh = NS(lane_change_state=LaneChangeState.preLaneChange, one_touch_triggered=True, one_touch_completed=False,
            bsd_stalk_cancelled=False, stalk_max_level=1, stalk_direction=1, lane_change_delay=0,
            laneChangeNeedTorque=0, next_lane_change=False, laneChangeBsd=1, laneLineCheck=1)
    car = NS(blinkerLever=0, vEgo=20, steeringTorque=0, steeringPressed=False)
    side = NS(lane_available=True, lane_change_available_geom=True, bsd_hold_counter=0, bsd_detected_now=False,
              side_object_detected=True, object_detected_count=2, lane_line_info_mod=5)

    def check(driver=True, fresh=True, radar=True):
      dh.lane_change_blocked = 0
      DesireHelper._update_lane_change_blocked(dh, car, side, driver, 1, display_fresh=fresh, radar_fresh=radar)
      return dh.one_touch_obstacle_direction, dh.lane_change_blocked

    self.assertEqual(check(), (1, 0))
    self.assertEqual(check(driver=False), (0, 0))
    self.assertEqual(check(fresh=False), (0, 0))
    self.assertEqual(check(radar=False), (0, 0))
    side.object_detected_count = -1
    self.assertEqual(check(), (0, 0))
    side.bsd_hold_counter = 12
    side.bsd_detected_now = True
    self.assertEqual(check(), (1, 1))
    side.bsd_detected_now = False
    self.assertEqual(check(), (0, 1))
    side.bsd_detected_now = True
    side.lane_change_available_geom = False
    self.assertEqual(check(), (0, 1))
    dh.lane_change_state = LaneChangeState.laneChangeStarting
    self.assertEqual(check(), (0, 0))
