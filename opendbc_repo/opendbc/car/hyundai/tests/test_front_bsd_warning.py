from types import SimpleNamespace as NS
import unittest

from opendbc.car.hyundai.front_bsd_warning import front_bsd_warning, lfa_warning_fields


class TestFrontBsdWarning(unittest.TestCase):
  def setUp(self):
    self.meta = NS(oneTouchObstacleDirection=1, laneChangeDirection="left", laneChangeState="preLaneChange", laneChangeBlocked=1)
    self.car = NS(canValid=True, gearShifter="drive", blinkerLever=0, leftBlinker=True, rightBlinker=False,
                  leftBlindspot=True, rightBlindspot=False, bsdDataMonitorAvailable=True,
                  leftBsdStockValid=True, leftBsdCornerValid=True, rightBsdStockValid=True, rightBsdCornerValid=True)
    self.rear = NS(in_zone=False, deadline_ns=0, unresolved_deadline_ns=0)
    self.front = NS(in_zone=True)
    side = NS(front=self.front, rear=self.rear)
    self.cs = NS(out=self.car, MD_valid=True, MD=NS(meta=self.meta), bsd_reference_ns=100,
                 stock_bsd=(False, False), corner_bsd=NS(sides={"L": side, "R": side}))

  def test_non_direction_values_do_not_request_an_icon_or_warning(self):
    for value in (0, *range(3, 9)):
      self.assertEqual(lfa_warning_fields(value), {})

  def test_direction_only_and_release(self):
    self.assertEqual(lfa_warning_fields(front_bsd_warning(self.cs, True)), {"LKA_WARNING_LEFT_CANDIDATE": 1})
    self.meta.oneTouchObstacleDirection, self.meta.laneChangeDirection = 2, "right"
    self.assertEqual(front_bsd_warning(self.cs, True), 0)
    self.car.leftBlinker, self.car.rightBlinker = False, True
    self.car.leftBlindspot, self.car.rightBlindspot = False, True
    self.assertEqual(lfa_warning_fields(front_bsd_warning(self.cs, True)), {"LKA_WARNING": 1})
    self.front.in_zone = False
    self.assertEqual(front_bsd_warning(self.cs, True), 0)

  def test_side_lead_and_rear_priority(self):
    self.front.in_zone = False
    self.meta.laneChangeBlocked = 0
    self.car.leftBlindspot = False
    self.assertEqual(front_bsd_warning(self.cs, True), 1)
    self.cs.stock_bsd = (True, False)
    self.assertEqual(front_bsd_warning(self.cs, True), 0)

  def test_suppression(self):
    self.assertEqual(front_bsd_warning(self.cs, False), 0)
    for obj, key, value in ((self.cs, "MD_valid", False), (self.cs, "stock_bsd", (True, False)),
                            (self.rear, "in_zone", True), (self.rear, "deadline_ns", 101),
                            (self.rear, "unresolved_deadline_ns", 101), (self.car, "leftBsdStockValid", False),
                            (self.car, "leftBsdCornerValid", False), (self.car, "canValid", False),
                            (self.car, "blinkerLever", 2), (self.car, "rightBlinker", True),
                            (self.meta, "laneChangeState", "laneChangeStarting"), (self.meta, "laneChangeBlocked", 2),
                            (self.meta, "oneTouchObstacleDirection", 0)):
      with self.subTest(key=key):
        old = getattr(obj, key)
        setattr(obj, key, value)
        self.assertEqual(front_bsd_warning(self.cs, True), 0)
        setattr(obj, key, old)
