import unittest
from types import SimpleNamespace as NS

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.carcontroller import HyundaiJerk


class TestCarrotCruise(unittest.TestCase):
  def setUp(self):
    self.jerk = HyundaiJerk.__new__(HyundaiJerk)
    self.settings = {"CarrotCruiseDecel": 120, "CarrotCruiseAtcDecel": -1}
    self.jerk.params = NS(get_float=self.settings.__getitem__)
    self.jerk.carrot_cruise_accel = 0.0
    self.cc = NS(cruiseControl=NS(override=False))
    self.cs = NS(out=NS(carrotCruise=1, vEgo=18., aEgo=-0.5), softHoldActive=0)
    self.hud = NS(atcDistance=0)

  def step(self, accel, stopping=False):
    self.jerk.check_carrot_cruise(self.cc, self.cs, self.hud, stopping, accel, 0.)
    return self.jerk.carrot_cruise_accel

  def test_ramp_and_braking(self):
    self.assertAlmostEqual(self.step(0.6), -DT_CTRL)
    for _ in range(150):
      self.step(0.6)
    self.assertAlmostEqual(self.step(0.6), -1.2)
    for accel in (-1.43, -2.77, -3.19, -3.69, -4.0):
      self.assertEqual(self.step(accel), accel)
    self.assertAlmostEqual(self.step(0.), -1.2)

  def test_immediate_braking_during_entry_and_atc(self):
    self.assertEqual(self.step(-0.8), -0.8)
    self.settings["CarrotCruiseAtcDecel"] = 180
    self.hud.atcDistance = 100
    self.assertAlmostEqual(self.step(0.), -0.8 - DT_CTRL)
    self.assertEqual(self.step(-3.), -3.)

  def test_bypass(self):
    self.step(-3.)
    self.assertEqual(self.step(-2., stopping=True), self.cs.out.aEgo)
    self.assertEqual(self.jerk.carrot_cruise, 0)
    self.cc.cruiseControl.override = True
    self.step(-2.)
    self.assertEqual(self.jerk.carrot_cruise, 0)
    self.cc.cruiseControl.override = False
    self.cs.out.carrotCruise = 0
    self.step(-2.)
    self.assertEqual(self.jerk.carrot_cruise, 0)
