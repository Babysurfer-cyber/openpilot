import unittest
from types import SimpleNamespace

from openpilot.selfdrive.carrot.model_decel import model_decel_target


class TestModelDecel(unittest.TestCase):
  def setUp(self):
    self.action = SimpleNamespace(desiredAcceleration=-2., desiredVelocity=100., shouldStop=False)
    self.sm = type('Messages', (dict,), {})()
    self.sm.alive = {'modelV2': True}
    self.sm.valid = {'modelV2': True}
    self.sm.recv_time = {'modelV2': 10.}
    self.sm['modelV2'] = SimpleNamespace(timestampEof=10_000_000_000, action=self.action)

  def target(self, ratio=100, speed=60., now=10.1):
    return model_decel_target(self.sm, now, speed, ratio)

  def test_scale_speed_not_acceleration(self):
    self.assertEqual(self.target(), 49)
    self.assertEqual(self.target(80), 39)
    self.assertEqual(self.target(120), 59)
    self.assertIsNone(self.target(150))

  def test_disabled_or_invalid(self):
    for ratio in (-1, 0, 201):
      self.assertIsNone(self.target(ratio))
    for speed in (0, -1, float('nan'), float('inf')):
      self.assertIsNone(self.target(speed=speed))

  def test_no_acceleration_or_coasting(self):
    for a in (1., 0., float('nan'), float('-inf')):
      self.action.desiredAcceleration = a
      self.assertIsNone(self.target(50))

  def test_freshness_and_validity(self):
    self.assertIsNone(self.target(now=10.26))
    self.assertIsNone(self.target(now=9.99))
    self.sm.recv_time['modelV2'] = 10.3
    self.assertIsNone(self.target(now=10.31))
    self.sm.recv_time['modelV2'] = 10.
    for flags in (self.sm.valid, self.sm.alive):
      flags['modelV2'] = False
      self.assertIsNone(self.target())
      flags['modelV2'] = True

  def test_stop_requires_confirmation_and_low_projection(self):
    self.assertEqual(self.target(speed=8), 1)
    self.action.shouldStop = True
    self.assertEqual(self.target(speed=8), 0)
    self.assertEqual(self.target(speed=60), 49)
