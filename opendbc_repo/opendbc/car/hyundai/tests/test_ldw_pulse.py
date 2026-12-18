import unittest

from opendbc.car.hyundai.ldw_test_pulse import LdwTestPulse


class TestLdwPulse(unittest.TestCase):
  def test_selection_and_duration(self):
    for direction in (1, 2):
      pulse = LdwTestPulse()
      self.assertEqual(pulse.update(0, 0, True), 0)
      result = [pulse.update(direction, i * 10_000_000, True) for i in range(1, 401)]
      self.assertEqual(result, [0] * 100 + [direction] * 100 + [0] * 200)

  def test_stale_cancel_and_gap(self):
    pulse = LdwTestPulse()
    for i in range(30):
      self.assertEqual(pulse.update(1, i * 100_000_000, True), 0)
    for i in range(30, 40):
      self.assertEqual(pulse.update(2, i * 100_000_000, True), 0)
    self.assertEqual(pulse.update(2, 4_000_000_000, True), 2)
    self.assertEqual(pulse.update(2, 4_100_000_000, False), 0)
    self.assertEqual(pulse.update(2, 4_200_000_000, True), 0)
    self.assertEqual(pulse.update(1, 4_300_000_000, True), 0)
    self.assertEqual(pulse.update(1, 5_300_000_000, True), 0)
    self.assertEqual(pulse.update(0, 5_400_000_000, True), 0)
