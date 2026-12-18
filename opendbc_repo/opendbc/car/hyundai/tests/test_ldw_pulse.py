import unittest

from opendbc.car.hyundai.ldw_test_pulse import LdwTestPulse, lfa_warning_fields, virtual_ldw_result


class TestLdwPulse(unittest.TestCase):
  def test_selection_and_duration(self):
    for direction in range(1, 9):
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

  def test_direction_and_icon(self):
    for mode in range(1, 9):
      fields = lfa_warning_fields(mode)
      self.assertEqual(fields.get("LKA_WARNING_LEFT_CANDIDATE", 0), mode % 2)
      self.assertEqual(fields.get("LKA_WARNING", 0), 1 - mode % 2)
      self.assertEqual(fields.get("LKA_ICON"), 3 if mode in (3, 4, 7, 8) else None)

  def test_virtual_modes(self):
    from opendbc.can import CANPacker
    packer = CANPacker("hyundai_canfd_generated")
    packer.counters[298] = 77
    for mode in range(5, 9):
      left = mode % 2
      right = 1 - left
      icon = 3 if mode >= 7 else 2
      self.assertEqual(virtual_ldw_result(packer, mode),
                       f"virtual mode={mode} left={left} right={right} icon={icon} left_ldw={left} right_ldw={right}")
      self.assertEqual(packer.counters, {298: 77})
