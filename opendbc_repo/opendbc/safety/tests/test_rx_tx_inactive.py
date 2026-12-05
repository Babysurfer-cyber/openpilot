"""Regression coverage for the inactive RX candidate interface."""

import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py


class TestRxTxInactive(unittest.TestCase):
  def test_no_registered_candidate(self):
    modes = (
      (CarParams.SafetyModel.silent, 0),
      (CarParams.SafetyModel.noOutput, 0),
      (CarParams.SafetyModel.allOutput, 0),
      (CarParams.SafetyModel.hyundaiCanfd,
       HyundaiSafetyFlags.CANFD_LKA_STEERING | HyundaiSafetyFlags.EV_GAS),
    )
    safety = libsafety_py.libsafety
    try:
      for mode, param in modes:
        with self.subTest(mode=mode):
          self.assertEqual(safety.set_safety_hooks(mode, param), 0)
          safety.init_tests()
          rx = libsafety_py.make_CANPacket(0x123, 0, bytes(8))
          out = libsafety_py.make_CANPacket(0x321, 1, bytes([0x5A] * 8))
          before = bytes(libsafety_py.ffi.buffer(out))
          self.assertFalse(safety.safety_rx_tx_hook(rx, out))
          self.assertEqual(bytes(libsafety_py.ffi.buffer(out)), before)
    finally:
      safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
      safety.init_tests()


if __name__ == "__main__":
  unittest.main()
