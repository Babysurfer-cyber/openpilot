import pytest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.mark.parametrize("camera_scc", (False, True))
def test_stock_brake_hold_preserves_the_previous_esp_status_bit(monkeypatch, camera_scc):
  class Params:
    def get(self, key, *args, **kwargs):
      return str(gen_empty_fingerprint()) if key == "FingerPrints" else None

    def get_int(self, _key):
      return 0

    def get_bool(self, _key):
      return False

  for module in (carstate, hyundaicanfd):
    monkeypatch.setattr(module, "Params", Params)

  flags = HyundaiFlags.CANFD | HyundaiFlags.EV
  if camera_scc:
    flags |= HyundaiFlags.CANFD_CAMERA_SCC
  cp = structs.CarParams.new_message(brand="hyundai", carFingerprint=CAR.KIA_EV6, flags=int(flags),
                                     wheelSpeedFactor=1.0, openpilotLongitudinalControl=False)
  cp.init("safetyConfigs", 1)
  state = carstate.CarState(cp)
  parsers = state.get_can_parsers(cp)
  buses = hyundaicanfd.CanBus(cp)
  cruise_bus = buses.CAM if camera_scc else buses.ECAN
  packer = CANPacker("hyundai_canfd_generated")

  for avh_status in range(4):
    for acc_mode in range(4):
      esp = packer.make_can_msg("ESP_STATUS", buses.ECAN, {"AVH_Sta": avh_status})
      cruise = packer.make_can_msg("SCC_CONTROL", cruise_bus, {"ACCMode": acc_mode})
      now = 1_000_000_000 + (avh_status * 4 + acc_mode) * 20_000_000
      for parser in parsers.values():
        parser.update([(now, [esp, cruise])])

      # Legacy AUTO_HOLD was a one-bit signal at bit 192 of ESP_STATUS.
      old_bit = bool(esp[1][24] & 1)
      assert old_bit == (avh_status in (1, 3))
      assert state.update(parsers).brakeHoldActive == (old_bit and acc_mode not in (1, 2))
