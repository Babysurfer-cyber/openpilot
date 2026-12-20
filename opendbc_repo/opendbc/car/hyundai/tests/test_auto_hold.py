"""Decode the current CAN-FD Auto Hold signal: stock long keeps the ACC gate, openpilot long uses the AutoHold interlock."""
import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR, HyundaiFlags


class MemoryParams:
  def get(self, key, *_args, **_kwargs):
    return str({0: {}, 1: {}, 2: {}, 4: {}, 5: {}, 6: {}}) if key == "FingerPrints" else None

  def get_int(self, _key):
    return 0

  def get_float(self, _key):
    return 0.0

  def get_bool(self, _key):
    return False


CONFIGURATIONS = [HyundaiFlags(0), HyundaiFlags.CANFD_CAMERA_SCC, HyundaiFlags.CANFD_HDA2]


def decoded_state(monkeypatch, extra_flags, openpilot_long, lamp, acc_mode):
  for module in (carstate, hyundaicanfd):
    monkeypatch.setattr(module, "Params", MemoryParams)
  params = structs.CarParams.new_message(
    brand="hyundai", carFingerprint=CAR.KIA_EV6,
    flags=int(HyundaiFlags.CANFD | extra_flags), wheelSpeedFactor=1.0,
    openpilotLongitudinalControl=openpilot_long,
  )
  params.init("safetyConfigs", 1)
  state = CarState(params)
  state.controls_ready_count = 500
  parsers = state.get_can_parsers(params)
  cruise_bus = Bus.cam if extra_flags & HyundaiFlags.CANFD_CAMERA_SCC else Bus.pt
  parsers[Bus.pt]._add_message("ESP_STATUS")
  parsers[cruise_bus]._add_message("SCC_CONTROL")
  packer = CANPacker("hyundai_canfd_generated")
  signals = packer.dbc.name_to_msg["ESP_STATUS"].sigs
  assert "AVH_LAMP" in signals
  assert "AUTO_HOLD" not in signals
  buses = CanBus(params)
  frames = [packer.make_can_msg("ESP_STATUS", buses.ECAN, {"AVH_LAMP": lamp}),
            packer.make_can_msg("SCC_CONTROL", buses.CAM if cruise_bus == Bus.cam else buses.ECAN,
                                {"ACCMode": acc_mode})]
  for parser in parsers.values():
    parser.controls_ready = True
    parser.update([(1_000_000_000, frames)])
  assert parsers[Bus.pt].vl["ESP_STATUS"]["AVH_LAMP"] == lamp
  assert parsers[cruise_bus].vl["SCC_CONTROL"]["ACCMode"] == acc_mode
  return state.update_canfd(parsers)


@pytest.mark.parametrize("extra_flags", CONFIGURATIONS, ids=["ecan_scc", "camera_scc", "hda2_scc"])
@pytest.mark.parametrize("openpilot_long", [False, True], ids=["stock_long", "op_long"])
@pytest.mark.parametrize("lamp", [0, 1, 2, 3, 7], ids=["off", "fault", "holding", "ready", "reserved"])
@pytest.mark.parametrize("acc_mode", [0, 1, 2, 4])
def test_canfd_auto_hold_uses_current_dbc_and_preserves_acc_mode_gate(monkeypatch, extra_flags, openpilot_long, lamp, acc_mode):
  result = decoded_state(monkeypatch, extra_flags, openpilot_long, lamp, acc_mode)
  if openpilot_long:
    # AutoHold interlock: the OEM AutoHold lamp (2 = active) latches the hold whatever SCC_CONTROL reports.
    assert result.brakeHoldActive == (lamp == 2)
  else:
    assert result.brakeHoldActive == (lamp == 2 and acc_mode not in (1, 2))
