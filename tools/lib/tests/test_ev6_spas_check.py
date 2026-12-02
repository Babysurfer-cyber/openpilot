import subprocess
import sys

import pytest

from cereal import log
from opendbc.can.packer import CANPacker
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.tools.ev6_spas_check import audit_capture
from openpilot.tools.lib.logreader import save_log


SAFETY_PARAM = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC)


def _event(service, stamp, payload):
  return log.Event.new_message(logMonoTime=stamp, valid=True, **{service: payload}).as_reader()


def _capture(*, stock_crc_ok=True, car_state_overrides=None, controls_allowed=False, panda_index=0, stock_start_tick=0,
             stalk_ticks=None, healthy_rx=True):
  config = {"safetyModel": "hyundaiCanfd", "safetyParam": SAFETY_PARAM}
  configs = [{"safetyModel": "noOutput"}] * panda_index + [config]
  bus_offset = 4 * panda_index
  car_params = {
    "brand": "hyundai",
    "carFingerprint": str(CAR.KIA_EV6),
    "flags": int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CAMERA_SCC),
    "safetyConfigs": configs,
  }
  panda = configs[:-1] + [{**config, "controlsAllowed": controls_allowed}]
  car_state = {
    "gearShifter": "park",
    "standstill": True,
    "canValid": True,
    "blinkerLampMonitorAvailable": True,
    "blinkerLampFeedbackValid": True,
  }
  if car_state_overrides is not None:
    car_state.update(car_state_overrides)
  messages = [_event("carParams", 1_000_000_000, car_params)]
  packer = CANPacker("hyundai_canfd_generated")
  safety_rx = [
    ("ACCELERATOR", 0), ("TCS", 0), ("WHEEL_SPEEDS", 0), ("MDPS", 0),
    ("CRUISE_BUTTONS", 0), ("SCC_CONTROL", 2),
  ]
  for tick in range(121):
    stamp = 1_010_000_000 + tick * 10_000_000
    spas1 = packer.make_can_msg("SPAS1", 0, {})
    address, payload, bus = packer.make_can_msg("SPAS2", 0, {})
    if not stock_crc_ok:
      payload = bytes((payload[0] ^ 1,)) + payload[1:]
    spas2 = (address, payload, bus)
    stalk = packer.make_can_msg("BLINKER_STALKS", 0, {"COUNTER_ALT": tick % 16})
    packets = [packer.make_can_msg(name, bus, {}) for name, bus in safety_rx] if healthy_rx else []
    if tick >= stock_start_tick:
      packets.extend((spas1, spas2))
    if stalk_ticks is None or tick in stalk_ticks:
      packets.append(stalk)
    frames = [{"address": address, "dat": data, "src": bus_offset + bus} for address, data, bus in packets]
    messages.append(_event("pandaStates", stamp, panda))
    messages.append(_event("can", stamp + 1, frames))
    messages.append(_event("carState", stamp + 2, car_state))
  return messages


@pytest.mark.parametrize("panda_index", [0, 1])
def test_audit_uses_recorded_safety_profile_and_rejects_both_directions(panda_index):
  result = audit_capture(_capture(panda_index=panda_index))
  assert result["panda_index"] == panda_index
  assert result["safety_param"] == SAFETY_PARAM
  assert result["stock_buses"] == [4 * panda_index]
  probes = {probe["direction"]: probe for probe in result["probes"]}
  assert len(result["probes"]) == 2
  assert probes.keys() == {"left", "right"}
  for probe in probes.values():
    assert probe["bus"] == 4 * panda_index
    assert probe["native_rx_valid"] is True
    assert probe["spas1_allowed"] is False
    assert probe["spas2_allowed"] is False


def test_audit_requires_recorded_ev6_car_params():
  with pytest.raises(ValueError, match=r"(?i)carparams|ev6"):
    audit_capture(_capture()[1:])


@pytest.mark.parametrize(("car_state_overrides", "controls_allowed"), [
  ({"gearShifter": "drive"}, False),
  ({"vEgo": 0.2}, False),
  ({"blinkerLampFeedbackValid": False}, False),
  ({"leftBlinkerLampRaw": True}, False),
  ({"blinkerLever": 1}, False),
  ({}, True),
])
def test_audit_requires_consistent_parked_input(car_state_overrides, controls_allowed):
  with pytest.raises(ValueError, match=r"(?i)park|panda|controls"):
    audit_capture(_capture(car_state_overrides=car_state_overrides, controls_allowed=controls_allowed))


def test_audit_does_not_probe_corrupt_stock():
  result = audit_capture(_capture(stock_crc_ok=False))
  assert result["stock_buses"] == []
  assert result["probes"] == []


def test_audit_checks_after_the_first_parked_second():
  result = audit_capture(_capture(stock_start_tick=97))
  assert result["stock_buses"] == [0]
  assert len(result["probes"]) == 2


def test_audit_requires_more_than_one_neutral_stalk_sample():
  result = audit_capture(_capture(stalk_ticks=(99,)))
  assert result["stock_buses"] == []
  assert result["probes"] == []


def test_audit_withholds_tx_results_on_invalid_native_rx():
  result = audit_capture(_capture(healthy_rx=False))
  assert result["stock_buses"] == [0]
  for probe in result["probes"]:
    assert probe["native_rx_valid"] is False
    assert probe["spas1_allowed"] is None
    assert probe["spas2_allowed"] is None


def test_cli_reads_local_compressed_log(tmp_path):
  path = tmp_path / "rlog.zst"
  save_log(str(path), _capture())
  result = subprocess.run([sys.executable, "-m", "openpilot.tools.ev6_spas_check", str(path)],
                          check=True, capture_output=True, text=True)
  assert "Bus 0, left: native RX valid=True, SPAS1 allowed=False, SPAS2 allowed=False" in result.stdout
  assert "Bus 0, right: native RX valid=True, SPAS1 allowed=False, SPAS2 allowed=False" in result.stdout
