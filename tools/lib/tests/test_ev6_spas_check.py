import subprocess
import sys

import pytest

from cereal import log
from opendbc.can.packer import CANPacker
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.tools.ev6_spas_check import SPAS2, _preview_spas2, audit_capture
from openpilot.tools.lib.logreader import save_log


SAFETY_PARAM = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC)


def _event(service, stamp, payload):
  return log.Event.new_message(logMonoTime=stamp, valid=True, **{service: payload}).as_reader()


def _capture(*, stock_crc_ok=True, car_state_overrides=None, controls_allowed=False, panda_index=0, stock_start_tick=0,
             stalk_ticks=None, corrupt_stalk_ticks=(), healthy_rx=True, raw_values=None, ticks=121, mirror_stock=False):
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
  for tick in range(ticks):
    stamp = 1_010_000_000 + tick * 10_000_000
    spas1 = packer.make_can_msg("SPAS1", 0, {})
    address, payload, bus = packer.make_can_msg("SPAS2", 0, {})
    if not stock_crc_ok:
      payload = bytes((payload[0] ^ 1,)) + payload[1:]
    spas2 = (address, payload, bus)
    # A synthetic neutral payload repeats its counter. Seven zero bytes have CRC 0x65.
    stalk = (0x3C1, bytes((0x64 if tick in corrupt_stalk_ticks else 0x65, 0, 0, 0, 0, 0, 0, 0)), 0)
    packets = [packer.make_can_msg(name, bus, (raw_values or {}).get(name, {})) for name, bus in safety_rx] if healthy_rx else []
    if tick >= stock_start_tick:
      packets.extend((spas1, spas2))
    if stalk_ticks is None or tick in stalk_ticks:
      packets.append(stalk)
    if mirror_stock:
      packets.extend((address, data, 2) for address, data, _ in (spas1, spas2, stalk))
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


@pytest.mark.parametrize(("stalk_ticks", "corrupt_stalk_ticks"), [
  (None, range(121)),
  ((92, 95, 98, 100, 102, 105), (100,)),
])
def test_audit_withholds_preview_when_neutral_stalk_crc_is_invalid(stalk_ticks, corrupt_stalk_ticks):
  result = audit_capture(_capture(stalk_ticks=stalk_ticks, corrupt_stalk_ticks=corrupt_stalk_ticks), preview_direction="left")
  assert result["stock_buses"] == []
  assert result["probes"] == []
  assert result["preview"] is None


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


@pytest.mark.parametrize(("direction", "control"), [("left", 3), ("right", 4)])
def test_preview_changes_only_direction_and_checksum(direction, control):
  stock = bytearray(range(32))
  original = bytes(stock)
  candidate = _preview_spas2(stock, direction)
  assert bytes(stock) == original
  assert candidate[2:16] == original[2:16]
  assert candidate[17:] == original[17:]
  assert candidate[16] == original[16] | (control << 5)
  assert int.from_bytes(candidate[:2], "little") == hkg_can_fd_checksum(SPAS2, None, candidate)


@pytest.mark.parametrize(("direction", "panda_index"), [("left", 0), ("right", 1)])
def test_one_shot_preview_preserves_native_denial_and_observes_one_deadline(direction, panda_index):
  result = audit_capture(_capture(ticks=170, panda_index=panda_index), preview_direction=direction)
  assert result["preview"] == {"direction": direction, "bus": 4 * panda_index, "native_allowed": False,
                               "stock_forward_bus": 4 * panda_index + 2, "recorded_feedback": "timeout", "elapsed_ms": 550.0}
  assert [row["rx_valid"] for row in result["stock_sources"]] == [170, 170, 0, 0, 0, 0]


@pytest.mark.parametrize("raw_values", [
  {"WHEEL_SPEEDS": {"WHEEL_SPEED_1": .03125}},
  {"WHEEL_SPEEDS": {"WHEEL_SPEED_4": .03125}},
  {"ACCELERATOR": {"GEAR": 5}},
])
def test_one_shot_requires_raw_park_inputs_despite_filtered_standstill(raw_values):
  result = audit_capture(_capture(raw_values=raw_values), preview_direction="left")
  assert result["preview"] is None


def test_one_shot_does_not_choose_between_mirrored_stock_buses():
  result = audit_capture(_capture(mirror_stock=True, ticks=101), preview_direction="left")
  assert result["stock_buses"] == [0, 2]
  assert result["preview"] is None


def test_cli_labels_preview_as_offline(tmp_path):
  path = tmp_path / "rlog.zst"
  save_log(str(path), _capture(ticks=170))
  result = subprocess.run([sys.executable, "-m", "openpilot.tools.ev6_spas_check", str(path), "--one-shot-preview", "left"],
                          check=True, capture_output=True, text=True)
  assert "One-shot left on bus 0: native TX allowed=False. Stock forward destination=2." in result.stdout
  assert "Unmodified recording feedback=timeout at 550 ms." in result.stdout
  assert "Live transmission stays disabled." in result.stdout


def test_cli_labels_return_matching_as_queue_evidence_only(tmp_path):
  path = tmp_path / "rlog.zst"
  save_log(str(path), _capture())
  result = subprocess.run([sys.executable, "-m", "openpilot.tools.ev6_spas_check", str(path), "--spas-return-matches"],
                          check=True, capture_output=True, text=True)
  assert "ID 0x165, RX bus 0 -> return bus 2: 121 valid RX, 0/0 unique matches" in result.stdout
  assert "Physical transmitter attribution requires separately measured direction at the ECU branch." in result.stdout
