import json

import pytest

from opendbc.can import CANPacker
from openpilot.tools.ev6_m18_capture import analyze_capture


CAPTURE_HEADER = {
  "type": "capture",
  "format": "ev6-m18-source-v1",
  "capture_point": "M18-S",
  "method": "passive_directional",
  "clock": "shared_monotonic",
  "phase": "post_arbitration_pre_ack",
  "intact_wiring": True,
  "orientation_verified": True,
  "calibration_verified": True,
}


def _frames(commands=(0, 0, 3, 3, 0, 0, 4, 4, 0, 0, 0, 0)):
  packer = CANPacker("hyundai_canfd_generated")
  frames = []
  for i, command in enumerate(commands):
    time_ns = 1_000_000_000 + i * 20_000_000
    counter = (248 + i) % 256
    for name, values, offset in (
      ("SPAS1", {"COUNTER": counter}, 0),
      ("SPAS2", {"COUNTER": counter, "BLINKER_CONTROL": command}, 1_000_000),
    ):
      address, data, _ = packer.make_can_msg(name, 0, values)
      frames.append({
        "type": "frame",
        "time_ns": time_ns + offset,
        "can_id": address,
        "data_hex": data.hex(),
        "direction": "from_module",
        "margin_ps": 100,
      })
  return frames


def _encode(records):
  return [json.dumps(record) + "\n" for record in records]


def _capture(frames, *, dropped_frames=0, **attestation):
  header = {**CAPTURE_HEADER, **attestation}
  footer = {"type": "end", "frame_count": len(frames), "dropped_frames": dropped_frames}
  return _encode([header, *frames, footer])


def _assert_inconclusive(lines):
  report = analyze_capture(iter(lines))
  assert report["status"] == "inconclusive"
  assert report["issues"]
  return report


def test_reports_both_module_to_vehicle_onsets_and_accepts_counter_wrap():
  report = analyze_capture(iter(_capture(_frames())))
  assert report["status"] == "supports_module_direction"
  assert report["issues"] == []
  assert report["onsets"] == {"left": 1, "right": 1}
  assert set(report["streams"]) == {"0x165", "0x16a"}


def test_recorded_frame_loss_is_inconclusive():
  _assert_inconclusive(_capture(_frames(), dropped_frames=1))


@pytest.mark.parametrize("attestation", ["intact_wiring", "orientation_verified", "calibration_verified"])
def test_incomplete_hardware_attestation_is_inconclusive(attestation):
  _assert_inconclusive(_capture(_frames(), **{attestation: False}))


def test_mixed_directions_in_neutral_traffic_are_inconclusive():
  frames = _frames()
  frames[1]["direction"] = "toward_module"
  _assert_inconclusive(_capture(frames))


def test_unknown_direction_is_inconclusive():
  frames = _frames()
  frames[4].update(direction="unknown", margin_ps=0)
  _assert_inconclusive(_capture(frames))


def test_counter_break_with_valid_crc_is_inconclusive():
  frames = _frames()
  packer = CANPacker("hyundai_canfd_generated")
  _, data, _ = packer.make_can_msg("SPAS1", 0, {"COUNTER": 17})
  frames[4]["data_hex"] = data.hex()
  _assert_inconclusive(_capture(frames))


def test_corrupt_crc_is_inconclusive():
  frames = _frames()
  data = bytearray.fromhex(frames[4]["data_hex"])
  data[0] ^= 1
  frames[4]["data_hex"] = data.hex()
  _assert_inconclusive(_capture(frames))


def test_stock_stream_gap_is_inconclusive():
  frames = _frames()
  for frame in frames[8:]:
    frame["time_ns"] += 120_000_000
  _assert_inconclusive(_capture(frames))


def test_both_spas_addresses_are_required():
  frames = [frame for frame in _frames() if frame["can_id"] == 0x16A]
  _assert_inconclusive(_capture(frames))


def test_last_frame_onset_without_following_spas1_is_inconclusive():
  report = _assert_inconclusive(_capture(_frames((0,) * 11 + (3,))))
  assert report["onsets"] == {"left": 0, "right": 0}


def test_already_active_stream_does_not_count_as_an_onset():
  report = _assert_inconclusive(_capture(_frames((4,) * 12)))
  assert report["onsets"] == {"left": 0, "right": 0}


def test_non_monotonic_frame_timestamps_are_rejected():
  frames = _frames()
  frames[1]["time_ns"] = frames[0]["time_ns"]
  with pytest.raises(ValueError):
    analyze_capture(iter(_capture(frames)))


def test_truncated_capture_is_rejected():
  with pytest.raises(ValueError):
    analyze_capture(iter(_capture(_frames())[:-1]))


def test_ordinary_panda_log_events_are_rejected():
  lines = _encode([{"logMonoTime": 1_000_000_000, "valid": True,
                    "can": [{"address": 0x16A, "src": 0, "dat": "00" * 32}]}])
  with pytest.raises(ValueError):
    analyze_capture(iter(lines))
