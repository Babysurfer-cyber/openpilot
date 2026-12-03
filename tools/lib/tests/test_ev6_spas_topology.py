from types import SimpleNamespace

from opendbc.can import CANPacker
from openpilot.tools.lib.ev6_spas_topology import inspect_spas_sources


def _frame(stamp, src, address, payload):
  return stamp, SimpleNamespace(src=src, address=address, dat=payload)


def _report(frames, panda_index=0):
  return {(row["bus"], row["address"]): row for row in inspect_spas_sources(iter(frames), panda_index)}


def test_same_event_match_requires_another_inbound_bus_and_equal_payload():
  packer = CANPacker("hyundai_canfd_generated")
  spas1, first, _ = packer.make_can_msg("SPAS1", 0, {})
  _, second, _ = packer.make_can_msg("SPAS1", 0, {})
  spas2, other, _ = packer.make_can_msg("SPAS2", 0, {})
  report = _report([
    _frame(1, 0, spas1, first), _frame(1, 2, spas1, first), _frame(1, 1, spas1, second),
    _frame(1, 0, spas2, other), _frame(1, 0, spas2, other),
    _frame(2, 0, spas1, second), _frame(2, 2, spas2, other),
  ])

  assert report[0, spas1]["rx_valid"] == 2
  assert report[0, spas1]["same_event_other_bus"] == 1
  assert report[2, spas1]["same_event_other_bus"] == 1
  assert report[1, spas1]["same_event_other_bus"] == 0
  assert report[0, spas2]["rx_valid"] == 2
  assert report[0, spas2]["same_event_other_bus"] == 0
  assert report[2, spas2]["same_event_other_bus"] == 0


def test_returned_rejected_and_invalid_frames_do_not_establish_an_inbound_match():
  address, payload, _ = CANPacker("hyundai_canfd_generated").make_can_msg("SPAS2", 0, {})
  bad_crc = bytes([payload[0] ^ 1]) + payload[1:]
  report = _report([
    _frame(1, 0, address, payload), _frame(1, 0x82, address, payload), _frame(1, 0xC2, address, payload),
    _frame(1, 2, address, bad_crc), _frame(1, 2, address, payload[:-1]),
  ])

  assert report[0, address]["same_event_other_bus"] == 0
  assert report[2, address] == {
    "bus": 2, "address": address, "rx_valid": 0, "rx_invalid": 2,
    "same_event_other_bus": 0, "returned": 1, "rejected": 1,
  }


def test_selected_panda_counts_only_its_three_logical_buses():
  address, payload, _ = CANPacker("hyundai_canfd_generated").make_can_msg("SPAS1", 0, {})
  report = _report([_frame(1, src, address, payload) for src in (0, 4, 6, 7, 0x44, 0x84, 0xC4)], panda_index=1)

  assert len(report) == 6
  assert {bus for bus, _ in report} == {4, 5, 6}
  assert report[4, address] == {
    "bus": 4, "address": address, "rx_valid": 1, "rx_invalid": 0,
    "same_event_other_bus": 1, "returned": 1, "rejected": 1,
  }
