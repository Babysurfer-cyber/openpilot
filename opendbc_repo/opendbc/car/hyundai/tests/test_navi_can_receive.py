"""EV6 legacy 8-byte ADASIS receive layer: size checks, DBC fields and parser scope."""

import math
import os
import sys

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carstate import CarState, VEHICLE_NAVI_SIZE_CHECKED_MESSAGES
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc import DBC_PATH

DBC = "hyundai_canfd_generated"
NAVI = ("NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BF")
START = 2_000_000_000


def navi_parser(enforce=True):
  parser = CANParser(DBC, [(name, math.nan) for name in NAVI], 0)
  for name in NAVI:
    parser.message_states[parser.dbc.name_to_msg[name].address].enforce_size = enforce
  return parser


def stub(offset=300, **values):
  return CANPacker(DBC).make_can_msg("NEW_MSG_4BF", 0, {"STUB_OFFSET": offset, "STUB_PATH_INDEX": 8,
                                                        "STUB_BRANCH_TYPE": 0xA9, **values})


@pytest.mark.parametrize("length", (0, 4, 7, 9, 24, 32))
def test_wrong_length_stub_is_rejected_before_valid_receipt(length):
  parser = navi_parser()
  address, data, bus = stub(300)
  bad = (data * 8)[:length]
  parser.update([(START, [(address, bad, bus), stub(800)])])
  assert parser.vl_all["NEW_MSG_4BF"]["STUB_OFFSET"] == [800]
  assert list(parser.message_states[address].timestamps) == [START]


def test_wrong_length_after_valid_receipt_does_not_hide_it():
  parser = navi_parser()
  address, data, bus = stub(800)
  parser.update([(START, [stub(300), (address, data[:4], bus)])])
  assert parser.vl_all["NEW_MSG_4BF"]["STUB_OFFSET"] == [300]
  assert parser.vl["NEW_MSG_4BF"]["STUB_OFFSET"] == 300


@pytest.mark.parametrize("name", NAVI)
def test_every_size_checked_navi_message_drops_short_frames(name):
  parser = navi_parser()
  address = parser.dbc.name_to_msg[name].address
  assert parser.update([(START, [(address, b"\x01\x02\x03", 0)])]) == set()
  assert parser.update([(START + 1, [(address, bytes(8), 0)])]) == {address}


def test_size_check_is_opt_in():
  # Default parser behavior for every other message is unchanged.
  parser = navi_parser(enforce=False)
  address, data, _ = stub(300)
  assert parser.update([(START, [(address, data[:4], 0)])]) == {address}


def canfd_pt_parser(car=CAR.KIA_EV6):
  cp = structs.CarParams(carFingerprint=car, flags=int(HyundaiFlags.CANFD))
  return CarState.get_can_parsers_canfd(None, cp)[Bus.pt]


def test_canfd_parser_size_checks_only_legacy_navi_messages():
  parser = canfd_pt_parser()
  checked = {parser.dbc.name_to_msg[name].address for name in VEHICLE_NAVI_SIZE_CHECKED_MESSAGES}
  assert checked == {0x4A3, 0x4B4, 0x4B9, 0x4BA, 0x4BF}
  for address, state in parser.message_states.items():
    assert state.enforce_size == (address in checked), hex(address)


def test_navi_messages_are_optional_for_can_validity():
  parser = canfd_pt_parser()
  for address in (0x4A3, 0x4B4, 0x4B9, 0x4BA, 0x4BE, 0x4BF):
    state = parser.message_states[address]
    assert state.ignore_alive and state.counter_fail == 0
    assert state.valid(START, bus_timeout=False)


def test_ev4_ccnc_wrapped_protocol_is_not_registered():
  parser = canfd_pt_parser()
  assert not {0x099, 0x09A, 0x363, 0x364} & set(parser.message_states)


def test_camera_0x2a3_keeps_32_byte_definition_and_is_not_turn_by_turn():
  parser = canfd_pt_parser()
  msg = parser.dbc.name_to_msg["CAM_0x2a3"]
  assert msg.size == 32 and msg.address == 0x2A3
  assert "COUNTER" in msg.sigs and "CHECKSUM" in msg.sigs
  assert not any("TBT" in name or "TURN" in name for name in msg.sigs)


def test_stub_definition_decodes_selected_route_turn():
  parser = navi_parser()
  parser.update([(START, [stub(1234, STUB_PATH_INDEX=9, STUB_SUB_PATH_FLAGS=0, STUB_ROAD_ATTR=0x8B,
                                STUB_TURN_ANGLE=-90.0, STUB_LANE_FOW=0x21)])])
  vl = parser.vl["NEW_MSG_4BF"]
  assert (vl["STUB_OFFSET"], vl["STUB_PATH_INDEX"], vl["STUB_BRANCH_TYPE"]) == (1234, 9, 0xA9)
  assert (vl["STUB_ROAD_ATTR"], vl["STUB_TURN_ANGLE"], vl["STUB_LANE_FOW"]) == (0x8B, -90.0, 0x21)


def test_recorded_ev6_selected_route_frames_decode():
  # Bytes copied from an EV6 log (bus 0): route state 1 segment, its
  # selected-route stub (attr bit 3, straight ahead) and the trailing padding.
  parser = navi_parser()
  parser.update([(START, [(0x4B9, bytes.fromhex("d007410324100000"), 0),
                          (0x4BF, bytes.fromhex("d00701a98b002403"), 0), (0x4BF, b"\xff" * 8, 0)])])
  stub_all = parser.vl_all["NEW_MSG_4BF"]
  assert stub_all["STUB_OFFSET"] == [2000, 8191] and stub_all["STUB_ROAD_ATTR"] == [0x8B, 0xFF]
  assert stub_all["STUB_PATH_INDEX"] == [8, 63] and stub_all["STUB_TURN_ANGLE"][0] == 0.0
  # vl keeps only the padding, which is why consumers must read vl_all.
  assert parser.vl["NEW_MSG_4BF"]["STUB_BRANCH_TYPE"] == 0xFF
  segment = parser.vl["NEW_MSG_4B9"]
  assert (segment["SEGMENT_FOW"], segment["SEGMENT_LANE_COUNT"]) == (4, 2)


def test_lane_fields_do_not_change_segment_bytes():
  parser = navi_parser()
  data = bytes.fromhex("0000808a32300100")
  parser.update([(START, [(0x4B9, data, 0)])])
  vl = parser.vl["NEW_MSG_4B9"]
  assert [int(vl[f"BYTE_{i + 1}"]) for i in range(8)] == list(data)
  assert (vl["SEGMENT_FOW"], vl["SEGMENT_LANE_COUNT"]) == (data[4] & 0xF, data[4] >> 4)


def test_map_lane_count_is_read_from_position():
  parser = navi_parser()
  frame = CANPacker(DBC).make_can_msg("NEW_MSG_4B4", 0, {"POS_OFFSET": 100, "POS_RANGE_AVG_SPEED": 0, "MAP_LANE_COUNT": 3})
  parser.update([(START, [frame])])
  vl = parser.vl["NEW_MSG_4B4"]
  assert (vl["POS_OFFSET"], vl["POS_RANGE_AVG_SPEED"], vl["MAP_LANE_COUNT"]) == (100, 0, 3)
  assert (frame[1][6] >> 2) & 0xF == 3


def test_generated_dbc_matches_generator_source(tmp_path):
  generator_dir = os.path.join(DBC_PATH, "generator")
  sys.path.insert(0, generator_dir)
  try:
    import generator
  finally:
    sys.path.remove(generator_dir)
  generator.create_dbc(os.path.join(generator_dir, "hyundai"), "hyundai_canfd.dbc", str(tmp_path))
  with open(tmp_path / f"{DBC}.dbc", encoding="utf-8") as expected, open(os.path.join(DBC_PATH, f"{DBC}.dbc"), encoding="utf-8") as actual:
    assert expected.read() == actual.read()
