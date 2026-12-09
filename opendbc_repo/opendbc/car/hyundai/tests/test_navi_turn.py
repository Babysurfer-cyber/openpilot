"""EV6 legacy ADASIS turn hints: selected-route gating, MPP isolation, bursts and distance anchors."""

import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.navi_turn import (
  COMPOUND_M, MAX_OFFSET_M, PASSED_HOLD_M, ROUTE_MPP, ROUTE_RESET, ROUTE_SELECTED, ROUTE_UNKNOWN, NaviTurn,
)

DBC = "hyundai_canfd_generated"
NAVI = ("NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BF")
SEC = 1_000_000_000
PACKER = CANPacker(DBC)
PADDING = (0x4B9, b"\xff" * 8, 0)
STUB_PADDING = (0x4BF, b"\xff" * 8, 0)


def segment(route=ROUTE_SELECTED, path=8, offset=2000, lanes=2, fow=4):
  raw = offset | path << 13 | route << 22 | fow << 32 | lanes << 36
  return (0x4B9, raw.to_bytes(8, "little"), 0)


def stub(offset=300, angle=-90.0, path=8, on_route=True, branch=0xA9, sub=0):
  return PACKER.make_can_msg("NEW_MSG_4BF", 0, {
    "STUB_OFFSET": offset, "STUB_PATH_INDEX": path, "STUB_SUB_PATH_FLAGS": sub, "STUB_BRANCH_TYPE": branch,
    "STUB_ROAD_ATTR": 0x83 | (0x08 if on_route else 0), "STUB_TURN_ANGLE": angle,
  })


def position(offset=8, average=0, lanes=2):
  return PACKER.make_can_msg("NEW_MSG_4B4", 0, {"POS_OFFSET": offset, "POS_RANGE_AVG_SPEED": average, "MAP_LANE_COUNT": lanes})


class Rig:
  def __init__(self):
    self.parser = CANParser(DBC, [(name, math.nan) for name in NAVI], 0)
    for name in NAVI:
      self.parser.message_states[self.parser.dbc.name_to_msg[name].address].enforce_size = True
    self.turn = NaviTurn()
    self.t = 10 * SEC
    self.distance = 100.0
    self.position = True
    self.result = None

  def step(self, frames=(), *, dt=0.1, move=0.0, hda=True, link=5, tbt=False, reverse=False, batches=None):
    self.t += int(dt * SEC)
    self.distance += move
    pos = [position()] if self.position else []
    if batches is None:
      batches = [(self.t, [*frames, *pos])]
    self.parser.update(batches)
    self.parser._last_update_nanos = self.t
    self.result = self.turn.update(self.parser, self.distance, hda_fresh=hda, link_class=link, tbt_present=tbt, reverse=reverse)
    return self.result

  def wait(self, seconds, **kw):
    for _ in range(round(seconds / 0.1)):
      self.step(**kw)
    return self.result

  def route(self, path=8):
    self.step([segment(path=path)])
    return self


def armed(offset=300, angle=-90.0):
  rig = Rig().route()
  rig.step([stub(offset, angle)])
  rig.wait(1.0)
  return rig


# --- selected-route gates ---

def test_selected_route_left_turn_is_published_with_dead_reckoned_distance():
  rig = armed(300, -90.0)
  assert rig.result == (1, pytest.approx(300.0))
  rig.step(move=20.0)
  assert rig.result == (1, pytest.approx(280.0))
  assert rig.turn.output.route_active and rig.turn.output.route_state == ROUTE_SELECTED


def test_positive_angle_is_right_turn():
  assert armed(300, 90.0).result == (2, pytest.approx(300.0))


def test_mpp_stub_never_becomes_a_turn_and_is_reported_as_diagnostics_only():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP)])
  rig.step([stub(400, 101.25, on_route=False)])
  assert rig.wait(3.0) is None
  out = rig.turn.output
  assert out.turn_info == 0 and not out.route_active and out.route_state == ROUTE_MPP
  assert (out.mpp_turn_info, out.mpp_path, out.mpp_valid) == (2, 8, True)
  assert out.mpp_distance == pytest.approx(400.0) and out.mpp_angle == pytest.approx(101.25)
  assert out.mpp_age == pytest.approx(3.0, abs=0.11)


def test_mpp_diagnostics_expire_and_clear_on_route_change():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP)])
  rig.step([stub(400, 101.25, on_route=False)])
  rig.wait(10.2)
  assert not rig.turn.output.mpp_valid
  rig.step([segment(route=ROUTE_RESET, path=0)])
  assert rig.turn.output.mpp_turn_info == 0 and rig.turn.output.mpp_age == -1.0


def test_mpp_stub_with_route_bit_but_no_selected_route_is_ignored():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP)])
  rig.step([stub(300, -90.0, on_route=True)])
  assert rig.wait(2.0) is None and rig.turn.output.mpp_turn_info == 0


def test_stub_without_any_route_segment_is_ignored():
  rig = Rig()
  rig.step([stub(300, -90.0)])
  assert rig.wait(2.0) is None


def test_off_route_stub_on_selected_path_ends_the_route():
  rig = armed()
  rig.step([stub(500, 90.0, on_route=False)])
  assert rig.result is None and not rig.turn.output.route_active
  rig.step([stub(600, 90.0)])
  assert rig.wait(2.0) is None


@pytest.mark.parametrize("frame", [stub(path=9), stub(branch=0x49), stub(sub=1)])
def test_other_path_branch_type_or_sub_path_is_ignored(frame):
  rig = Rig().route()
  rig.step([frame])
  assert rig.wait(2.0) is None


@pytest.mark.parametrize("angle,side", [(-45.0, 1), (45.0, 2), (-135.0, 1), (135.0, 2)])
def test_angle_boundaries_are_city_turns(angle, side):
  assert armed(300, angle).result[0] == side


@pytest.mark.parametrize("angle", [0.0, 30.9375, -43.59375, 136.40625, -151.875, 178.59375])
def test_bends_forks_and_u_turns_are_not_city_turns(angle):
  assert armed(300, angle).result is None


@pytest.mark.parametrize("offset,published", [(0, False), (1, True), (MAX_OFFSET_M, True), (2001, False), (8191, False)])
def test_offset_window(offset, published):
  assert (armed(offset).result is not None) == published


def test_turn_waits_one_second_for_neighboring_stubs():
  rig = Rig().route()
  rig.step([stub(300)])
  assert rig.wait(0.8) is None
  assert rig.wait(0.2) == (1, pytest.approx(300.0))


def test_contradictory_direction_at_same_point_blocks_it():
  rig = Rig().route()
  rig.step([stub(300, -90.0)])
  rig.step([stub(305, 90.0)])
  assert rig.wait(2.0) is None


def test_compound_junction_or_u_turn_pair_is_not_two_turns():
  rig = Rig().route()
  rig.step([stub(300, -90.0)])
  rig.step([stub(300 + COMPOUND_M - 5, -90.0)])
  assert rig.wait(2.0) is None
  assert all(point["side"] == 0 for point in rig.turn.points)


def test_opposite_turns_far_apart_stay_independent():
  rig = Rig().route()
  rig.step([stub(300, -90.0), stub(450, 90.0)])
  assert rig.wait(1.0) == (1, pytest.approx(300.0))


def test_repeated_frame_does_not_move_target():
  rig = Rig().route()
  rig.step([stub(300)])
  rig.step(move=40.0)
  rig.step([stub(300 - 40 + 3)])  # re-sent from the new position, within the same-point window
  rig.wait(1.0)
  assert rig.result == (1, pytest.approx(260.0))
  assert len(rig.turn.points) == 1


def test_cached_receipts_are_never_reapplied_at_a_new_position():
  rig = Rig().route()
  rig.step([stub(300)])
  rig.distance += 50.0
  rig.turn.update(rig.parser, rig.distance, hda_fresh=True, link_class=5)  # same parser state again
  rig.step()
  assert [p["target"] for p in rig.turn.points] == [pytest.approx(100.0 + 300.0)]


# --- padding, cancel and reroute ---

def test_segment_padding_keeps_route_without_renewing_it():
  rig = armed()
  route_time = rig.turn.route_time
  rig.step([PADDING, PADDING, PADDING])
  assert rig.result is not None and rig.turn.route_time == route_time
  assert rig.turn.output.route_state == ROUTE_SELECTED


def test_real_cancel_clears_immediately():
  rig = armed()
  assert rig.step([segment(route=ROUTE_RESET, path=0)]) is None
  assert rig.turn.points == [] and rig.turn.output.route_state == ROUTE_RESET


def test_reroute_to_a_new_path_clears_old_candidates():
  rig = armed()
  rig.step([segment(path=9)])
  assert rig.result is None and rig.turn.points == []
  rig.step([stub(300, 90.0, path=8)])
  assert rig.wait(2.0) is None
  rig.step([stub(250, 90.0, path=9)])
  assert rig.wait(1.0) == (2, pytest.approx(250.0))


def test_route_expires_without_segment_updates():
  rig = armed(1500)
  rig.turn.route_time -= 600 * SEC + 1
  assert rig.step() is None and rig.turn.path is None


def test_burst_route_and_stub_survive_trailing_padding():
  # Recorded EV6 order: a SEGMENT triplet, then its stubs, then all-FF padding.
  rig = Rig()
  t = rig.t
  rig.step(batches=[(t + 10_000_000, [segment()]),
                    (t + 50_000_000, [segment(), stub(300), STUB_PADDING, PADDING, position()])])
  assert rig.parser.vl["NEW_MSG_4BF"]["STUB_BRANCH_TYPE"] == 0xFF
  assert rig.wait(1.0) == (1, pytest.approx(300.0))


def test_stub_sharing_the_route_start_receipt_is_discarded():
  # Cross-message order inside one receipt is unknown: such a stub may belong
  # to the previous horizon. Its triplet copies in later receipts still count.
  rig = Rig()
  rig.step([segment(), stub(300)])
  assert rig.turn.points == []
  rig.step([stub(300)])
  assert rig.wait(1.0) == (1, pytest.approx(300.0))


def test_cancel_inside_a_burst_is_not_lost_behind_padding():
  rig = armed()
  rig.step([segment(route=ROUTE_RESET, path=0), PADDING, PADDING])
  assert rig.result is None and rig.turn.path is None and rig.turn.points == []


def test_stub_at_the_reset_receipt_is_discarded():
  rig = armed()
  rig.step([stub(500, 90.0), segment(path=9)])
  assert rig.turn.points == []


def test_burst_over_several_receipts_keeps_receive_order():
  rig = armed()
  t = rig.t
  rig.step(batches=[(t + 10_000_000, [segment(route=ROUTE_RESET, path=0)]),
                    (t + 20_000_000, [segment(path=8)]), (t + 30_000_000, [stub(700, 90.0), position()])])
  rig.wait(1.0)
  assert rig.result == (2, pytest.approx(700.0))


def test_unalignable_burst_clears_turns():
  rig = armed()
  rig.parser.vl_all[0x4BF]["STUB_OFFSET"].append(300.0)  # values without a matching receipt
  rig.turn.update(rig.parser, rig.distance, hda_fresh=True, link_class=5)
  assert rig.turn.points == [] and rig.turn.path is None
  assert rig.turn.output.route_state == ROUTE_UNKNOWN


# --- distance anchors ---

def test_passed_turn_holds_to_minus_35m_then_drops_and_never_rearms():
  rig = armed(30)
  rig.step(move=30.0)
  assert rig.result == (1, pytest.approx(0.0))
  rig.step(move=PASSED_HOLD_M - 1)
  assert rig.result == (1, pytest.approx(-(PASSED_HOLD_M - 1)))
  rig.step(move=1.0)
  assert rig.result is None and rig.turn.points == []
  assert rig.wait(3.0, move=0.0) is None


def test_passed_turn_hold_ends_after_8_seconds_at_standstill():
  rig = armed(10)
  rig.step(move=12.0)
  assert rig.result[1] < 0
  assert rig.wait(7.8) is not None
  assert rig.wait(0.3) is None


def test_standstill_jitter_does_not_reset_or_move_targets():
  rig = armed(300)
  rig.step(move=-0.3)
  rig.step(move=0.2)
  assert rig.result == (1, pytest.approx(300.0))


def test_odometer_reset_clears_route_and_points():
  rig = armed(300)
  assert rig.step(move=-5.0) is None
  assert rig.turn.points == [] and rig.turn.path is None


def test_reverse_drops_points_but_keeps_selected_route():
  rig = armed(300)
  assert rig.step(move=2.0, reverse=True) is None
  assert rig.turn.points == [] and rig.turn.path == 8
  rig.step([stub(200, 90.0)])
  assert rig.wait(1.0) == (2, pytest.approx(200.0))


# --- freshness and ownership ---

def test_stale_position_stream_withdraws_turn():
  rig = armed()
  rig.position = False
  assert rig.wait(1.1) is None
  assert rig.turn.points == [] and not rig.turn.output.route_active


@pytest.mark.parametrize("frame", [position(offset=8191), position(average=511), position(average=510)])
def test_invalid_position_is_not_live(frame):
  rig = armed()
  rig.position = False
  assert rig.step([frame]) is None


def test_stale_hda_withdraws_turn():
  rig = armed()
  assert rig.step(hda=False) is None


@pytest.mark.parametrize("link", [1, 2, 3, 4, 6, 7, -1])
def test_motorway_ic_jc_and_unknown_road_class_publish_nothing(link):
  rig = armed()
  assert rig.step(link=link) is None
  assert rig.step(link=5) is not None


def test_explicit_tbt_owns_guidance_even_after_it_stops():
  rig = armed()
  assert rig.step(tbt=True) is None
  rig.step([stub(500, 90.0)])
  assert rig.wait(2.0) is None
  assert not rig.turn.output.route_active


def test_non_finite_odometer_clears():
  rig = armed()
  rig.turn.update(rig.parser, math.nan, hda_fresh=True, link_class=5)
  assert rig.turn.points == []


# --- lane diagnostics (read-only) ---

@pytest.mark.parametrize("lanes,valid", [(0, False), (1, True), (4, True), (14, True), (15, False)])
def test_map_lane_count_validity(lanes, valid):
  rig = Rig()
  rig.position = False
  rig.step([position(lanes=lanes)])
  assert rig.turn.output.map_lane_count_valid == valid


def test_map_lane_count_requires_live_position():
  rig = Rig()
  rig.position = False
  rig.step([position(lanes=3)])
  rig.wait(1.1)
  assert not rig.turn.output.map_lane_count_valid and rig.turn.output.map_lane_count == 0


def test_segment_lane_fields_reject_reset_padding_and_unknown():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP, lanes=3, fow=5)])
  out = rig.turn.output
  assert (out.segment_lane_count, out.segment_fow, out.segment_lane_valid) == (3, 5, True)
  rig.step([PADDING])
  assert rig.turn.output.segment_lane_valid and rig.turn.output.segment_lane_count == 3
  rig.step([segment(route=ROUTE_RESET, path=0, lanes=3)])
  assert not rig.turn.output.segment_lane_valid
  rig.step([segment(route=ROUTE_MPP, lanes=0)])
  assert not rig.turn.output.segment_lane_valid


# --- CarState integration ---

def car_state_with(rig):
  cs = CarState.__new__(CarState)
  cs.navi_turn = rig.turn
  cs.totalDistance = rig.distance
  return cs


def test_car_state_publishes_turn_only_with_valid_hda_and_never_touches_speed_fields():
  rig = armed()
  cs = car_state_with(rig)
  ret = structs.CarState.new_message(navDataValid=True, navLinkClass=5, speedLimit=50, navCameraDistance=120,
                                     speedLimitDistance=80, gearShifter=structs.CarState.GearShifter.drive)
  before = {k: v for k, v in ret.to_dict().items() if not k.startswith("vehicleNavi")}
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert (ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnSource) == (1, 2)
  assert ret.vehicleNaviTurnDistance == pytest.approx(300.0)
  assert ret.vehicleNaviRouteActive and ret.vehicleNaviRoutePathIndex == 8
  assert {k: v for k, v in ret.to_dict().items() if not k.startswith("vehicleNavi")} == before

  ret = structs.CarState.new_message(navDataValid=False, navLinkClass=5)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert (ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnSource) == (0, 0)


def test_car_state_reverse_gear_drops_points():
  rig = armed()
  cs = car_state_with(rig)
  ret = structs.CarState.new_message(navDataValid=True, navLinkClass=5, gearShifter=structs.CarState.GearShifter.reverse)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert ret.vehicleNaviTurnInfo == 0 and rig.turn.points == []
