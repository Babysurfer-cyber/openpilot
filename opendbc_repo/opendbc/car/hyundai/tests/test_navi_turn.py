"""EV6 legacy ADASIS turn hints: selected-route gating, MPP isolation, bursts and distance anchors."""

import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.navi_turn import (
  COMPOUND_M, CURVE_HOLD_M, FORK_KIND_EXIT, FORK_KIND_SPLIT, FORK_LEFT, FORK_RIGHT, MAX_OFFSET_M, MAX_PUBLISHED_CURVES,
  MISSED_EXIT_M, PASSED_HOLD_M, ROUTE_MPP, ROUTE_RESET, ROUTE_SELECTED, ROUTE_UNKNOWN, NaviTurn, classify_branch,
  curve_radius, curve_span, curve_staircase,
)

DBC = "hyundai_canfd_generated"
NAVI = ("NEW_MSG_4B4", "NEW_MSG_4B9", "NEW_MSG_4BA", "NEW_MSG_4BF")
SEC = 1_000_000_000
PACKER = CANPacker(DBC)
PADDING = (0x4B9, b"\xff" * 8, 0)
STUB_PADDING = (0x4BF, b"\xff" * 8, 0)


def segment(route=ROUTE_SELECTED, path=8, offset=2000, lanes=2, fow=4):
  raw = offset | path << 13 | route << 22 | fow << 32 | lanes << 36
  return (0x4B9, raw.to_bytes(8, "little"), 0)


def stub(offset=300, angle=-90.0, path=8, on_route=True, branch=0xA9, sub=0, lane_fow=0):
  return PACKER.make_can_msg("NEW_MSG_4BF", 0, {
    "STUB_OFFSET": offset, "STUB_PATH_INDEX": path, "STUB_SUB_PATH_FLAGS": sub, "STUB_BRANCH_TYPE": branch,
    "STUB_ROAD_ATTR": 0x83 | (0x08 if on_route else 0), "STUB_TURN_ANGLE": angle, "STUB_LANE_FOW": lane_fow,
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


# --- highway exits and forks (selected route, motorway/IC/JC links) ---
# A junction sends the route branch (sub-path 0, type 0xA9, route bit) and ~0.5 s later one frame per
# other branch (sub-path flags 1, type 0x49 a branch the car could take). LANE_FOW: lanes << 4 | form of way,
# form of way 2 = motorway main carriageway.
MAIN3, MAIN2, RAMP1 = 0x32, 0x22, 0x15
MOTORWAY = 1


def other(offset, angle, lane_fow, branch=0x49, path=8):
  return stub(offset, angle, path=path, on_route=False, branch=branch, sub=1, lane_fow=lane_fow)


def junction(rig, offset, route, others, *, link=MOTORWAY):
  """Route frame, the other branches 0.5 s later, then the 1 s publish delay."""
  angle, lane_fow = route
  rig.step([stub(offset, angle, lane_fow=lane_fow)], link=link)
  rig.wait(0.5, link=link)
  rig.step([other(offset, a, lf) for a, lf in others], link=link)
  rig.wait(1.0, link=link)
  return rig


def fork(rig):
  out = rig.turn.output
  return out.fork_info, out.fork_kind, round(out.fork_distance), out.fork_lane_count


def test_exit_to_the_right_is_published_as_fork_right_with_its_lanes():
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [(0.0, MAIN3)])
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, 1980, 1)
  # The hint is the only output: no city turn on a motorway link.
  assert rig.result is None and rig.turn.output.turn_info == 0
  rig.step(move=500.0, link=MOTORWAY)
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, 1480, 1)


def test_motorway_split_to_the_left_is_a_split_not_an_exit():
  rig = junction(Rig().route(), 1990, (-8.4375, MAIN2), [(8.4375, MAIN2)])
  assert fork(rig) == (FORK_LEFT, FORK_KIND_SPLIT, 1990, 2)


def test_ramp_split_after_an_exit_is_a_split():
  rig = junction(Rig().route(), 200, (11.25, 0x25), [(-5.625, 0x15)], link=2)
  assert fork(rig)[:2] == (FORK_RIGHT, FORK_KIND_SPLIT)


def test_passing_an_exit_on_the_main_carriageway_gives_no_hint():
  rig = junction(Rig().route(), 1980, (0.0, MAIN3), [(16.875, RAMP1)])
  assert fork(rig) == (0, 0, 0, 0)
  assert rig.turn.branches  # the junction is known, it just has no side to take


def test_passed_junction_on_the_main_road_does_not_hide_the_next_exit():
  rig = Rig().route()
  rig.step([stub(800, 0.0, lane_fow=MAIN3), stub(1900, 19.6875, lane_fow=RAMP1)], link=MOTORWAY)
  rig.wait(0.5, link=MOTORWAY)
  rig.step([other(800, 16.875, RAMP1), other(1900, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(1.0, link=MOTORWAY)
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, 1900, 1)


@pytest.mark.parametrize("branch", [0x01, 0x21, 0xA9])
def test_merging_links_and_motorway_end_frames_are_not_other_branches(branch):
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [])
  rig.step([other(1980, 0.0, MAIN3, branch=branch)], link=MOTORWAY)
  rig.wait(1.0, link=MOTORWAY)
  assert fork(rig) == (0, 0, 0, 0)


def test_side_roads_at_45_degrees_or_more_are_not_fork_branches():
  rig = junction(Rig().route(), 1000, (0.0, RAMP1), [(50.625, 0x14), (-45.0, 0x14)])
  assert fork(rig) == (0, 0, 0, 0)


def test_route_branch_too_close_to_the_other_branch_has_no_side():
  rig = junction(Rig().route(), 1000, (2.8125, 0x25), [(0.0, MAIN2)])
  assert fork(rig) == (0, 0, 0, 0)


def test_two_route_directions_at_one_junction_block_it():
  rig = Rig().route()
  rig.step([stub(1500, 16.875, lane_fow=RAMP1)], link=MOTORWAY)
  rig.step([stub(1500, -16.875, lane_fow=RAMP1)], link=MOTORWAY)
  rig.step([other(1500, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(1.5, link=MOTORWAY)
  assert fork(rig) == (0, 0, 0, 0)


def test_repeated_route_frame_does_not_move_the_junction():
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [(0.0, MAIN3)])
  rig.step(move=100.0, link=MOTORWAY)
  rig.step([stub(1880 + 5, 16.875, lane_fow=RAMP1)], link=MOTORWAY)
  assert fork(rig)[2] == 1880


def test_other_branch_without_a_route_frame_or_on_another_path_says_nothing():
  rig = Rig().route()
  rig.step([other(1500, 0.0, MAIN3), other(1600, 0.0, MAIN3, path=9)], link=MOTORWAY)
  rig.wait(2.0, link=MOTORWAY)
  assert fork(rig) == (0, 0, 0, 0) and rig.turn.branches == []
  rig = junction(Rig().route(), 1500, (16.875, RAMP1), [])
  rig.step([other(1500, 0.0, MAIN3, path=9)], link=MOTORWAY)
  rig.wait(1.0, link=MOTORWAY)
  assert fork(rig) == (0, 0, 0, 0)


def test_other_branch_frames_never_end_the_route_or_its_city_turns():
  rig = armed(300, -90.0)
  rig.step([other(300, 10.0, MAIN2)])
  assert rig.result == (1, pytest.approx(300.0))
  assert rig.turn.output.route_active


def test_fork_waits_one_second_for_the_other_branches():
  rig = Rig().route()
  rig.step([stub(1980, 16.875, lane_fow=RAMP1)], link=MOTORWAY)
  rig.step([other(1980, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(0.8, link=MOTORWAY)
  assert fork(rig)[0] == 0
  rig.wait(0.2, link=MOTORWAY)
  assert fork(rig)[0] == FORK_RIGHT


@pytest.mark.parametrize("link", [0, 5, 4, 6, 7, -1])
def test_fork_is_published_only_on_motorway_ic_and_jc_links(link):
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [(0.0, MAIN3)], link=link)
  assert fork(rig)[0] == 0
  rig.step(link=3)
  assert fork(rig)[0] == FORK_RIGHT


def test_fork_holds_to_minus_35m_then_drops_and_never_rearms():
  rig = junction(Rig().route(), 100, (16.875, RAMP1), [(0.0, MAIN3)])
  rig.step(move=100.0 + PASSED_HOLD_M - 1.0, link=MOTORWAY)
  assert fork(rig)[:3] == (FORK_RIGHT, FORK_KIND_EXIT, -34)
  rig.step(move=2.0, link=MOTORWAY)
  assert fork(rig)[0] == 0
  rig.step([stub(5, 16.875, lane_fow=RAMP1)], link=MOTORWAY)
  rig.wait(2.0, link=MOTORWAY)
  assert fork(rig)[0] == 0


@pytest.mark.parametrize("cancel", ["reset", "new_path", "off_route", "reverse", "tbt", "hda", "position"])
def test_route_change_or_lost_stream_clears_the_fork(cancel):
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [(0.0, MAIN3)])
  assert fork(rig)[0] == FORK_RIGHT
  if cancel == "reset":
    rig.step([segment(route=ROUTE_RESET, path=0)], link=MOTORWAY)
  elif cancel == "new_path":
    rig.step([segment(path=9)], link=MOTORWAY)
  elif cancel == "off_route":
    rig.step([stub(500, 0.0, on_route=False)], link=MOTORWAY)
  elif cancel == "reverse":
    rig.step(link=MOTORWAY, reverse=True)
  elif cancel == "tbt":
    rig.step(link=MOTORWAY, tbt=True)
  elif cancel == "hda":
    rig.step(link=MOTORWAY, hda=False)
  else:
    rig.position = False
    rig.wait(1.2, link=MOTORWAY)
  assert fork(rig)[0] == 0
  rig.position = True
  rig.wait(1.5, link=MOTORWAY)
  assert fork(rig)[0] == 0  # nothing is restored without a new junction pair


def test_unknown_lane_codes_publish_no_lane_count():
  rig = junction(Rig().route(), 1980, (16.875, 0x05), [(0.0, MAIN3)])
  assert fork(rig) == (FORK_RIGHT, FORK_KIND_EXIT, 1980, 0)


def test_mpp_junction_pairs_are_never_forks():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP)], link=MOTORWAY)
  rig.step([stub(1980, 16.875, on_route=False, lane_fow=RAMP1)], link=MOTORWAY)
  rig.step([other(1980, 0.0, MAIN3)], link=MOTORWAY)
  rig.wait(2.0, link=MOTORWAY)
  assert fork(rig) == (0, 0, 0, 0) and rig.turn.branches == []


@pytest.mark.parametrize(("route", "others", "expected"), [
  ((16.875, 1, 5), [(0.0, 3, 2)], (FORK_RIGHT, FORK_KIND_EXIT)),
  ((-16.875, 1, 5), [(0.0, 3, 2)], (FORK_LEFT, FORK_KIND_EXIT)),
  ((-8.4375, 2, 2), [(8.4375, 2, 2)], (FORK_LEFT, FORK_KIND_SPLIT)),
  ((0.0, 3, 2), [(16.875, 1, 5)], (0, 0)),           # main road past an exit
  ((0.0, 3, 2), [(16.875, 1, 5), (-12.0, 1, 5)], (0, 0)),
  ((5.625, 2, 5), [(0.0, 3, 2), (11.25, 1, 5)], (0, 0)),  # route between two branches
  ((16.875, 1, 5), [], (0, 0)),
  (None, [(0.0, 3, 2)], (0, 0)),
])
def test_classify_branch(route, others, expected):
  assert classify_branch(route, others) == expected


def test_car_state_copies_the_fork_fields():
  rig = junction(Rig().route(), 1980, (16.875, RAMP1), [(0.0, MAIN3)])
  cs = car_state_with(rig)
  ret = structs.CarState.new_message(navDataValid=True, navLinkClass=MOTORWAY, gearShifter=structs.CarState.GearShifter.drive)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert (ret.vehicleNaviForkInfo, ret.vehicleNaviForkKind, ret.vehicleNaviForkLaneCount) == (FORK_RIGHT, FORK_KIND_EXIT, 1)
  assert ret.vehicleNaviForkDistance == pytest.approx(1980.0)
  assert (ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnSource) == (0, 0)
  ret = structs.CarState.new_message(navDataValid=False, navLinkClass=MOTORWAY)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert (ret.vehicleNaviForkInfo, ret.vehicleNaviForkKind, ret.vehicleNaviForkDistance) == (0, 0, 0.0)


# --- curvature profile (0x4BA PROFILE SHORT, type 1) of the selected route ---
# VALUE_0 0..511 right, 512..1022 left (s = value - 1024), radius ~3.6 m * (512 - |s|) (EV6 log fit).

def profile(offset=300, value=480, path=8, ptype=1, span_field=5):
  return PACKER.make_can_msg("NEW_MSG_4BA", 0, {
    "PROSHORT_OFFSET": offset, "PROSHORT_PATH_INDEX": path, "PROSHORT_DISTANCE": span_field,
    "PROSHORT_VALUE_0": value, "PROSHORT_PROFILE_TYPE": ptype,
  })


def curves(rig):
  out = rig.turn.output
  return [(round(d, 1), round(r, 1)) for d, r in zip(out.curve_distances, out.curve_radii, strict=True)]


@pytest.mark.parametrize(("value", "radius"), [
  (0, 1843.2), (384, 460.8), (480, 115.2), (511, 3.6),
  (1022, -1836.0), (544, -115.2), (513, -3.6), (512, -3.6),  # 512 is the tightest left code
  (1023, None),
])
def test_curve_radius(value, radius):
  assert curve_radius(value) == (pytest.approx(radius) if radius is not None else None)


@pytest.mark.parametrize(("field", "span"), [(5, 10.0), (20, 40.0), (95, 190.0), (120, 240.0), (1023, 2046.0),
                                             (0, CURVE_HOLD_M)])
def test_curve_span(field, span):
  assert curve_span(field) == span


def test_selected_route_curve_is_published_with_dead_reckoned_distance():
  rig = Rig().route()
  rig.step([profile(300, 480)])
  assert rig.turn.output.curve_valid and curves(rig) == [(300.0, 115.2)]
  rig.step(move=20.0)
  assert curves(rig) == [(280.0, 115.2)]
  rig.step([profile(400, 544)])
  assert curves(rig) == [(280.0, 115.2)]  # a further, equally tight left curve adds no lower speed
  rig.step([profile(500, 1000)])
  assert curves(rig) == [(280.0, 115.2)]


def test_further_tighter_curve_follows_a_gentler_nearer_one():
  rig = Rig().route()
  rig.step([profile(200, 384)])
  rig.step([profile(600, 1024 - 488)])
  rig.step([profile(900, 100)])
  assert curves(rig) == [(200.0, 460.8), (600.0, -86.4)]


@pytest.mark.parametrize("frame", [profile(path=9), profile(ptype=16), profile(value=1023), profile(offset=2001),
                                   profile(offset=8191)])
def test_other_path_type_invalid_value_or_offset_is_ignored(frame):
  rig = Rig().route()
  rig.step([frame])
  assert rig.turn.output.curve_valid and curves(rig) == [] and rig.turn.curves == []


def test_mpp_profile_is_never_a_curve():
  rig = Rig()
  rig.step([segment(route=ROUTE_MPP)])
  rig.step([profile(300, 480)])
  assert not rig.turn.output.curve_valid and curves(rig) == [] and rig.turn.curves == []


def test_profile_without_any_route_segment_is_ignored():
  rig = Rig()
  rig.step([profile(300, 480)])
  assert not rig.turn.output.curve_valid and rig.turn.curves == []


def test_repeated_point_takes_its_latest_value_without_a_duplicate():
  rig = Rig().route()
  rig.step([profile(300, 384)])
  rig.step([profile(299, 480, span_field=40)], move=0.5)
  assert len(rig.turn.curves) == 1 and curves(rig) == [(299.5, 115.2)]
  assert rig.turn.curves[0]["span"] == 80.0


def test_passed_point_holds_until_the_next_point():
  rig = Rig().route()
  rig.step([profile(50, 480, span_field=50)])
  rig.step([profile(150, 10, span_field=50)])
  rig.step(move=60.0)
  assert curves(rig) == [(-10.0, 115.2)]  # in the curve; the gentler point ahead needs no lower speed
  rig.step(move=100.0)
  assert curves(rig) == [(-10.0, 1807.2)]  # the next point replaced it
  assert len(rig.turn.curves) == 1


@pytest.mark.parametrize("span_field", [10, 20, 120])
def test_passed_point_holds_for_its_span(span_field):
  # An intersection point (20-40 m) stops limiting soon after the turn; a long curve (240 m) holds to its end.
  span = 2.0 * span_field
  rig = Rig().route()
  rig.step([profile(50, 480, span_field=span_field)])
  rig.step(move=50.0 + span)
  assert curves(rig) == [(-span, 115.2)]
  rig.step(move=1.0)
  assert curves(rig) == [] and rig.turn.curves == []


def test_passed_point_without_a_span_holds_for_curve_hold_m():
  rig = Rig().route()
  rig.step([profile(50, 480, span_field=0)])
  rig.step(move=50.0 + CURVE_HOLD_M)
  assert curves(rig) == [(-CURVE_HOLD_M, 115.2)]
  rig.step(move=1.0)
  assert curves(rig) == [] and rig.turn.curves == []


def test_span_ends_before_a_missing_next_point():
  # The point after a curve never arrives as a usable one (here an invalid value, which is dropped): the curve's
  # limit still ends with its span instead of reaching the next valid point.
  rig = Rig().route()
  for frame in (profile(50, 501, span_field=20), profile(90, 1023, span_field=60), profile(210, 10)):
    rig.step([frame])
  rig.step(move=95.0)
  assert curves(rig) == [(115.0, 1807.2)]


def test_a_re_sent_long_point_keeps_holding_past_an_earlier_short_one():
  # One long point (280 m) re-sent over the end of a run of short (10 m) ones: the curve holds to its end.
  rig = Rig().route()
  rig.step([profile(50, 384, span_field=5)])
  rig.step([profile(45, 480, span_field=140)])
  rig.step(move=70.0)
  assert curves(rig) == [(-25.0, 115.2)]
  rig.step(move=255.0)
  assert curves(rig) == [(-280.0, 115.2)]
  rig.step(move=1.0)
  assert curves(rig) == [] and rig.turn.curves == []


def test_overlapping_passed_points_each_hold_for_their_own_span():
  rig = Rig().route()
  rig.step([profile(40, 384, span_field=140)])  # gentle, 40..320 m
  rig.step([profile(50, 480, span_field=20)])  # tight, 50..90 m
  rig.step(move=60.0)
  assert curves(rig) == [(-20.0, 460.8), (-10.0, 115.2)]  # the tighter one sets the speed
  rig.step(move=40.0)
  assert curves(rig) == [(-60.0, 460.8)]


def test_staircase_merges_closest_neighbors_into_the_nearer_distance_with_the_tighter_radius():
  stairs = curve_staircase([(10.0 * i, 1000.0 - 10.0 * i) for i in range(40)], limit=MAX_PUBLISHED_CURVES)
  assert len(stairs) == MAX_PUBLISHED_CURVES
  assert [d for d, _ in stairs] == sorted(d for d, _ in stairs)
  assert stairs[-1][1] == 610.0  # the tightest radius always stays
  # Never less restrictive: every input point has a published entry at or before it that is at least as tight.
  for d, r in [(10.0 * i, 1000.0 - 10.0 * i) for i in range(40)]:
    assert any(sd <= d and abs(sr) <= abs(r) for sd, sr in stairs)
  assert curve_staircase([(5.0, -60.0), (50.0, 100.0), (80.0, -59.0)]) == [(5.0, -60.0), (80.0, -59.0)]


def test_long_curve_publishes_at_most_max_published_curves():
  rig = Rig().route()
  for i in range(40):
    rig.step([profile(100 + 10 * i, 100 + 10 * i)])
  assert len(curves(rig)) == MAX_PUBLISHED_CURVES
  assert curves(rig)[-1][1] == pytest.approx(3.6 * (512 - 490), abs=0.1)


def test_profile_before_a_reset_in_the_same_update_is_dropped():
  rig = Rig().route()
  t = rig.t
  rig.step(batches=[(t + 10_000_000, [profile(300, 480)]), (t + 20_000_000, [segment(route=ROUTE_RESET, path=0)]),
                    (t + 30_000_000, [segment(path=8)]), (t + 40_000_000, [profile(700, 470), position()])])
  assert rig.turn.output.curve_valid and curves(rig) == [(700.0, 151.2)]


def test_profile_at_the_route_start_receipt_is_discarded():
  rig = Rig()
  rig.step([segment(), profile(300, 480)])
  assert rig.turn.curves == []
  rig.step([profile(300, 480)])
  assert curves(rig) == [(300.0, 115.2)]


@pytest.mark.parametrize("cancel", ["reset", "new_path", "off_route", "reverse", "hda", "position"])
def test_route_change_or_lost_stream_clears_the_curves(cancel):
  rig = Rig().route()
  rig.step([profile(300, 480)])
  assert curves(rig) == [(300.0, 115.2)]
  if cancel == "reset":
    rig.step([segment(route=ROUTE_RESET, path=0)])
  elif cancel == "new_path":
    rig.step([segment(path=9)])
  elif cancel == "off_route":
    rig.step([stub(500, 0.0, on_route=False)])
  elif cancel == "reverse":
    rig.step(reverse=True)
  elif cancel == "hda":
    rig.step(hda=False)
  else:
    rig.position = False
    rig.wait(1.2)
  assert curves(rig) == [] and rig.turn.curves == []
  rig.position = True
  rig.wait(1.5)
  assert curves(rig) == []  # nothing is restored without new profile points


def test_explicit_tbt_does_not_drop_the_curves():
  rig = Rig().route()
  rig.step([profile(300, 480)])
  rig.step(tbt=True)
  assert rig.turn.output.curve_valid and curves(rig) == [(300.0, 115.2)]


def test_unalignable_profile_burst_drops_the_curves_only():
  rig = armed(300, -90.0)
  rig.step([profile(500, 480)])
  rig.parser.vl_all[0x4BA]["PROSHORT_OFFSET"].append(300.0)  # values without a matching receipt
  rig.turn.update(rig.parser, rig.distance, hda_fresh=True, link_class=5)
  assert rig.turn.curves == [] and rig.turn.points != [] and rig.turn.path == 8


def exit_with_ramp_curve(rig):
  """A route exit to the right at 100 m and a tight ramp curve 150 m behind it on the exit road."""
  junction(rig, 100, (16.875, RAMP1), [(0.0, MAIN3)])
  rig.step([profile(250, 488)], link=MOTORWAY)
  assert fork(rig)[:2] == (FORK_RIGHT, FORK_KIND_EXIT) and curves(rig) == [(250.0, 86.4)]
  return rig


def test_missed_exit_drops_the_exit_road_curves_until_the_route_changes():
  rig = exit_with_ramp_curve(Rig().route())
  rig.step(move=100.0 + MISSED_EXIT_M - 1.0, link=MOTORWAY)
  assert rig.turn.output.curve_valid and curves(rig) == [(121.0, 86.4)]
  rig.step(move=1.0, link=MOTORWAY)
  assert not rig.turn.output.curve_valid and curves(rig) == []
  rig.step([profile(300, 480)], link=MOTORWAY)
  assert curves(rig) == [] and rig.turn.curves == []
  rig.step([segment(route=ROUTE_RESET, path=0)], link=MOTORWAY)
  rig.step([segment(path=8)], link=MOTORWAY)
  rig.step([profile(300, 480)], link=MOTORWAY)
  assert rig.turn.output.curve_valid and curves(rig) == [(300.0, 115.2)]


@pytest.mark.parametrize("link", [2, 3, -1])
def test_taken_exit_or_unknown_link_keeps_the_exit_road_curves(link):
  rig = exit_with_ramp_curve(Rig().route())
  rig.step(move=100.0 + MISSED_EXIT_M + 2.0, link=link)
  assert rig.turn.output.curve_valid and curves(rig) == [(118.0, 86.4)]


def test_passed_split_on_the_motorway_keeps_the_curves():
  rig = junction(Rig().route(), 100, (-8.4375, MAIN2), [(8.4375, MAIN2)])
  rig.step([profile(250, 488)], link=MOTORWAY)
  assert fork(rig)[:2] == (FORK_LEFT, FORK_KIND_SPLIT)
  rig.step(move=100.0 + MISSED_EXIT_M + 2.0, link=MOTORWAY)
  assert rig.turn.output.curve_valid and curves(rig) == [(118.0, 86.4)]


def test_car_state_copies_the_curve_fields():
  rig = Rig().route()
  rig.step([profile(200, 384)])
  rig.step([profile(600, 1024 - 488)])
  cs = car_state_with(rig)
  ret = structs.CarState.new_message(navDataValid=True, navLinkClass=MOTORWAY, gearShifter=structs.CarState.GearShifter.drive)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert ret.vehicleNaviCurveValid
  assert list(ret.vehicleNaviCurveDistances) == pytest.approx([200.0, 600.0])
  assert list(ret.vehicleNaviCurveRadii) == pytest.approx([460.8, -86.4])
  ret = structs.CarState.new_message(navDataValid=False, navLinkClass=MOTORWAY)
  cs._update_vehicle_navi_turn(rig.parser, ret)
  assert not ret.vehicleNaviCurveValid and len(ret.vehicleNaviCurveDistances) == 0
