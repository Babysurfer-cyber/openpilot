"""ATC lane changes ("atc left/right") and the road's lane count: LaneNumber.atc_lane_gate.

The estimate is the one auto overtake uses (lane_number.py): stock navigation 0x4B4 MAP_LANE_COUNT bounds the road,
the camera numbers ego's lane from the left (lane 1: yellow ego-left line or the left road edge within one lane;
lane 2: exactly one lane on the left; a real lane is 2.5 m off the highway, 3.0 m on highway/IC/JC links).
Log 00000dbd (06:31, stock navigation): "atc right" on a road whose map count was 1; the ATC lane change toward the
right started and BSD canceled it.

Roads are the model's four lane lines and two road edges, lanes 3.5 m wide, ego centered.
"""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import CONFIRM_S
from openpilot.selfdrive.controls.tests.test_auto_overtake import LCS, WHITE_DASHED, YELLOW_SOLID, Rig, frames

P1 = ((-3.0, -1.75, 1.75, 5.25), (-2.75, 12.0))                  # lane 1, a lane on the right
P1_ALONE = ((-3.0, -1.75, 1.75, 2.75), (-2.75, 2.75))            # lane 1, nothing on the right
P2 = ((-5.25, -1.75, 1.75, 5.25), (-6.25, 12.0))                 # lane 2, a lane on the right
P2_LAST = ((-5.25, -1.75, 1.75, 2.75), (-6.25, 2.75))            # lane 2, nothing on the right
P4 = ((-5.25, -1.75, 1.75, 5.25), (-13.25, 12.0))                # three lanes on the left: not numbered


@pytest.fixture
def make(monkeypatch):
  def make(road, count, apply=0, left=WHITE_DASHED, **params):
    rig = Rig(monkeypatch, AutoOvertake=0, AtcLaneCountGate=apply, **params)
    rig.state.vEgo = rig.state.vEgoCluster = 15.
    rig.state.navLinkClass = 0
    on_road(rig, road, count, left)
    rig.step(100)  # DesireHelper reads its parameters every 100 frames
    return rig
  return make


def on_road(rig, road, count, left=WHITE_DASHED):
  rig.geometry(*road)
  rig.state.leftLaneLine = YELLOW_SOLID if road in (P1, P1_ALONE) else left
  rig.state.vehicleNaviMapLaneCount, rig.state.vehicleNaviMapLaneCountValid = count, count > 0


def gate(rig, side):
  return rig.helper.lane_context.lanes.atc_lane_gate(side)


def guide(rig, side, dist=150, atc_type=None, vehicle_navi=True):
  rig.carrot.atcType = atc_type or f"atc {side}"
  rig.carrot.xTurnInfo = 1 if side == 'left' else 2
  rig.carrot.xDistToTurn = dist
  rig.carrot.vehicleNaviAtcActive = vehicle_navi


# ───────────────────────── the table ─────────────────────────

@pytest.mark.parametrize('road, count, left, right', [
  (P1, 1, 'hold', 'hold'),            # one-lane road: a space on the right is a merging road, not a lane
  (P1_ALONE, 1, 'hold', 'hold'),
  (P1, 2, 'block', ''),               # two lanes, lane 1
  (P2_LAST, 2, '', 'block'),          # two lanes, lane 2
  (P1, 3, 'block', ''),
  (P2, 3, '', ''),                    # three lanes, lane 2: the safety conditions decide
  (P4, 5, 'hold', 'hold'),            # ego lane unknown
  (P2, 0, 'hold', 'hold'),            # no valid map count
])
def test_gate_table(make, road, count, left, right):
  rig = make(road, count)
  rig.step(frames(CONFIRM_S + 0.5))
  assert gate(rig, BLINKER_LEFT)[0] == left
  assert gate(rig, BLINKER_RIGHT)[0] == right


def test_camera_lane_beyond_the_map_last_lane_is_not_a_lane(make):
  """Two lanes on the map, ego in lane 2 and the camera sees a lane on the right: merge/pocket/unmapped lane."""
  rig = make(P2, 2)
  rig.step(frames(CONFIRM_S + 0.5))
  kind, reason = gate(rig, BLINKER_RIGHT)
  assert kind in ('hold', 'block') and reason
  assert gate(rig, BLINKER_LEFT)[0] == 'hold'  # map and camera disagree: no new lane change either way


def test_invalid_map_counts_are_not_used(make):
  rig = make(P2, 3)
  for count in (0, 15):
    rig.state.vehicleNaviMapLaneCount, rig.state.vehicleNaviMapLaneCountValid = count, True
    rig.step()
    assert gate(rig, BLINKER_RIGHT) == ("hold", "map lane count unavailable")
  rig.state.vehicleNaviMapLaneCount, rig.state.vehicleNaviMapLaneCountValid = 3, False
  rig.step()
  assert gate(rig, BLINKER_RIGHT)[0] == 'hold'


def test_atc_release_does_not_wait_for_overtake_confidence(make):
  rig = make(P2, 3)
  rig.step(frames(CONFIRM_S + 0.5))
  assert gate(rig, BLINKER_RIGHT)[0] == ''
  # The road narrows (3 -> 2 -> 1 on the map): no delay on the way to a hold.
  on_road(rig, P2_LAST, 2)
  rig.step()
  # The camera's 1 s average still shows the vanishing right lane: a mismatch hold or the last-lane block.
  assert gate(rig, BLINKER_RIGHT)[0] in ('hold', 'block')
  on_road(rig, P1, 1)
  rig.step()
  assert gate(rig, BLINKER_RIGHT)[0] == 'hold'
  # Allow the camera's 1 s average to settle after the road widens again.
  on_road(rig, P2, 3)
  rig.step(frames(1.5))
  lanes = rig.helper.lane_context.lanes
  assert gate(rig, BLINKER_RIGHT) == ("", "")
  assert lanes.start_block_reason() == "lane number not confirmed"
  rig.step(frames(CONFIRM_S + 0.05))
  assert lanes.start_block_reason() == ""


# ───────────────────────── DesireHelper: shadow and apply ─────────────────────────

@pytest.mark.parametrize('vehicle_navi', (True, False), ids=('stock_navi', 'carrot_navi'))
def test_shadow_only_records(make, vehicle_navi):
  """The default: ATC drives as before; the gate's result is logged on its changes."""
  rig = make(P1, 1)
  logs = []
  guide(rig, 'right', vehicle_navi=vehicle_navi)
  for _ in range(frames(2.)):
    rig.step()
    logs.append(rig.helper.desireLog)
  assert rig.helper.atc_blinker == 2
  assert any("ATC lane gate [shadow] atc right: hold: one-lane road (map)" in entry for entry in logs)


@pytest.mark.parametrize('vehicle_navi', (True, False), ids=('stock_navi', 'carrot_navi'))
@pytest.mark.parametrize('side, road, count', [('right', P1, 1), ('right', P2_LAST, 2), ('left', P1, 2),
                                               ('left', P4, 5)])
def test_apply_holds_the_request_and_its_lamp(make, side, road, count, vehicle_navi):
  rig = make(road, count, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  guide(rig, side, vehicle_navi=vehicle_navi)
  for _ in range(frames(4.)):
    rig.torque_sign = 0
    rig.step()
    assert rig.helper.atc_blinker == 0
    assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.atc_lane_gate[0] in ('hold', 'block')
  assert rig.carrot.atcType == f"atc {side}"  # the guidance itself is not touched


@pytest.mark.parametrize('vehicle_navi', (True, False), ids=('stock_navi', 'carrot_navi'))
@pytest.mark.parametrize('side', ('left', 'right'))
def test_apply_rechecks_waiting_request_as_soon_as_map_count_is_valid(make, side, vehicle_navi):
  rig = make(P2, 0, apply=1)
  guide(rig, side, vehicle_navi=vehicle_navi)
  rig.step()
  assert rig.helper.atc_lane_gate == ("hold", "map lane count unavailable")
  assert rig.helper.atc_blinker == 0
  assert rig.helper.lane_change_state == LCS.off

  on_road(rig, P2, 3)
  rig.step()
  assert rig.helper.atc_lane_gate == ("", "")
  assert rig.helper.atc_blinker == (1 if side == 'left' else 2)
  assert rig.helper.lane_change_state != LCS.laneChangeStarting


def turn_with_torque(rig, side, seconds=6.):
  """"turn <side>" guidance with the driver's torque toward it: the FSM may start a lane change that way."""
  guide(rig, side, dist=40, atc_type=f"turn {side}")
  rig.state.steeringPressed, rig.state.steeringTorque = True, (1. if side == 'left' else -1.)
  seen = set()
  for _ in range(frames(seconds)):
    rig.step()
    seen.add(rig.helper.lane_change_state)
    assert rig.helper.atc_blinker == (1 if side == 'left' else 2), "the turn signal stays"
  return seen


ONE_LANE_RIGHT_SPACE = ((-3.0, -1.75, 1.75, 5.25), (-2.75, 5.4))   # one-lane road, a merging space on the right
THREE_LANES_P2 = ((-5.25, -1.75, 1.75, 5.25), (-6.25, 5.4))


def test_turn_lane_change_held_but_its_turn_signal_stays(make):
  rig = make(ONE_LANE_RIGHT_SPACE, 1, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  seen = turn_with_torque(rig, 'right')
  assert LCS.laneChangeStarting not in seen
  assert rig.helper.atc_lane_gate[0] == 'hold'
  assert rig.helper.desireLog.startswith("ATC turn: right lane change held (one-lane road (map)")


def test_turn_lane_change_shadow_unchanged(make):
  rig = make(ONE_LANE_RIGHT_SPACE, 1)
  rig.step(frames(CONFIRM_S + 0.5))
  assert LCS.laneChangeStarting in turn_with_torque(rig, 'right')


def test_turn_lane_change_on_a_judgeable_road(make):
  rig = make(THREE_LANES_P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  assert LCS.laneChangeStarting in turn_with_torque(rig, 'right')


@pytest.mark.parametrize('side', ('left', 'right'))
def test_turn_without_a_lane_change_keeps_its_turn_desire(make, side):
  rig = make(P1, 1, apply=1)
  guide(rig, side, dist=40, atc_type=f"turn {side}")
  rig.step(frames(1.))
  assert rig.helper.atc_blinker == (1 if side == 'left' else 2)
  assert rig.helper.maneuver_type == "turn" or side == 'left'  # the right edge is far: a turn, not a lane change


# ───────────────────────── lane width: general road vs highway ─────────────────────────

CITY_P2 = ((-4.125, -1.375, 1.375, 4.125), (-5.125, 12.0))  # 2.75 m lanes, one lane on the left


@pytest.mark.parametrize('link, physical', [(0, 2), (1, 0), (2, 0), (3, 0)], ids=('general', 'highway', 'ic', 'jc'))
def test_general_road_lanes_count_from_2_5_m(make, link, physical):
  rig = make(CITY_P2, 3)
  rig.state.navLinkClass, rig.state.navDataValid = link, True
  rig.step(frames(2.))
  context = rig.helper.lane_context
  assert context.lane.min_width == (2.5 if link == 0 else 3.0)
  assert context.physical_lane == physical
  assert rig.helper.auto_overtake.lane.min_width == 3.0, "auto overtake keeps the highway width"


def test_link_data_missing_is_a_general_road(make):
  rig = make(CITY_P2, 3)
  rig.state.navLinkClass, rig.state.navDataValid = 1, False
  rig.step(frames(2.))
  assert rig.helper.lane_context.lane.min_width == 2.5


def test_a_road_that_turns_unjudgeable_withdraws_the_waiting_request(make):
  rig = make(P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  guide(rig, 'right')
  rig.step(frames(1.))
  assert rig.helper.atc_blinker == 2
  on_road(rig, P1, 1)  # the lanes merge into one
  rig.step()
  assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off


def drive(rig, seconds):
  """The guidance point gets closer as the car drives (the same item)."""
  for _ in range(frames(seconds)):
    rig.route_dist -= rig.state.vEgo * 0.05
    rig.carrot.xDistToTurn = int(round(rig.route_dist))
    rig.step()


def test_the_same_item_is_not_retried_forever(make):
  rig = make(P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  rig.route_dist = 1500.
  guide(rig, 'right', dist=1500)
  for _ in range(4):
    drive(rig, CONFIRM_S + 1.5)
    on_road(rig, P1, 1)
    drive(rig, 0.5)
    on_road(rig, P2, 3)
  drive(rig, CONFIRM_S + 1.5)
  assert rig.helper.atc_lane_gate == ("hold", "retry limit for this guidance item")
  assert rig.helper.atc_blinker == 0
  # The next guidance item is judged afresh.
  guide(rig, 'right', dist=900)
  rig.step(frames(0.5))
  assert rig.helper.atc_lane_gate == ("", "")


def test_gate_logs_state_changes_only(make):
  rig = make(P2, 3)
  rig.step(frames(CONFIRM_S + 0.5))
  guide(rig, 'right')
  events = []
  for road, count in ((P1, 1), (P2_LAST, 2), (P1, 1), (P2_LAST, 2)) * 5:  # flickering estimate
    on_road(rig, road, count)
    for _ in range(2):
      rig.step()
      events.append(rig.helper.atc_lane_gate_event)
  assert 1 <= sum(1 for e in events if e) <= 3, "one event per second at most while only the reason flickers"


# ───────────────────────── estimate dropouts ─────────────────────────

def far_left_dip(rig, on=True):
  """The model's far-left line probability dips: ego lane unknown at once. Drive logs: 1-7 frames at a time. A dip
  longer than ~0.3 s also pulls LanePosition's 1 s width average under a lane for about a second."""
  rig.model.laneLineProbs = [.2 if on else .95, .95, .95, .95]


def step_route(rig, n=1):
  for _ in range(n):
    rig.route_dist -= rig.state.vEgo * 0.05
    rig.carrot.xDistToTurn = int(round(rig.route_dist))
    rig.step()


def map_gap(rig, count, on=True):
  rig.state.vehicleNaviMapLaneCountValid = not on and count > 0


def test_short_estimate_dropouts_keep_the_judgment_and_use_no_retry(make):
  # Drive logs: the retry limit of one guidance item was reached within 0.3-3 s by "ego lane unknown" flicker alone.
  rig = make(P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  rig.route_dist = 1500.
  guide(rig, 'right', dist=1500)
  drive(rig, 0.5)
  assert rig.helper.atc_lane_gate == ("", "") and rig.helper.atc_blinker == 2
  events = []
  for i in range(6):
    far_left = i % 2 == 0
    if far_left:
      far_left_dip(rig)
    else:
      map_gap(rig, 3)
    for _ in range(2 if far_left else frames(0.4)):   # 0.1 s probability dip, 0.4 s map count gap
      step_route(rig)
      assert rig.helper.lane_context.lanes.atc_lane_gate(2)[0] == "hold", "the estimate really dropped out"
      assert rig.helper.atc_lane_gate == ("", ""), "the judgment before the dropout stands"
      assert rig.helper.atc_blinker == 2, "the request and its lamp stay"
      events.append(rig.helper.atc_lane_gate_event)
    if far_left:
      far_left_dip(rig, False)
    else:
      map_gap(rig, 3, False)
    for _ in range(frames(0.6)):
      step_route(rig)
      events.append(rig.helper.atc_lane_gate_event)
  assert rig.helper.atc_lane_gate_drops == 0
  assert rig.helper.atc_lane_gate == ("", "")
  kept = [e for e in events if "estimate dropout, kept evaluate" in e]
  assert 1 <= len(kept) <= 6


def test_a_dropout_longer_than_the_hold_holds_and_counts_as_before(make):
  rig = make(P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  rig.route_dist = 1500.
  guide(rig, 'right', dist=1500)
  drive(rig, 0.5)
  for i in range(2):
    map_gap(rig, 3)
    step_route(rig, frames(1.0))
    assert rig.helper.atc_lane_gate == ("", "")       # bridged up to the hold
    step_route(rig, 2)
    assert rig.helper.atc_lane_gate_drops == i + 1     # then a hold, counted as before
    assert rig.helper.atc_lane_gate == (("hold", "map lane count unavailable") if i == 0
                                        else ("hold", "retry limit for this guidance item"))
    step_route(rig)
    assert rig.helper.atc_blinker == 0
    map_gap(rig, 3, False)
    drive(rig, 1.5)
  assert rig.helper.atc_lane_gate_drops == 2
  assert rig.helper.atc_lane_gate == ("hold", "retry limit for this guidance item")


def test_a_dropout_never_carries_a_judgment_to_the_next_item(make):
  rig = make(P2, 3, apply=1)
  rig.step(frames(CONFIRM_S + 0.5))
  guide(rig, 'right', dist=1500)
  rig.step(frames(0.5))
  assert rig.helper.atc_lane_gate == ("", "")
  far_left_dip(rig)
  guide(rig, 'right', dist=900)          # a new guidance item while the estimate is out
  rig.step()
  assert rig.helper.atc_lane_gate == ("hold", "ego lane unknown")


def test_dropout_hold_unit():
  from openpilot.common.realtime import DT_MDL
  from openpilot.selfdrive.controls.lib.desire_lib.lane_number import ATC_GATE_DROPOUT_HOLD_S, AtcGateDropoutHold
  hold = AtcGateDropoutHold()
  unknown, no_map = ("hold", "ego lane unknown"), ("hold", "map lane count unavailable")
  block = ("block", "lane 1: no lane on the left")
  assert hold.update(BLINKER_RIGHT, unknown) == unknown          # nothing judged before: hold
  assert hold.update(BLINKER_RIGHT, ("", "")) == ("", "")
  for _ in range(round(ATC_GATE_DROPOUT_HOLD_S / DT_MDL)):
    assert hold.update(BLINKER_RIGHT, unknown) == ("", "")
  assert hold.update(BLINKER_RIGHT, no_map) == no_map            # longer than the hold
  assert hold.update(BLINKER_RIGHT, ("", "")) == ("", "")
  assert hold.update(BLINKER_LEFT, unknown) == unknown           # another side: judged afresh
  assert hold.update(BLINKER_LEFT, block) == block
  assert hold.update(BLINKER_LEFT, unknown) == block             # a block is kept through a dropout too
  mismatch = ("hold", "lane count mismatch")
  assert hold.update(BLINKER_LEFT, mismatch) == mismatch         # a measured disagreement is never bridged
  hold.reset()
  assert hold.update(BLINKER_LEFT, unknown) == unknown
