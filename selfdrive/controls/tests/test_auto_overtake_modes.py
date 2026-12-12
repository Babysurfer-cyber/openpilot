"""AutoOvertake modes through the real DesireHelper FSM: 0 off, 1 automatic overtake/return, 2 driver torque approval.

Speed tables follow the work order (cruise set speed 100 km/h). Steering torque: positive = left, negative = right.
"""
import json
import math
from pathlib import Path

import pytest

from cereal import car, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import (MODE_APPROVAL, MODE_AUTO, MODE_OFF, AutoOvertake,
                                                                       TorqueApproval, overtake_mode)
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT
from openpilot.selfdrive.controls.tests.test_auto_overtake import (BLUE_DASHED, LANE1_EDGES, LANE1_LINES, LANE2_EDGES,
                                                                   LANE2_LINES, LCS, WHITE_DASHED, YELLOW_SOLID, MemoryParams,
                                                                   Rig, frames)
from openpilot.selfdrive.controls.tests.test_overtake_general_lane import P1, P2, P3, P4, place

ROOT = Path(__file__).resolve().parents[3]


def torque(rig, side):
  """Driver steering torque: 'left', 'right' or None (released)."""
  rig.state.steeringPressed = side is not None
  rig.state.steeringTorque = {None: 0., 'left': 150., 'right': -150.}[side]


def approve(rig, side, release=0.3, press=0.6):
  """Release, then press toward side: True on the frame the FSM starts the lane change."""
  torque(rig, None)
  rig.step(frames(release))
  torque(rig, side)
  for _ in range(frames(press)):
    rig.step()
    if rig.helper.lane_change_state == LCS.laneChangeStarting:
      return True
  return False


def mode2(monkeypatch, **params):
  return Rig(monkeypatch, AutoOvertake=2, **params)


def awaiting_left(rig):
  rig.to_signal_left()
  rig.step(frames(0.3))
  assert rig.ovt.awaiting_approval and rig.helper.auto_overtake_state == 4
  assert rig.helper.lane_change_state == LCS.preLaneChange and rig.helper.atc_blinker == 1


def lane1(monkeypatch, cruise=100., **params):
  """General lane 1 (physical 1, no bus-only lane), no lead, cruise set speed `cruise`."""
  rig = mode2(monkeypatch, **params)
  place(rig, P1, left=YELLOW_SOLID)
  rig.lead(status=False)
  rig.state.vCruise = cruise
  return rig


def awaiting_right(rig):
  assert rig.run_until(S.SIGNAL_RIGHT, ln.CONFIRM_S + ovt_module.LANE1_MIN_S + 3.0)
  rig.step(frames(0.3))
  assert rig.ovt.awaiting_approval and rig.helper.auto_overtake_state == 5
  assert rig.helper.lane_change_state == LCS.preLaneChange and rig.helper.atc_blinker == 2


def finish_left(rig, lines=LANE1_LINES, edges=LANE1_EDGES, left=YELLOW_SOLID):
  rig.geometry(lines, edges)
  rig.state.leftLaneLine = left
  rig.lead(status=False)


def policy_return_speed(mode, cruise, speeds, corner=0.):
  """AutoOvertake._return_speed for lane-2 cars `speeds` (km/h) at 40, 60, 80 .. m."""
  policy = AutoOvertake()
  policy.mode = mode
  carstate = car.CarState.new_message(vCruise=cruise, rightLongDist=corner)
  radar = log.RadarState.new_message()
  leads = radar.init('leadsRight', len(speeds))
  for i, (lead, kph) in enumerate(zip(leads, speeds, strict=True)):
    lead.status, lead.dRel, lead.dPath, lead.vLead = True, 40. + 20. * i, -3.5, kph * CV.KPH_TO_MS
  return policy._return_speed(carstate, radar)


# ───────────────────────── setting, migration ─────────────────────────

@pytest.mark.parametrize("raw,mode", [
  (0, MODE_OFF), (1, MODE_AUTO), (2, MODE_APPROVAL), ("2", MODE_APPROVAL), (b"2", MODE_APPROVAL), (b"1", MODE_AUTO),
  (3, MODE_AUTO), (-1, MODE_OFF), (None, MODE_OFF), ("x", MODE_OFF),
])
def test_param_to_mode_keeps_the_old_meaning(raw, mode):
  # 0/1 are the earlier off/on: an existing "on" stays mode 1. Only an explicit 2 selects driver approval.
  assert overtake_mode(raw) == mode


def test_settings_offer_three_modes_and_keep_the_default():
  params_keys = (ROOT / "common/params_keys.h").read_text()
  assert '{"AutoOvertake", {PERSISTENT, INT, "0"}}' in params_keys
  settings = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text())
  items = []

  def walk(o):
    if isinstance(o, dict):
      if o.get("name") == "AutoOvertake":
        items.append(o)
      for v in o.values():
        walk(v)
    elif isinstance(o, list):
      for v in o:
        walk(v)
  walk(settings)
  assert len(items) == 1 and (items[0]["min"], items[0]["max"], items[0]["default"]) == (0, 2, 0)
  assert "2:토크 승인" in items[0]["descr"] and "1:자동 추월·자동 복귀(기존 동작)" in items[0]["descr"]
  menu = (ROOT / "selfdrive/ui/qt/offroad/settings.cc").read_text()
  line = next(x for x in menu.splitlines() if '"AutoOvertake"' in x)
  assert line.rstrip().endswith("0, 2, 1));")


@pytest.mark.parametrize("raw", [0, 1, 2])
def test_mode_0_never_runs(monkeypatch, raw):
  rig = Rig(monkeypatch, AutoOvertake=raw)
  if raw:
    assert rig.run_until(S.ARMED, 8.0)
    return
  for _ in range(frames(12.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.atc_blinker == 0 and rig.helper.auto_overtake_state == 0


def test_mode_change_while_active_clears_the_sequence(monkeypatch):
  rig = Rig(monkeypatch)
  rig.to_signal_left()
  MemoryParams.values["AutoOvertake"] = 2
  logs = []
  for _ in range(25):
    rig.step()
    logs.append(rig.helper.desireLog)
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "mode changed 1->2"
  assert rig.helper.atc_blinker == 0 and rig.ovt.mode == MODE_APPROVAL
  assert any("OVT mode changed 1->2: sequence and approval cleared" in x for x in logs)


# ───────────────────────── common: rear side ─────────────────────────

@pytest.mark.parametrize("mode", [1, 2])
def test_far_rear_car_blocks_the_overtake_start(monkeypatch, mode):
  rig = Rig(monkeypatch, AutoOvertake=mode)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftRearLongDist, rig.state.leftRearLatDist = 20.0, 2.9   # appears at the display limit: from far behind
  for _ in range(frames(5.0)):
    assert rig.step() == S.ARMED
    assert rig.helper.atc_blinker == 0
  assert rig.ovt.reason == "left rear car approaching from far"
  assert "Lr 20.0m" in rig.ovt.debug and " F" in rig.ovt.debug.split("Lr 20.0m")[1][:20]


@pytest.mark.parametrize("mode", [1, 2])
def test_measured_rear_car_blocks_the_overtake_start(monkeypatch, mode):
  rig = Rig(monkeypatch, AutoOvertake=mode)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftRearLongDist, rig.state.leftRearLatDist = 15.0, 3.2
  assert not rig.run_until(S.SIGNAL_LEFT, 4.0)
  assert rig.ovt.reason == "left rear car within 20 m"


@pytest.mark.parametrize("mode", [1, 2])
def test_missing_rear_data_blocks(monkeypatch, mode):
  rig = Rig(monkeypatch, AutoOvertake=mode)
  rig.state.blinkerLampMonitorAvailable = True
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.bsdDataMonitorAvailable = True
  rig.state.leftBsdStockValid, rig.state.leftBsdCornerValid = True, False
  assert not rig.run_until(S.SIGNAL_LEFT, 4.0)
  assert rig.ovt.reason == "left BSD data unavailable"


def test_new_far_rear_car_before_the_line_aborts_without_counter_steer(monkeypatch):
  rig = Rig(monkeypatch)
  rig.to_changing_left()
  assert rig.helper.bsd_abort_allowed
  rig.state.leftRearLongDist, rig.state.leftRearLatDist = 20.0, 2.9
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left rear risk before crossing"
  assert rig.helper.lane_change_state == LCS.off   # released before the line (no steering back across it)
  assert rig.helper.atc_blinker == 0


def test_left_front_corner_object_closer_than_the_gap_blocks(monkeypatch):
  rig = Rig(monkeypatch)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftLongDist = 15.0   # display corner radar, front left: a car the front radar does not track yet
  assert not rig.run_until(S.SIGNAL_LEFT, 4.0)
  assert rig.ovt.reason == "left front corner gap"


# ───────────────────────── mode 1: return speed ─────────────────────────

@pytest.mark.parametrize("kph,ok", [(80, False), (89, False), (90, False), (91, True), (95, True), (100, True),
                                    (110, True)])
def test_mode1_return_speed_table(kph, ok):
  assert policy_return_speed(MODE_AUTO, 100., [kph])[0] == ok


def test_mode1_return_speed_other_cases():
  assert policy_return_speed(MODE_AUTO, 100., []) == (True, "lane 2 empty")
  assert policy_return_speed(MODE_AUTO, 100., [110, 85]) == (False, "slow car in lane 2")   # every car, not the nearest
  assert policy_return_speed(MODE_AUTO, math.nan, []) == (False, "no cruise speed")
  assert policy_return_speed(MODE_AUTO, 100., [], corner=30.) == (False, "front-right object without radar speed")
  assert policy_return_speed(MODE_AUTO, 100., [95], corner=40.5)[0]   # the corner object is the radar's car


def test_mode1_reference_is_the_set_speed_not_ego_speed():
  # ego at 80 km/h behind traffic, set speed 100: a 89 km/h lane-2 car still holds the return
  assert policy_return_speed(MODE_AUTO, 100., [89])[0] is False


def test_mode1_slow_car_holds_the_return_and_a_faster_one_lets_it_go(monkeypatch):
  rig = Rig(monkeypatch)  # set speed 110
  rig.to_passing()
  rig.right_car(dist=70., kph=100.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)
  assert rig.ovt.reason == "slow car in lane 2"
  assert "cruise 110 lane2 [100@70] d-10" in rig.ovt.debug
  rig.right_car(dist=70., kph=101.)
  assert rig.run_until(S.SIGNAL_RIGHT, 2.0)


def test_mode1_needs_no_torque(monkeypatch):
  rig = Rig(monkeypatch)
  rig.to_signal_left()
  assert not rig.ovt.requires_torque and rig.helper.auto_overtake_state == 2
  assert rig.run_until(S.CHANGING_LEFT, 1.0)


# ───────────────────────── mode 2: overtake ─────────────────────────

def test_mode2_waits_for_left_torque_and_never_steers_without_it(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  assert "torque:" in rig.helper.desireLog
  for _ in range(frames(ovt_module.START_WAIT_MAX_S - 1.0)):
    rig.step()
    assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.run_until(S.IDLE, 2.0)
  assert rig.ovt.reason == "no driver approval"
  assert rig.ovt.cooldown > ovt_module.NO_APPROVAL_COOLDOWN_S - 1.0
  assert rig.helper.lane_change_state == LCS.off and rig.helper.atc_blinker == 0


def test_mode2_approval_starts_the_overtake_and_returns_from_lane1(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  assert approve(rig, 'left')
  torque(rig, None)
  assert rig.run_until(S.CHANGING_LEFT, 0.5)
  finish_left(rig)
  assert rig.run_until(S.RETURN_WAIT, 3.0) and rig.ovt.reason == "overtaken, return check"
  assert rig.helper.auto_overtake_state == 3
  awaiting_right(rig)
  assert rig.ovt.reason.startswith("signal right (lane 2 empty")
  assert approve(rig, 'right')
  torque(rig, None)
  assert rig.run_until(S.CHANGING_RIGHT, 0.5)
  rig.geometry(LANE2_LINES, LANE2_EDGES)
  rig.state.leftLaneLine = WHITE_DASHED
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"


def test_mode2_a_short_correction_is_not_an_approval(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  torque(rig, 'left')
  rig.step(frames(0.15))
  torque(rig, None)
  rig.step(frames(0.5))
  assert rig.ovt.state == S.SIGNAL_LEFT and rig.helper.lane_change_state == LCS.preLaneChange
  assert approve(rig, 'left')


def test_mode2_a_press_held_from_before_the_request_is_not_an_approval(monkeypatch):
  rig = mode2(monkeypatch)
  torque(rig, 'left')   # the driver already leans on the wheel
  rig.to_signal_left()
  for _ in range(frames(3.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.approval.state == "release first"
  assert approve(rig, 'left')


def test_mode2_opposite_torque_cancels(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  torque(rig, 'right')
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "driver steering"
  assert rig.helper.atc_blinker == 0


def test_mode2_torque_cannot_override_bsd(monkeypatch):
  rig = mode2(monkeypatch)
  assert rig.run_until(S.ARMED, 8.0)
  rig.state.leftBlindspot = True
  torque(rig, None)
  rig.step(frames(0.3))
  torque(rig, 'left')
  for _ in range(frames(4.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
    assert rig.ovt.state == S.ARMED
  assert rig.ovt.reason == "left BSD"


def test_mode2_safety_lost_during_the_press_discards_the_approval(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  torque(rig, None)
  rig.step(frames(0.3))
  torque(rig, 'left')
  rig.step(frames(0.2))          # not yet approved
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left BSD"
  assert not rig.ovt.approval.approved and not rig.ovt.torque_approved
  rig.state.leftBlindspot = False
  # torque is still held through the cooldown and the next request: it is never reused
  for _ in range(frames(ovt_module.COOLDOWN_S + 8.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.approval.state == "release first"
  assert approve(rig, 'left')


def test_mode2_approval_is_rechecked_on_the_start_frame(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  torque(rig, None)
  rig.step(frames(0.3))
  torque(rig, 'left')
  rig.step(frames(0.25))
  rig.state.leftRearLongDist, rig.state.leftRearLatDist = 20.0, 2.9   # far car shows up just before approval
  for _ in range(frames(0.5)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left rear car approaching from far"


@pytest.mark.parametrize("road,left,start", [
  (P2, WHITE_DASHED, True),     # general lane 2
  (P3, WHITE_DASHED, True),     # physical 3 (bus lane unknown): the target is physical 2, never the bus-only lane
  (P4, WHITE_DASHED, True),     # general lane 3+
  (P1, YELLOW_SOLID, False),    # general lane 1
  (P2, BLUE_DASHED, False),     # beside the bus-only lane: general lane 1
])
def test_mode2_overtake_lane_has_no_lane_number_limit(monkeypatch, road, left, start):
  rig = mode2(monkeypatch)
  place(rig, road, left=left)
  armed = rig.run_until(S.ARMED, 12.0)
  assert armed == start
  if not start:
    assert rig.ovt.lanes.general_lane == 1


def test_mode1_still_refuses_general_lane_3(monkeypatch):
  rig = Rig(monkeypatch)
  place(rig, P4)
  assert not rig.run_until(S.ARMED, 12.0)
  assert rig.ovt.lanes.start_block_reason() == "general lane 3+"


def test_mode2_overtake_from_lane3_has_no_return(monkeypatch):
  rig = mode2(monkeypatch)
  place(rig, P4)
  awaiting_left(rig)
  assert approve(rig, 'left')
  torque(rig, None)
  assert rig.run_until(S.CHANGING_LEFT, 0.5)
  place(rig, P3)
  rig.lead(status=False)
  assert rig.run_until(S.IDLE, 3.0)
  assert rig.ovt.reason == "overtake done (no return outside general lane 1)"
  for _ in range(frames(10.0)):
    rig.step()
    assert rig.helper.atc_blinker != 2


def test_mode2_atc_has_priority_while_waiting(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.carrot.atcType = "fork right"
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "ATC has priority"


# ───────────────────────── mode 2: return from general lane 1 ─────────────────────────

@pytest.mark.parametrize("speeds,ok", [
  ([90], False), ([95], False), ([99], False), ([100], True), ([110], True), ([110, 90], False), ([], True),
])
def test_mode2_return_speed_table(speeds, ok):
  assert policy_return_speed(MODE_APPROVAL, 100., speeds)[0] == ok


def test_mode2_return_speed_other_cases():
  assert policy_return_speed(MODE_APPROVAL, 100., []) == (True, "lane 2 empty (radar + corner)")
  assert policy_return_speed(MODE_APPROVAL, 100., [100, 120]) == (True, "lane 2 cars at or above set speed")
  assert policy_return_speed(MODE_APPROVAL, 100., [], corner=30.) == (False, "front-right object without radar speed")
  assert policy_return_speed(MODE_APPROVAL, math.nan, [110]) == (False, "no cruise speed")


def test_mode2_lane1_with_a_car_below_the_set_speed_asks_nothing(monkeypatch):
  rig = lane1(monkeypatch)
  rig.right_car(dist=60., kph=95.)
  assert rig.run_until(S.RETURN_WAIT, ln.CONFIRM_S + 1.0)
  for _ in range(frames(12.0)):
    rig.step()
    assert rig.ovt.state == S.RETURN_WAIT and rig.helper.atc_blinker == 0
    assert rig.helper.auto_overtake_state == 0
  assert rig.ovt.reason == "lane 2 car below set speed"


@pytest.mark.parametrize("kph", [100., 110., None])
def test_mode2_lane1_asks_for_right_torque_without_a_prior_overtake(monkeypatch, kph):
  rig = lane1(monkeypatch)
  if kph is not None:
    rig.right_car(dist=60., kph=kph)
  logs = []
  for _ in range(frames(ln.CONFIRM_S + 1.0)):
    rig.step()
    logs.append(rig.helper.desireLog)
  assert any(x.startswith("OVT M2 return check in general lane 1") for x in logs)
  awaiting_right(rig)
  assert rig.ovt.session.origin == "lane 1"


def test_mode2_no_right_torque_no_return(monkeypatch):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  for _ in range(frames(ovt_module.START_WAIT_MAX_S - 1.0)):
    rig.step()
    assert rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.run_until(S.RETURN_WAIT, 2.0) and rig.ovt.reason == "no driver approval"
  # no new request for NO_APPROVAL_COOLDOWN_S
  for _ in range(frames(ovt_module.NO_APPROVAL_COOLDOWN_S - 1.0)):
    rig.step()
    assert rig.ovt.state == S.RETURN_WAIT and rig.helper.atc_blinker == 0


def test_mode2_right_approval_returns(monkeypatch):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  assert approve(rig, 'right')
  torque(rig, None)
  assert rig.run_until(S.CHANGING_RIGHT, 0.5)
  place(rig, P2)
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"


@pytest.mark.parametrize("cause,reason", [
  ("rear radar", "rear radar unavailable"),
  ("far rear", "right rear car approaching from far"),
  ("near rear", "lane 2 car behind"),
  ("bsd", "right BSD"),
  ("slow car", "lane 2 car below set speed"),
])
def test_mode2_return_wait_is_released_and_torque_cannot_override(monkeypatch, cause, reason):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  torque(rig, None)
  rig.step(frames(0.3))
  torque(rig, 'right')
  rig.step(frames(0.15))
  if cause == "rear radar":
    rig.state.rightRearRadarValid = False
  elif cause == "far rear":
    rig.state.rightRearLongDist, rig.state.rightRearLatDist = 20.0, 2.9
  elif cause == "near rear":
    rig.state.rightRearLongDist, rig.state.rightRearLatDist = 12.0, 3.0
  elif cause == "bsd":
    rig.state.rightBlindspot = True
  else:
    rig.right_car(dist=60., kph=90.)
  for _ in range(frames(2.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.state == S.RETURN_WAIT and rig.ovt.reason == reason
  assert rig.helper.atc_blinker == 0 and not rig.ovt.approval.approved


def test_mode2_new_request_after_the_lane_recovers(monkeypatch):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  rig.right_car(dist=60., kph=90.)
  rig.step()
  assert rig.ovt.state == S.RETURN_WAIT
  rig.radar.init('leadsRight', 0)
  # the holdoff after a dropped request, then the 1 s clear confirmation
  assert not rig.run_until(S.SIGNAL_RIGHT, ovt_module.COOLDOWN_S - 0.5)
  assert rig.run_until(S.SIGNAL_RIGHT, 2.0)


def test_mode2_atc_exit_ends_the_lane1_return(monkeypatch):
  rig = lane1(monkeypatch)
  assert rig.run_until(S.RETURN_WAIT, ln.CONFIRM_S + 1.0)
  rig.carrot.atcType = "fork right"
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "ATC exit has priority"


def test_mode2_does_not_return_from_lane2(monkeypatch):
  rig = mode2(monkeypatch)
  rig.lead(status=False)
  for _ in range(frames(12.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.atc_blinker == 0


def test_mode1_lane1_without_overtake_never_returns(monkeypatch):
  rig = Rig(monkeypatch)
  place(rig, P1, left=YELLOW_SOLID)
  rig.lead(status=False)
  for _ in range(frames(15.0)):
    assert rig.step() == S.IDLE
    assert rig.helper.atc_blinker == 0


def test_mode2_lane1_evaluation_is_logged_on_change_not_every_frame(monkeypatch):
  rig = lane1(monkeypatch)
  rig.right_car(dist=60., kph=95.)
  events = []
  for _ in range(frames(10.0)):
    rig.step()
    events.append(rig.ovt.log_event)   # one-frame records (desireLog keeps the last one)
  notes = [x for x in events if x.startswith("OVT M2 return:")]
  assert 1 <= len(notes) <= 4
  assert any("lane 2 car below set speed" in x and "cruise 100 lane2 [95@60] d-5" in x for x in notes)


# ───────────────────────── torque approval unit ─────────────────────────

class _Torque:
  def __init__(self, pressed=False, value=0.):
    self.steeringPressed, self.steeringTorque = pressed, value


def test_torque_approval_rules():
  approval = TorqueApproval()
  for _ in range(round(ovt_module.APPROVAL_RELEASE_S / DT_MDL)):
    approval.update(_Torque(), BLINKER_LEFT)
  assert approval.released and approval.state == "waiting"
  for _ in range(round(ovt_module.APPROVAL_HOLD_S / DT_MDL)):
    approval.update(_Torque(True, -1.), BLINKER_LEFT)   # the wrong way
  assert not approval.approved
  assert approval.state == "release first"
  for _ in range(round(ovt_module.APPROVAL_HOLD_S / DT_MDL)):
    approval.update(_Torque(True, 1.), BLINKER_LEFT)
  assert not approval.approved  # straight from the wrong way to the right way: released again first
  approval.reset()
  for _ in range(round(ovt_module.APPROVAL_RELEASE_S / DT_MDL)):
    approval.update(_Torque(), BLINKER_RIGHT)
  for _ in range(round(ovt_module.APPROVAL_HOLD_S / DT_MDL)):
    approval.update(_Torque(True, -1.), BLINKER_RIGHT)
  assert approval.approved and approval.state == "approved"
  # not consumed within APPROVAL_START_S: discarded, a new release and press are needed
  for _ in range(round(ovt_module.APPROVAL_START_S / DT_MDL) + 2):
    approval.update(_Torque(True, -1.), BLINKER_RIGHT)
  assert not approval.approved and approval.state == "release first"


# ───────────────────────── HUD ─────────────────────────

def test_every_published_state_has_a_hud_label():
  header = (ROOT / "selfdrive/ui/auto_overtake_hud.h").read_text()
  for state, label in ((1, "추월 대기"), (2, "추월 중"), (3, "복귀 대기"), (4, "추월: 좌측 조향"), (5, "복귀: 우측 조향")):
    assert f"= {state}," in header and f'return "{label}";' in header
  policy = AutoOvertake()
  policy.mode = MODE_APPROVAL
  policy._set_state(S.SIGNAL_LEFT)
  assert policy.display_state == 2          # lamp not confirmed yet: no torque request shown
  policy.awaiting_approval = True
  assert policy.display_state == 4
  policy._set_state(S.SIGNAL_RIGHT)
  policy.awaiting_approval = True
  assert policy.display_state == 5
  policy.mode = MODE_AUTO
  assert policy.display_state == 3          # mode 1 never shows a torque request
