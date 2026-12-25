"""AutoOvertake modes through the real DesireHelper FSM: 0 off, 1 automatic overtake/return, 2 driver torque approval.
Mode 3 (message only): test_overtake_advice.py.

Speed tables follow the work order (cruise set speed 100 km/h). Steering torque: positive = left, negative = right.
"""
import json
import math
from pathlib import Path

import pytest

from openpilot.cereal import car, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import (MODE_ADVICE, MODE_APPROVAL, MODE_AUTO, MODE_OFF,
                                                                       AutoOvertake, TorqueApproval, overtake_mode)
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.constants import (BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT,
                                                                    OVERTAKE_ACCEL_ACTIVE, OVERTAKE_ACCEL_INHIBIT)
from openpilot.selfdrive.controls.tests.test_auto_overtake import (BLUE_DASHED, LANE1_EDGES, LANE1_LINES, LANE2_EDGES,
                                                                   LANE2_LINES, LCS, WHITE_DASHED, WHITE_SOLID, YELLOW_SOLID,
                                                                   MemoryParams, Rig, frames)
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


def press_once(rig, side):
  """One model frame of torque toward side, then released: the approval frame."""
  torque(rig, side)
  rig.step()
  torque(rig, None)


def lamp_off_while_waiting(rig, side):
  """Mode 2 request shown: no lane-change request, no turn signal; only the cluster lane blinks toward side."""
  intent = BLINKER_LEFT if side == 'left' else BLINKER_RIGHT
  assert rig.ovt.approval_pending and not rig.ovt.approval.approved
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  assert rig.ovt.request == BLINKER_NONE and rig.ovt.lamp == BLINKER_NONE
  assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
  assert rig.helper.cluster_lane_intent_direction == intent


def approved_lamp_requested(rig, side):
  """The approval frame: the lamp and the lane-change request go out; nothing started yet."""
  blinker = 1 if side == 'left' else 2
  assert rig.ovt.approval.approved and not rig.ovt.approval_pending
  assert rig.helper.atc_blinker == blinker and rig.helper.lane_change_state == LCS.preLaneChange
  assert not rig.ovt.lamp_confirmed and not rig.ovt.start_allowed
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT


def mode2(monkeypatch, **params):
  return Rig(monkeypatch, AutoOvertake=2, **params)


def awaiting_left(rig):
  rig.to_signal_left()
  rig.step(frames(0.3))
  assert rig.ovt.awaiting_approval and rig.helper.auto_overtake_state == 4
  lamp_off_while_waiting(rig, 'left')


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
  lamp_off_while_waiting(rig, 'right')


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
  (3, MODE_ADVICE), ("3", MODE_ADVICE), (b"3", MODE_ADVICE), (4, MODE_AUTO), (-1, MODE_OFF), (None, MODE_OFF), ("x", MODE_OFF),
])
def test_param_to_mode_keeps_the_old_meaning(raw, mode):
  # 0/1 are the earlier off/on: an existing "on" stays mode 1. Only an explicit 2 selects driver approval
  # and only an explicit 3 the message alone.
  assert overtake_mode(raw) == mode


def test_settings_offer_four_modes_and_keep_the_default():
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
  assert len(items) == 1 and (items[0]["min"], items[0]["max"], items[0]["default"]) == (0, 3, 0)
  assert "2: 토크 승인" in items[0]["descr"] and "1: 자동 추월·자동 복귀(기존 동작)" in items[0]["descr"]
  assert "3: 메시지 안내만" in items[0]["descr"] and "3: message only" in items[0]["edescr"]
  # ms-xy1.0: the Carrot web settings menu replaces the Qt CarrotPanel: one select with four modes, step 1.
  assert items[0]["unit"] == 1 and items[0]["control"] == "select"
  assert len(items[0]["options"]["ko"]) == len(items[0]["options"]["en"]) == len(items[0]["options"]["zh"]) == 4
  overtake = [g for c in settings["menu"] for g in c.get("groups", []) for g in g.get("groups", [g])
              if g.get("id") == "STEER_OVERTAKE"]
  assert overtake and "AutoOvertake" in overtake[0]["params"]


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

@pytest.mark.parametrize("kph,ok", [(80, False), (90, False), (94, False), (95, False), (96, True), (100, True),
                                    (110, True)])
def test_mode1_return_speed_table(kph, ok):
  assert policy_return_speed(MODE_AUTO, 100., [kph])[0] == ok


def test_mode1_return_speed_other_cases():
  assert policy_return_speed(MODE_AUTO, 100., []) == (True, "lane 2 empty")
  assert policy_return_speed(MODE_AUTO, 100., [110, 85]) == (False, "slow car in lane 2")   # every car, not the nearest
  assert policy_return_speed(MODE_AUTO, math.nan, []) == (False, "no cruise speed")
  assert policy_return_speed(MODE_AUTO, 100., [], corner=30.) == (False, "front-right object without radar speed")
  assert policy_return_speed(MODE_AUTO, 100., [97], corner=40.5)[0]   # the corner object is the radar's car


def test_mode1_reference_is_the_set_speed_not_ego_speed():
  # ego at 80 km/h behind traffic, set speed 100: a 95 km/h lane-2 car still holds the return
  assert policy_return_speed(MODE_AUTO, 100., [95])[0] is False


def test_mode1_slow_car_holds_the_return_and_a_faster_one_lets_it_go(monkeypatch):
  rig = Rig(monkeypatch)  # set speed 110
  rig.to_passing()
  rig.right_car(dist=70., kph=105.)
  assert rig.run_until(S.RETURN_WAIT, 15.0)
  assert not rig.run_until(S.SIGNAL_RIGHT, 3.0)
  assert rig.ovt.reason == "slow car in lane 2"
  assert "cruise 110 lane2 [105@70] d-5" in rig.ovt.debug
  rig.right_car(dist=70., kph=106.)
  assert rig.run_until(S.SIGNAL_RIGHT, 2.0)


def test_mode1_needs_no_torque(monkeypatch):
  rig = Rig(monkeypatch)
  rig.to_signal_left()
  assert not rig.ovt.requires_torque and rig.helper.auto_overtake_state == 2
  assert rig.run_until(S.CHANGING_LEFT, 1.0)


# ───────────────────────── trigger thresholds per mode ─────────────────────────

@pytest.mark.parametrize("mode,lead_kph,ok", [
  (1, 95., True), (1, 96., False),     # mode 1: the lead 15 km/h or more below the set speed (110)
  (2, 100., True), (2, 101., False),   # mode 2: 10 km/h or more
])
def test_lead_below_the_set_speed_per_mode(monkeypatch, mode, lead_kph, ok):
  rig = Rig(monkeypatch, AutoOvertake=mode)   # set speed 110
  rig.lead(dist=60., kph=lead_kph)
  assert rig.run_until(S.ARMED, 8.0) == ok


@pytest.mark.parametrize("mode,dist,kph,ok", [
  (1, 90., 100., True), (1, 90., 99., False),   # mode 1: the nearest lane-1 car 15 km/h faster than the lead (85)
  (1, 140., 70., False),                         # ... looked at within 150 m
  (2, 90., 95., True), (2, 90., 94., False),     # mode 2: 10 km/h faster
  (2, 99., 94., False), (2, 101., 70., True),    # ... looked at within 100 m only
])
def test_lane1_car_per_mode(monkeypatch, mode, dist, kph, ok):
  rig = Rig(monkeypatch, AutoOvertake=mode)
  rig.left_car(dist=dist, kph=kph)
  assert rig.run_until(S.ARMED, 8.0) == ok


def test_lane1_check_uses_the_nearest_car_in_mode2(monkeypatch):
  rig = mode2(monkeypatch)
  leads = rig.radar.init('leadsLeft', 2)
  for lead, (dist, kph) in zip(leads, ((50., 100.), (80., 70.)), strict=True):   # the nearer one decides
    lead.status, lead.dRel, lead.dPath, lead.vLead = True, dist, 3.5, kph * CV.KPH_TO_MS
  assert rig.run_until(S.ARMED, 8.0)


def test_approval_wait_values():
  assert ovt_module.APPROVAL_WAIT_MAX_S == 5.0
  assert ovt_module.APPROVAL_WAIT_MAX_S + ovt_module.APPROVAL_TRIGGER_LOST_S == 7.0   # with held starts
  assert ovt_module.START_WAIT_MAX_S == 10.0                                          # mode 1 unchanged
  assert ovt_module.APPROVAL_START_MAX_S == 5.0                                       # approved: start within
  assert ovt_module.LAMP_CONFIRM_TIMEOUT_S == 1.0 and ovt_module.LAMP_LOST_S == 1.5


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_request_ends_5s_after_it_is_shown(monkeypatch, side):
  if side == "right":
    rig = lane1(monkeypatch)
    awaiting_right(rig)
  else:
    rig = mode2(monkeypatch)
    awaiting_left(rig)
  waited = rig.ovt.approval_wait_timer   # shown (everything allowed, no lamp) this long already
  while rig.ovt.awaiting_approval and waited < 10.0:
    rig.step()
    waited += DT_MDL
  assert rig.ovt.reason == "no driver approval"
  assert ovt_module.APPROVAL_WAIT_MAX_S - 0.06 <= waited <= ovt_module.APPROVAL_WAIT_MAX_S + 0.11
  assert rig.ovt.cooldown > ovt_module.NO_APPROVAL_COOLDOWN_S - 1.0 or rig.ovt.retry_holdoff > \
    ovt_module.NO_APPROVAL_COOLDOWN_S - 1.0


def test_settings_describe_the_tuned_values():
  settings = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text())
  found = []

  def walk(o):
    if isinstance(o, dict):
      if o.get("name") == "AutoOvertake":
        found.append(o)
      for v in o.values():
        walk(v)
    elif isinstance(o, list):
      for v in o:
        walk(v)
  walk(settings)
  descr = found[0]["descr"]
  assert "5km/h 이상 느린 차가 있으면 복귀하지 않음" in descr
  assert "설정속도보다 10km/h 이상 느리고, 좌측 차로 100m 이내" in descr
  assert "5초 안에" in descr and "설정속도 -2km/h 이상" in descr
  assert "승인은 5초 + 차선변경 지연 설정값 동안 유효함" in descr
  assert "요청이 표시되기 전부터 주던 토크는 승인되지 않음" in descr
  # ms-xy1.0: the English text the Qt CarrotPanel carried now lives in the settings catalog.
  edescr = found[0]["edescr"]
  assert "5 s + the lane change delay setting" in edescr and "5秒+变道延迟设定值" in found[0]["cdescr"]
  assert "5 km/h or more below the cruise set speed" in edescr and "set speed - 2 km/h" in edescr and "within 5 s" in edescr
  assert "Torque already applied before the request shows does not count" in edescr


# ───────────────────────── mode 2: overtake ─────────────────────────

def test_mode2_waits_for_left_torque_and_never_steers_without_it(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  assert "torque:" in rig.helper.desireLog
  for _ in range(frames(ovt_module.APPROVAL_WAIT_MAX_S - 1.0)):
    rig.step()
    lamp_off_while_waiting(rig, 'left')   # never lit, never requested while it waits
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
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  rig.geometry(LANE2_LINES, LANE2_EDGES)
  rig.state.leftLaneLine = WHITE_DASHED
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"


def test_mode2_torque_condition_is_the_lane_change_one(monkeypatch):
  # Like a lane change with LaneChangeNeedTorque 1: steeringPressed toward the side, no hold time.
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.state.steeringPressed, rig.state.steeringTorque = False, 200.   # under the EPS threshold: not pressed
  rig.step(frames(0.5))
  assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.approval.state == "waiting"
  lamp_off_while_waiting(rig, 'left')
  torque(rig, 'left')
  rig.step()
  approved_lamp_requested(rig, 'left')       # the press approves; the lamp is requested on that frame
  rig.step()                                 # the lamp is seen lit: the start, every check passing again
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.run_until(S.CHANGING_LEFT, 0.2)   # the policy follows the FSM on the next frame


def test_mode2_a_short_press_toward_the_side_starts(monkeypatch):
  # The failed requests of the drive logs pressed 0.05-0.25 s: a press of one model frame is enough, and the
  # torque need not be held until the start.
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  rig.step()                                   # released: the approval is kept, the lamp is lit now
  assert rig.ovt.lamp_confirmed and rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.state.steeringPressed
  assert rig.run_until(S.CHANGING_LEFT, 0.2)


def test_mode2_a_press_held_from_before_the_request_never_approves(monkeypatch):
  rig = mode2(monkeypatch)
  torque(rig, 'left')   # the driver already leans on the wheel before anything is asked
  assert rig.run_until(S.ARMED, 8.0)
  assert rig.run_until(S.SIGNAL_LEFT, 4.0)
  for _ in range(frames(2.0)):          # the request is shown with the press still held: it never approves
    rig.step()
    assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.awaiting_approval
    assert not rig.ovt.approval.approved and rig.ovt.approval.state == "release"
    lamp_off_while_waiting(rig, 'left')
  assert approve(rig, 'left')           # released, then pressed while the request is shown: it starts
  assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.lamp_confirmed and rig.ovt.start_allowed


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_a_press_that_begins_before_the_request_shows_never_approves(monkeypatch, side):
  # ARMED (overtake) or RETURN_WAIT (return): the press begins one frame before the request is shown
  if side == 'left':
    rig = mode2(monkeypatch)
    assert rig.run_until(S.ARMED, 8.0)
    signal = S.SIGNAL_LEFT
  else:
    rig = lane1(monkeypatch)
    assert rig.run_until(S.RETURN_WAIT, ln.CONFIRM_S + 2.0)
    signal = S.SIGNAL_RIGHT
  while rig.ovt.state != signal:
    torque(rig, side)                   # (re)pressed every frame until the request appears
    rig.step()
    assert rig.ovt.state != S.IDLE
  for _ in range(frames(1.0)):
    rig.step()
    assert not rig.ovt.approval.approved and rig.helper.atc_blinker == 0
  assert rig.ovt.awaiting_approval and rig.ovt.approval.state == "release"
  torque(rig, None)
  rig.step()
  assert rig.ovt.approval.state == "waiting"
  press_once(rig, side)                 # a press that begins while the request is shown approves
  approved_lamp_requested(rig, side)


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


def test_mode2_safety_lost_on_the_press_frame_cancels_without_a_start(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.state.leftBlindspot = True
  torque(rig, 'left')            # BSD and the press on the same frame
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left BSD"
  assert not rig.ovt.approval.approved and not rig.ovt.torque_approved
  assert rig.helper.lane_change_state != LCS.laneChangeStarting
  assert rig.ovt.cancel_event.startswith("OVT cancel SIGNAL_LEFT: left BSD")
  rig.state.leftBlindspot = False
  # torque still held through the cooldown: nothing starts until a new request passes every check again
  for _ in range(frames(ovt_module.COOLDOWN_S)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
    assert rig.ovt.state in (S.IDLE, S.ARMED)


def test_mode2_approval_is_rechecked_on_the_start_frame(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  torque(rig, None)
  rig.step(frames(0.3))
  rig.state.leftRearLongDist, rig.state.leftRearLatDist = 20.0, 2.9   # far car shows up on the press frame
  torque(rig, 'left')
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
  assert rig.ovt.lanes.physical_lane_min >= 3 and rig.ovt.lanes.start_block_reason() == "bus lane layout unknown"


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
  ([90], False), ([95], False), ([97], False), ([98], True), ([99], True), ([100], True), ([110], True),
  ([110, 90], False), ([110, 97], False), ([110, 98], True), ([], True),
])
def test_mode2_return_speed_table(speeds, ok):
  assert policy_return_speed(MODE_APPROVAL, 100., speeds)[0] == ok


def test_mode2_return_speed_other_cases():
  assert policy_return_speed(MODE_APPROVAL, 100., []) == (True, "lane 2 empty (radar + corner)")
  assert policy_return_speed(MODE_APPROVAL, 100., [98, 120]) == (True, "lane 2 cars at or above set speed -2")
  assert policy_return_speed(MODE_APPROVAL, 100., [120, 97]) == (False, "lane 2 car below set speed -2")  # every car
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
  assert rig.ovt.reason == "lane 2 car below set speed -2"


@pytest.mark.parametrize("kph", [98., 100., 110., None])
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
  for _ in range(frames(ovt_module.APPROVAL_WAIT_MAX_S - 1.0)):
    rig.step()
    lamp_off_while_waiting(rig, 'right')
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
  ("slow car", "lane 2 car below set speed -2"),
])
def test_mode2_return_wait_is_released_and_torque_cannot_override(monkeypatch, cause, reason):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  torque(rig, None)
  rig.step(frames(0.3))
  torque(rig, 'right')            # the press and the lost condition on the same frame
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
  assert any("lane 2 car below set speed -2" in x and "cruise 100 lane2 [95@60] d-5" in x for x in notes)


# ───────────────────────── mode 2: waiting through a dropout ─────────────────────────

def far_left_dip(rig, on=True):
  """The model's far-left line probability dips (drive logs: 0.10-0.43 for 0.05-0.45 s)."""
  rig.model.laneLineProbs = [.2 if on else .95, .95, .95, .95]


def estimate_dropout(rig, on=True):
  """No valid OEM line data: the line color, and with it the bus-lane layout and the general lane, is unknown."""
  rig.state.laneLineInfoValid = not on


def test_mode2_a_short_far_left_dip_keeps_the_request_and_the_lane_number(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  far_left_dip(rig)
  for _ in range(frames(0.5)):      # as long as the dips on the drives: lane 1 was seen on half of the last second
    rig.step()
    assert rig.ovt.lanes.general_lane == 2 and rig.ovt.lanes.confidence == ln.LaneConfidence.HIGH
    assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.awaiting_approval
  rig.step(2)                       # it was not any more: the number stays, the start is held
  assert rig.ovt.lanes.general_lane == 2 and rig.ovt.state == S.SIGNAL_LEFT
  assert not rig.ovt.awaiting_approval and not rig.ovt.start_allowed


def test_mode2_estimate_dropout_holds_the_start_but_keeps_the_request(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  estimate_dropout(rig)
  torque(rig, 'left')               # the driver presses during the dropout: it approves nothing, nothing is lit
  for _ in range(frames(0.5)):
    rig.step()
    assert rig.ovt.state == S.SIGNAL_LEFT and not rig.ovt.awaiting_approval
    assert not rig.ovt.start_allowed and not rig.ovt.torque_approved
    lamp_off_while_waiting(rig, 'left')
  assert rig.ovt.lanes.general_lane == 0           # the estimate really dropped out
  estimate_dropout(rig, False)
  torque(rig, None)
  for _ in range(frames(1.5)):
    rig.step()
    if rig.ovt.awaiting_approval:
      break
  # the session's lane is shown again: accepted before CONFIRM_S (still LOW), the request was never ended
  assert rig.ovt.awaiting_approval and rig.ovt.lanes.confidence == ln.LaneConfidence.LOW
  assert rig.ovt.lanes.general_lane == rig.ovt.session.start_general
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_mode2_dropout_longer_than_the_hold_ends_the_request(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  estimate_dropout(rig)
  cancels = []
  for i in range(frames(3.0)):
    rig.step()
    if rig.ovt.cancel_event:
      cancels.append((i, rig.ovt.cancel_event))
    if rig.ovt.state == S.IDLE:
      break
  assert rig.ovt.state == S.IDLE and rig.helper.atc_blinker == 0
  assert len(cancels) == 1
  frame, event = cancels[0]
  limit = frames(ovt_module.APPROVAL_TRIGGER_LOST_S)
  assert limit - 1 <= frame <= limit + 1          # frame counts from 0: ended at the 2.0 s mark, not before
  assert event.startswith("OVT cancel SIGNAL_LEFT: ")
  assert rig.ovt.reason in ovt_module.LANE_DROPOUT_REASONS + ovt_module.LANE_VIEW_REASONS
  assert rig.helper.desireLog == event


def test_mode2_a_car_still_ends_the_request_at_once_during_a_dropout(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  far_left_dip(rig)
  rig.step(frames(0.3))
  assert rig.ovt.state == S.SIGNAL_LEFT
  rig.state.leftBlindspot = True
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left BSD"
  assert rig.helper.lane_change_state != LCS.laneChangeStarting


def test_mode2_line_type_flicker_does_not_end_the_request(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.state.leftLaneLine = WHITE_SOLID   # the OEM camera reads the dashed line solid for a moment
  torque(rig, 'left')
  for _ in range(frames(0.4)):
    rig.step()
    assert rig.ovt.state == S.SIGNAL_LEFT and not rig.ovt.start_allowed and not rig.ovt.approval.approved
    lamp_off_while_waiting(rig, 'left')
  rig.state.leftLaneLine = WHITE_DASHED
  for _ in range(frames(0.5)):            # shown again with the press still held: a press from the hold never counts
    rig.step()
    assert rig.ovt.awaiting_approval and rig.ovt.approval.state == "release"
    lamp_off_while_waiting(rig, 'left')
  torque(rig, None)
  rig.step()
  press_once(rig, 'left')                 # released and pressed again while shown: it approves
  approved_lamp_requested(rig, 'left')
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


def test_mode2_a_solid_line_that_stays_ends_the_request(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.state.leftLaneLine = WHITE_SOLID
  assert rig.run_until(S.IDLE, ovt_module.APPROVAL_TRIGGER_LOST_S + 0.2)
  assert rig.ovt.reason == "left line not dashed"


def test_mode1_still_ends_at_once_on_a_lost_lane(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeDelay=30)     # 3 s: the automatic start waits
  rig.to_signal_left()
  rig.step(frames(0.3))
  assert rig.ovt.state == S.SIGNAL_LEFT
  rig.state.leftLaneLine = WHITE_SOLID
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "left line not dashed"


def test_mode1_trigger_lost_is_unchanged(monkeypatch):
  rig = Rig(monkeypatch, LaneChangeDelay=30)
  rig.to_signal_left()
  rig.step(frames(0.3))
  rig.lead(dist=60., kph=105.)                    # the lead is no longer slow
  assert rig.run_until(S.IDLE, ovt_module.TRIGGER_LOST_S + 0.15)
  assert rig.ovt.reason == "lead not slow"


def test_mode2_other_trigger_losses_keep_the_short_limit(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  rig.lead(dist=60., kph=105.)
  assert rig.run_until(S.IDLE, ovt_module.TRIGGER_LOST_S + 0.15)
  assert rig.ovt.reason == "lead not slow"


def test_mode2_flickering_request_is_bounded(monkeypatch):
  rig = mode2(monkeypatch)
  awaiting_left(rig)
  elapsed = 0.3
  while rig.ovt.state == S.SIGNAL_LEFT and elapsed < 20.0:
    rig.state.leftLaneLine = WHITE_SOLID
    rig.step(frames(1.5))
    rig.state.leftLaneLine = WHITE_DASHED
    rig.step()
    elapsed += 1.55
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == "no driver approval"
  assert elapsed <= ovt_module.APPROVAL_WAIT_MAX_S + ovt_module.APPROVAL_TRIGGER_LOST_S + 1.6


def test_mode2_return_lane_view_flicker_keeps_the_request(monkeypatch):
  rig = lane1(monkeypatch)
  awaiting_right(rig)
  rig.state.rightLaneLine = WHITE_SOLID
  for _ in range(frames(0.4)):
    rig.step()
    assert rig.ovt.state == S.SIGNAL_RIGHT and not rig.ovt.start_allowed
    lamp_off_while_waiting(rig, 'right')
  rig.state.rightLaneLine = WHITE_DASHED
  rig.step()                              # shown again: a press must begin after this frame
  press_once(rig, 'right')
  approved_lamp_requested(rig, 'right')
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


class _Lanes:
  """LaneNumber stand-in for _approval_lane_block."""
  def __init__(self, general, confidence, shown=""):
    self.in_bus_lane, self.mismatch, self.renumber_hold = False, "", 0.0
    self.general_lane, self.general_lane_count, self.confidence = general, 3, confidence
    self.physical_lane_min, self.bus_lane = general, ln.BusLane.ABSENT
    self.shown = shown

  def in_lane(self, *_):
    return self.shown


@pytest.mark.parametrize("state,origin,shown,blocked", [
  (S.SIGNAL_LEFT, "overtake", "", False),                    # the session's own lane again (LOW): accepted
  (S.SIGNAL_LEFT, "overtake", "not general lane 2", True),   # another lane (LOW): not
  (S.ARMED, "overtake", "", True),                           # before the request: HIGH still needed
  (S.SIGNAL_LEFT, "lane 1", "", True),
])
def test_low_confidence_is_accepted_only_for_the_session_lane(state, origin, shown, blocked):
  policy = AutoOvertake()
  policy.mode = MODE_APPROVAL
  policy.session = ovt_module.OvertakeSession(2, 2, ln.LaneLayout(ln.BusLane.ABSENT, 0, 0), origin=origin)
  policy.state = state
  policy.lanes = _Lanes(2, ln.LaneConfidence.LOW, shown)
  assert (policy._approval_lane_block() == "lane number not confirmed") == blocked
  policy.lanes = _Lanes(2, ln.LaneConfidence.HIGH, shown)
  assert policy._approval_lane_block() == ""


# ───────────────────────── torque approval unit ─────────────────────────

class _Torque:
  def __init__(self, pressed=False, value=0.):
    self.steeringPressed, self.steeringTorque = pressed, value


def step_approval(approval, carstate, direction, shown):
  """One frame as AutoOvertake runs it: track() first, then update() while the request waits."""
  approval.track(carstate)
  return approval.update(direction, shown)


@pytest.mark.parametrize("direction,pressed,value,approved", [
  (BLINKER_LEFT, True, 1., True),
  (BLINKER_LEFT, True, -1., False),     # the wrong way
  (BLINKER_LEFT, False, 300., False),   # torque without steeringPressed (under the threshold or too short)
  (BLINKER_LEFT, True, 0., False),
  (BLINKER_RIGHT, True, -1., True),
  (BLINKER_RIGHT, True, 1., False),
  (BLINKER_RIGHT, False, -300., False),
])
def test_torque_approval_is_the_lane_change_torque_condition(direction, pressed, value, approved):
  # DesireHelper: torque_applied = steeringPressed and (torque > 0 left / torque < 0 right), on the frame.
  approval = TorqueApproval()
  assert not step_approval(approval, _Torque(), direction, shown=True)   # the request shows, nothing pressed
  assert step_approval(approval, _Torque(pressed, value), direction, shown=True) == approved
  assert approval.approved == approved
  assert approval.state == ("approved" if approved else "waiting")
  assert not step_approval(approval, _Torque(), direction, shown=True)   # released: a given approval is kept
  assert approval.approved == approved
  approval.reset()
  assert not approval.approved and approval.state == "waiting"


def test_torque_approval_counts_only_a_press_that_begins_while_shown_and_once():
  approval = TorqueApproval()
  free, press = _Torque(), _Torque(True, 1.)
  assert not step_approval(approval, free, BLINKER_LEFT, shown=False)
  assert not step_approval(approval, press, BLINKER_LEFT, shown=False)   # begins while held (not shown)
  for _ in range(5):
    assert not step_approval(approval, press, BLINKER_LEFT, shown=True)  # shown later: a press from before never counts
    assert approval.state == "release"
  assert not step_approval(approval, free, BLINKER_LEFT, shown=True)     # released
  assert approval.state == "waiting"
  assert step_approval(approval, press, BLINKER_LEFT, shown=True)        # a new press approves
  assert not step_approval(approval, press, BLINKER_LEFT, shown=True)    # once: True only on the approving frame
  approval.age = 0.7
  approval.withdraw()                                                     # lamp not lit, a check failed or expired
  assert not approval.approved and approval.age == 0.0
  for _ in range(5):
    assert not step_approval(approval, press, BLINKER_LEFT, shown=True)  # the same press does not approve again
    assert approval.state == "release"
  assert not step_approval(approval, free, BLINKER_LEFT, shown=True)     # released
  assert approval.state == "waiting"
  assert step_approval(approval, press, BLINKER_LEFT, shown=True)        # a new press does


def test_torque_approval_ignores_a_press_before_the_request_or_on_its_first_frame():
  # before the request (ARMED, PASSING, RETURN_WAIT) only track() runs: the press is followed, not counted
  approval = TorqueApproval()
  approval.track(_Torque(True, 1.))
  approval.track(_Torque(True, 1.))
  assert not approval.update(BLINKER_LEFT, shown=True)    # the request shows with the press held
  assert approval.state == "release"
  # a press that begins on the very frame the request first shows came before it too
  approval = TorqueApproval()
  approval.track(_Torque())
  assert not step_approval(approval, _Torque(True, 1.), BLINKER_LEFT, shown=True)
  assert approval.state == "release"
  # the same after a hold: the press must begin once the request is shown again
  approval = TorqueApproval()
  assert not step_approval(approval, _Torque(), BLINKER_LEFT, shown=False)
  assert not step_approval(approval, _Torque(True, 1.), BLINKER_LEFT, shown=True)
  assert not step_approval(approval, _Torque(), BLINKER_LEFT, shown=True)
  assert step_approval(approval, _Torque(True, 1.), BLINKER_LEFT, shown=True)
  # a new state (or the mode changed) resets the approval but keeps the press history
  approval.reset()
  assert not step_approval(approval, _Torque(), BLINKER_RIGHT, shown=True)
  approval.track(_Torque(True, -1.))
  approval.reset()
  for _ in range(3):
    assert not step_approval(approval, _Torque(True, -1.), BLINKER_RIGHT, shown=True)   # held across the reset
    assert approval.state == "release"


def test_auto_overtake_follows_the_press_on_every_frame():
  src = (ROOT / "selfdrive/controls/lib/desire_lib/auto_overtake.py").read_text()
  body = src[src.index("  def update(self, *, carstate"):]
  body = body[body.index('"""', body.index('"""') + 3) + 3:]
  assert body.lstrip().startswith("self.approval.track(carstate)")   # before any early return


# ───────────────────────── HUD ─────────────────────────

def test_every_published_state_has_a_hud_label():
  # ms-xy1.0: auto_overtake_hud.h is the raylib UI's carrot_hud.auto_overtake_hud module.
  from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud
  for state, label in ((1, "추월 대기"), (2, "추월 중"), (3, "복귀 대기"), (4, "추월: 좌측 조향"), (5, "복귀: 우측 조향")):
    assert auto_overtake_hud.label(state) == label
  policy = AutoOvertake()
  policy.mode = MODE_APPROVAL
  policy._set_state(S.SIGNAL_LEFT)
  assert policy.display_state == 2          # not shown yet (held): no torque request shown
  policy.awaiting_approval = True
  assert policy.display_state == 4
  policy._set_state(S.SIGNAL_RIGHT)
  policy.awaiting_approval = True
  assert policy.display_state == 5
  policy.mode = MODE_AUTO
  assert policy.display_state == 3          # mode 1 never shows a torque request


# ───────────────────────── mode 2: the real turn signal only after the approval ─────────────────────────

def waiting(monkeypatch, side, **params):
  """A mode 2 request shown and waiting for torque: overtake (left) from general lane 2, return (right) in lane 1."""
  if side == 'left':
    rig = mode2(monkeypatch, **params)
    awaiting_left(rig)
  else:
    rig = lane1(monkeypatch, **params)
    awaiting_right(rig)
  return rig


def set_lamp(rig, side, on):
  rig.lamp_follows_request = False
  rig.state.leftBlinker = rig.state.leftBlinkerLampRaw = on and side == 'left'
  rig.state.rightBlinker = rig.state.rightBlinkerLampRaw = on and side == 'right'


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_waiting_never_lights_the_turn_signal(monkeypatch, side):
  rig = waiting(monkeypatch, side)
  signal = S.SIGNAL_LEFT if side == 'left' else S.SIGNAL_RIGHT
  shown = 4 if side == 'left' else 5
  for _ in range(frames(ovt_module.APPROVAL_WAIT_MAX_S - 0.5)):
    rig.step()
    assert rig.ovt.state == signal and rig.helper.auto_overtake_state == shown
    lamp_off_while_waiting(rig, side)
    assert not rig.state.leftBlinkerLampRaw and not rig.state.rightBlinkerLampRaw   # the car never lit one
    assert rig.helper.desire == log.Desire.none


def test_mode2_cluster_lane_blinks_at_the_unchanged_0_7s_rate_while_waiting(monkeypatch):
  from types import SimpleNamespace
  from opendbc.car import DT_CTRL
  from opendbc.car.hyundai import hyundaicanfd
  from opendbc.car.hyundai.blinker_kick import LAMP_PERIOD
  rig = waiting(monkeypatch, 'left')
  assert LAMP_PERIOD == 0.70
  meta = SimpleNamespace(clusterLaneIntentDirection=rig.helper.cluster_lane_intent_direction)
  cs = SimpleNamespace(out=SimpleNamespace(blinkerLever=0), MD_valid=True, MD=SimpleNamespace(meta=meta))
  cc = SimpleNamespace(enabled=True)
  values = [hyundaicanfd.cluster_lane_display_value(cc, cs, frame) for frame in range(140)]
  period = round(LAMP_PERIOD / DT_CTRL)
  assert period == 70
  # ms-xy 7cfe13444: the idle and the opposite lane stay grey (0), only the requested side pulses (1 = left).
  assert values[:35] == [0] * 35 and values[35:70] == [1] * 35 and values[70:140] == values[:70]   # left lane blinks


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_one_momentary_press_approves_and_the_start_waits_for_the_lit_lamp(monkeypatch, side):
  rig = waiting(monkeypatch, side)
  set_lamp(rig, side, False)          # the car does not show the lamp yet
  logs = []
  press_once(rig, side)
  logs.append(rig.helper.desireLog)
  approved_lamp_requested(rig, side)
  blinker = 1 if side == 'left' else 2
  for _ in range(frames(0.6)):        # torque released, lamp still dark: the approval is kept, nothing starts
    rig.step()
    logs.append(rig.helper.desireLog)
    assert rig.ovt.approval.approved and not rig.ovt.lamp_confirmed and not rig.ovt.start_allowed
    assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
    assert rig.helper.atc_blinker == blinker and rig.helper.lane_change_state == LCS.preLaneChange
  assert any(x.startswith(f"OVT M2 approved {side}: lamp requested") for x in logs)
  set_lamp(rig, side, True)           # the lamp is seen lit
  rig.step()
  assert rig.ovt.lamp_confirmed and rig.ovt.torque_approved
  expected_accel = OVERTAKE_ACCEL_ACTIVE if side == "left" else OVERTAKE_ACCEL_INHIBIT
  assert rig.helper.auto_overtake_accel_state == expected_accel
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert rig.run_until(S.CHANGING_LEFT if side == 'left' else S.CHANGING_RIGHT, 0.2)
  assert rig.helper.auto_overtake_accel_state == expected_accel
  assert rig.helper.atc_blinker == blinker


def test_mode2_lane_change_delay_counts_from_the_lit_lamp(monkeypatch):
  rig = waiting(monkeypatch, 'left', LaneChangeDelay=10)     # 1.0 s
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  started = None
  for i in range(frames(2.0)):
    rig.step()
    if rig.helper.lane_change_state == LCS.laneChangeStarting:
      started = i
      break
  assert started is not None and frames(1.0) - 1 <= started <= frames(1.0) + 2


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_lamp_not_lit_withdraws_the_approval(monkeypatch, side):
  rig = waiting(monkeypatch, side)
  set_lamp(rig, side, False)          # the lamp never lights
  torque(rig, side)                   # the driver keeps pressing
  rig.step()
  approved_lamp_requested(rig, side)
  logs = []
  withdrawn = None
  for i in range(frames(2.0)):
    rig.step()
    logs.append(rig.helper.desireLog)
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
    if not rig.ovt.approval.approved:
      withdrawn = i
      break
  limit = frames(ovt_module.LAMP_CONFIRM_TIMEOUT_S)
  assert withdrawn is not None and limit - 2 <= withdrawn <= limit + 1
  assert any(f"OVT M2 approval withdrawn ({side}): lamp not lit" in x for x in logs)
  assert rig.ovt.state == (S.SIGNAL_LEFT if side == 'left' else S.SIGNAL_RIGHT)   # the request still waits
  assert rig.helper.atc_blinker == 0 and rig.ovt.request == BLINKER_NONE
  rig.step()
  lamp_off_while_waiting(rig, side)
  # the same press, still held, does not approve again
  for _ in range(frames(0.5)):
    rig.step()
    assert not rig.ovt.approval.approved and rig.ovt.approval.state == "release"
    lamp_off_while_waiting(rig, side)
  torque(rig, None)
  rig.step()
  press_once(rig, side)               # a new press does
  approved_lamp_requested(rig, side)


def test_mode2_lamp_that_stops_withdraws_the_approval(monkeypatch):
  rig = waiting(monkeypatch, 'left', LaneChangeDelay=30)     # 3 s: the start still waits when the lamp stops
  press_once(rig, 'left')
  rig.step(3)
  assert rig.ovt.lamp_confirmed and rig.ovt.approval.approved
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_ACTIVE
  set_lamp(rig, 'left', False)
  withdrawn = None
  for i in range(frames(2.0)):
    rig.step()
    if not rig.ovt.approval.approved:
      withdrawn = i
      break
  assert withdrawn is not None
  assert frames(ovt_module.LAMP_LOST_S) - 2 <= withdrawn <= frames(ovt_module.LAMP_LOST_S) + 1
  assert rig.ovt.reason == "approval withdrawn: lamp stopped" and rig.ovt.state == S.SIGNAL_LEFT
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state != LCS.laneChangeStarting


@pytest.mark.parametrize("delay", [0, 10, 20])   # LaneChangeDelay 0 / 1.0 / 2.0 s
def test_mode2_approval_expires_5s_plus_the_lane_change_delay_without_a_start(monkeypatch, delay):
  rig = waiting(monkeypatch, 'left', LaneChangeDelay=delay)
  # DesireHelper's own start checks (target lane / side object) keep refusing the start
  monkeypatch.setattr(AutoOvertake, "torque_approved", property(lambda self: False))
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  validity = ovt_module.APPROVAL_START_MAX_S + delay / 10.
  withdrawn = None
  for i in range(frames(validity + 1.0)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
    if not rig.ovt.approval.approved:
      withdrawn = i
      break
    assert rig.helper.atc_blinker == 1 and rig.ovt.state == S.SIGNAL_LEFT   # the approval holds the whole time
  assert withdrawn is not None
  assert frames(validity) - 2 <= withdrawn <= frames(validity) + 1
  assert rig.ovt.reason == "approval withdrawn: approval expired" and rig.ovt.state == S.SIGNAL_LEFT
  assert rig.helper.atc_blinker == 0 and rig.ovt.lamp == BLINKER_NONE
  rig.step()
  assert rig.helper.lane_change_state == LCS.off
  # the time the approval held is not waiting time: the request still asks, and a new press approves again
  for _ in range(frames(0.5)):
    rig.step()
    assert rig.ovt.state == S.SIGNAL_LEFT and rig.ovt.awaiting_approval
    lamp_off_while_waiting(rig, 'left')
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')


@pytest.mark.parametrize("cause,reasons", [
  ("solid line", ("left line not dashed",)),
  ("estimate dropout", ovt_module.LANE_DROPOUT_REASONS),
])
def test_mode2_a_held_check_after_the_approval_withdraws_it(monkeypatch, cause, reasons):
  rig = waiting(monkeypatch, 'left')
  set_lamp(rig, 'left', False)
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  if cause == "solid line":
    rig.state.leftLaneLine = WHITE_SOLID
  else:
    estimate_dropout(rig)
  set_lamp(rig, 'left', True)          # the lamp lights on the same frame: the check still wins
  rig.lamp_follows_request = True
  for _ in range(frames(0.6)):
    rig.step()
    assert rig.helper.lane_change_state != LCS.laneChangeStarting
    if not rig.ovt.approval.approved:
      break
  assert rig.ovt.reason in [f"approval withdrawn: start held ({x})" for x in reasons]
  assert rig.ovt.state == S.SIGNAL_LEFT
  rig.step()
  lamp_off_while_waiting(rig, 'left')
  # the request is shown again once the check passes; a new press is needed
  rig.state.leftLaneLine = WHITE_DASHED
  estimate_dropout(rig, False)
  for _ in range(frames(1.5)):
    rig.step()
    if rig.ovt.awaiting_approval:
      break
  assert rig.ovt.awaiting_approval and not rig.ovt.approval.approved
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("cause,reason", [
  ("bsd", "left BSD"),
  ("far rear", "left rear car approaching from far"),
  ("front corner", "left front corner gap"),
  ("opposite torque", "driver steering"),
  ("lever", "driver"),
])
def test_mode2_cancel_after_the_approval_turns_everything_off(monkeypatch, cause, reason):
  rig = waiting(monkeypatch, 'left')
  set_lamp(rig, 'left', False)
  press_once(rig, 'left')
  approved_lamp_requested(rig, 'left')
  if cause == "bsd":
    rig.state.leftBlindspot = True
  elif cause == "far rear":
    rig.state.leftRearLongDist, rig.state.leftRearLatDist = 20.0, 2.9
  elif cause == "front corner":
    rig.state.leftLongDist = 15.0
  elif cause == "opposite torque":
    torque(rig, 'right')
  else:
    rig.state.blinkerLever = 1
  rig.step()
  assert rig.ovt.state == S.IDLE and rig.ovt.reason == reason
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  assert not rig.ovt.approval.approved and rig.helper.atc_blinker == 0
  assert rig.helper.lane_change_state == LCS.off
  assert rig.helper.cluster_lane_intent_direction == BLINKER_NONE


def test_mode2_return_bsd_after_the_approval_goes_back_to_return_wait(monkeypatch):
  rig = waiting(monkeypatch, 'right')
  set_lamp(rig, 'right', False)
  press_once(rig, 'right')
  approved_lamp_requested(rig, 'right')
  rig.state.rightBlindspot = True
  rig.step()
  assert rig.ovt.state == S.RETURN_WAIT and rig.ovt.reason == "right BSD"
  assert not rig.ovt.approval.approved and rig.helper.atc_blinker == 0
  assert rig.helper.lane_change_state == LCS.off


def test_mode2_completion_restores_white_lanes_and_no_lamp(monkeypatch):
  rig = waiting(monkeypatch, 'left')
  press_once(rig, 'left')
  assert rig.run_until(S.CHANGING_LEFT, 0.5)
  finish_left(rig)
  assert rig.run_until(S.RETURN_WAIT, 3.0)
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_ACTIVE    # passing goes on in lane 1 ...
  assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
  rig.step(frames(ovt_module.PASS_OVER_S) + 1)
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT   # ... until no lane-2 car is left to pass
  awaiting_right(rig)                 # the return asks again: no lamp until the right press
  press_once(rig, 'right')
  assert rig.run_until(S.CHANGING_RIGHT, 0.5)
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  rig.geometry(LANE2_LINES, LANE2_EDGES)
  rig.state.leftLaneLine = WHITE_DASHED
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"
  for _ in range(frames(1.0)):
    rig.step()
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
    assert rig.helper.cluster_lane_intent_direction == BLINKER_NONE and rig.helper.auto_overtake_state == 0


def test_desire_helper_never_lights_a_pending_mode2_request(monkeypatch):
  # Even if the policy put a direction out while it waits, DesireHelper neither requests nor lights it.
  rig = waiting(monkeypatch, 'left')
  update = AutoOvertake.update

  def leaky(self, **kwargs):
    update(self, **kwargs)
    if self.approval_pending:
      self.request = self.lamp = BLINKER_LEFT
  monkeypatch.setattr(AutoOvertake, "update", leaky)
  for _ in range(frames(1.0)):
    rig.step()
    assert rig.ovt.approval_pending and rig.ovt.lamp == BLINKER_LEFT
    assert rig.helper.atc_blinker == 0 and rig.helper.lane_change_state == LCS.off
    assert rig.helper.cluster_lane_intent_direction == BLINKER_LEFT


def test_mode1_still_lights_the_lamp_with_the_request(monkeypatch):
  rig = Rig(monkeypatch)
  assert rig.run_until(S.ARMED, 8.0)
  assert rig.run_until(S.SIGNAL_LEFT, 1.5)
  # the entry frame: request and lamp at once, no approval involved
  assert rig.ovt.lamp == BLINKER_LEFT and rig.ovt.request == BLINKER_LEFT and not rig.ovt.approval_pending
  assert rig.helper.atc_blinker == 1 and rig.helper.lane_change_state == LCS.preLaneChange
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_ACTIVE
  assert rig.run_until(S.CHANGING_LEFT, 1.0)


# ───────────────────────── mode 2: steer prompt while waiting ─────────────────────────

def selfdrived_event(rig):
  """The lane-change alert selfdrived adds for this model frame (lane_change_alert.lane_change_event)."""
  from openpilot.selfdrive.selfdrived.lane_change_alert import lane_change_event
  h = rig.helper
  return lane_change_event(h.lane_change_state, h.lane_change_direction, h.lane_change_wait_reason,
                           h.auto_overtake_state, rig.state.leftBlindspot, rig.state.rightBlindspot)


def test_overtake_request_event_table():
  from openpilot.selfdrive.selfdrived.lane_change_alert import overtake_request_event
  EventName = log.OnroadEvent.EventName
  assert overtake_request_event(4, False, False) == EventName.preLaneChangeLeft
  assert overtake_request_event(5, False, False) == EventName.preLaneChangeRight
  assert overtake_request_event(4, True, False) == EventName.laneChangeBlocked    # that side's raw blindspot
  assert overtake_request_event(4, False, True) == EventName.preLaneChangeLeft    # the other side's does not matter
  assert overtake_request_event(5, False, True) == EventName.laneChangeBlocked
  for state in (0, 1, 2, 3, 8, None, "x"):
    assert overtake_request_event(state, False, False) is None


def test_lane_change_event_keeps_the_fsm_alerts():
  from openpilot.selfdrive.selfdrived.lane_change_alert import lane_change_event, pre_lane_change_event
  EventName, LCD = log.OnroadEvent.EventName, log.LaneChangeDirection
  for reason in range(5):   # preLaneChange: exactly the existing rule, whatever the overtake state
    for ovt in (0, 4, 5):
      assert lane_change_event(LCS.preLaneChange, LCD.right, reason, ovt, False, False) == \
        pre_lane_change_event(LCD.right, False, False, reason)
  for state in (LCS.laneChangeStarting, LCS.laneChangeFinishing):
    assert lane_change_event(state, LCD.left, 0, 4, False, False) == EventName.laneChange
  assert lane_change_event(LCS.off, LCD.none, 0, 0, False, False) is None
  assert lane_change_event(LCS.off, LCD.none, 0, 2, False, False) is None          # approved / mode 1: no prompt
  assert lane_change_event(LCS.off, LCD.none, 0, 4, False, False) == EventName.preLaneChangeLeft
  assert lane_change_event(LCS.off, LCD.none, 0, 5, False, False) == EventName.preLaneChangeRight


@pytest.mark.parametrize("side", ["left", "right"])
def test_mode2_waiting_shows_the_steer_prompt_with_the_lamp_off(monkeypatch, side):
  EventName = log.OnroadEvent.EventName
  prompt = EventName.preLaneChangeLeft if side == 'left' else EventName.preLaneChangeRight
  rig = waiting(monkeypatch, side)
  for _ in range(frames(2.0)):
    rig.step()
    lamp_off_while_waiting(rig, side)
    assert selfdrived_event(rig) == prompt
  set_lamp(rig, side, False)
  press_once(rig, side)
  approved_lamp_requested(rig, side)
  assert selfdrived_event(rig) is None          # approved: no longer asks for torque while the lamp comes on
  set_lamp(rig, side, True)
  rig.step()
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert selfdrived_event(rig) == EventName.laneChange


def test_mode2_steer_prompt_ends_with_the_request(monkeypatch):
  rig = waiting(monkeypatch, 'left')
  assert selfdrived_event(rig) == log.OnroadEvent.EventName.preLaneChangeLeft
  torque(rig, 'right')                          # opposite torque cancels: the prompt goes with it
  rig.step()
  assert rig.ovt.state == S.IDLE and selfdrived_event(rig) is None


def test_mode2_held_request_shows_no_prompt(monkeypatch):
  rig = waiting(monkeypatch, 'left')
  rig.state.leftLaneLine = WHITE_SOLID          # held (not shown): no torque request, no prompt
  rig.step(2)
  assert rig.ovt.state == S.SIGNAL_LEFT and not rig.ovt.awaiting_approval
  assert rig.helper.auto_overtake_state == 2 and selfdrived_event(rig) is None
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT


def test_selfdrived_uses_the_shared_lane_change_event():
  src = (ROOT / "selfdrive/selfdrived/selfdrived.py").read_text()
  call = ("event = lane_change_event(meta.laneChangeState, meta.laneChangeDirection, meta.laneChangeWaitReason,\n" +
          "                              meta.autoOvertakeState, CS.leftBlindspot, CS.rightBlindspot)")
  assert call in src
  assert "pre_lane_change_event(" not in src


def test_ui_draws_the_waiting_steer_icon():
  # ms-xy1.0: the raylib desire icons draw the steer prompt of a mode 2 request waiting for torque, with the
  # lane-change FSM and the turn signal still off (ms-xy carrot.cc DesireDrawer).
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.carrot_hud import auto_overtake_hud
  from openpilot.selfdrive.ui.onroad.desire_draw import desire_icons
  assert auto_overtake_hud.waiting_steer_direction(auto_overtake_hud.STEER_LEFT, 0) == 1
  assert auto_overtake_hud.waiting_steer_direction(auto_overtake_hud.STEER_RIGHT, 0) == 2
  for fsm in (1, 2, 3):   # a lane change the FSM runs keeps its own icon
    assert auto_overtake_hud.waiting_steer_direction(auto_overtake_hud.STEER_LEFT, fsm) == 0
  car_state = SimpleNamespace(leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False)
  for state, arrow in ((auto_overtake_hud.STEER_LEFT, "lane_change_l"), (auto_overtake_hud.STEER_RIGHT, "lane_change_r")):
    meta = SimpleNamespace(laneChangeState=0, laneChangeDirection=0, autoOvertakeState=state, laneChangeWaitReason=0)
    names = [icon.name for icon in desire_icons(meta, car_state, "", 0)]
    assert names == ["steer", arrow]


@pytest.mark.parametrize("cause", ["bsd", "opposite torque", "invalid lamp feedback"])
def test_mode2_confirmed_lamp_then_cancel_or_hold_inhibits_boost(monkeypatch, cause):
  rig = waiting(monkeypatch, 'left', LaneChangeDelay=30)
  press_once(rig, 'left')
  rig.step(3)
  assert rig.ovt.lamp_confirmed
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_ACTIVE
  if cause == "bsd":
    rig.state.leftBlindspot = True
  elif cause == "opposite torque":
    torque(rig, 'right')
  else:
    rig.state.blinkerLampFeedbackValid = False
  rig.step()
  assert rig.helper.auto_overtake_accel_state == OVERTAKE_ACCEL_INHIBIT
  assert rig.helper.lane_change_state != LCS.laneChangeStarting
