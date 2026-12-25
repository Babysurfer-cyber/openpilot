"""Auto overtake: general lane 2 -> general lane 1 -> general lane 2 on a highway, while the LFA ATC master toggle is on, regardless of the configured ATC mode.

This module only decides *when* to ask for a lane change and which turn signal to light. The lane change itself
runs through DesireHelper's existing FSM with the driver's own lane-change settings (LaneChangeNeedTorque,
LaneChangeDelay), except that BSD is always honored for an automatic overtake or return.

States (display value in parentheses, see DISPLAY):
  IDLE           (0)  not active
  ARMED          (1)  start conditions held for TRIGGER_CONFIRM_S, waiting for lane 1 to stay clear   "추월 대기"
  SIGNAL_LEFT    (2)  left lamp requested, waiting for the lamp to light (and LaneChangeDelay)           "추월 중"
                      (mode 2: no lamp until the driver's torque approves; 4 while the request is shown)
  CHANGING_LEFT  (2)  lane change to lane 1 in progress                                                  "추월 중"
  PASSING        (2)  in lane 1 until a lane-2 car is measured 19 m behind (at most 60 s)                "추월 중"
  RETURN_WAIT    (3)  overtake done, waiting for lane 2 to stay clear                                    "복귀 대기"
  SIGNAL_RIGHT   (3)  right lamp requested (mode 2: after the approval; 5 while the request is shown)    "복귀 대기"
  CHANGING_RIGHT (3)  lane change back to lane 2 in progress                                             "복귀 대기"

Nothing here runs unless navLinkClass == 1 (highway) with fresh vehicle navigation data.

The overtaken car is confirmed behind by the OEM display corner radar (carState.rightRearLongDist / LatDist), not by
a radar track id: the front radar never reports a car behind ego, and the corner radar ids differ from the front
radar's. If none is measured within 60 s in lane 1, that confirmation is waived. A blue ego left line (bus-only
lane 1) never starts an overtake.

General lanes (lane_number.LaneNumber; whether a bus-only lane counts follows the BusLaneSchedule param: SHADOW
never counts it, APPLY counts it only once bus_lane_schedule confirms it closed):
  * An overtake starts only in general lane 2 with HIGH confidence. General lane 1, general lane 3+, an unknown lane
    number or bus-lane layout, a lane count mismatch and a single general lane are all refused.
  * The number comes from the lane estimate shared with ATC (LaneSides, DesireHelper.lane_context): short dips of a
    line probability no longer lose it. Whether there is a lane beside ego is still the camera's view of the moment
    (_lane_exists), which the estimate can only deny.
  * The start records an OvertakeSession: general lane 2, its physical lane, the lane layout (bus-only lane, map
    lane count) and the bus-only lane's operation, both as numbered and as scheduled. The left change must end in
    general lane 1 = that physical lane - 1 of the same layout; passing and the return run only while the estimate
    shows exactly that lane.
  * A return exists only inside a session that started in general lane 2. Driving in general lane 1 without one
    never creates a return.
  * The session's lanes keep the numbering of its start: a schedule that turns over during the overtake is logged,
    and the return still targets the same physical lane. A renumbering alone never starts an overtake.
  * A layout change ends the session at once; an estimate that stays lost for ESTIMATE_LOST_S ends it too. Neither
    picks a new target lane, and no extra lane change is made to fix a lane number: the driver returns.
  * After the return, the estimate must show the session's general lane 2 and physical lane again within
    RETURN_VERIFY_S. A mismatch is only recorded (and holds a new overtake off for RETURN_MISMATCH_COOLDOWN_S).
ATC, the ATC pre-lane move, one-touch and manual lane changes do not use any of this.

Modes (AutoOvertake param, overtake_mode()): 0 off, 1 automatic overtake and automatic return (the behavior above),
2 the driver approves each lane change with steering torque, 3 only a message: the driver changes lanes.
  * Both modes: the rear-side monitor (rear_side.RearSideMonitor) adds to the target-lane checks: a measured rear car
    in the adjacent lane, a car approaching from beyond the EV6's 20 m display range, a short time-to-contact, or
    rear data that cannot report a clear lane blocks; a new rear risk before the line aborts an automatic change.
    The front corner distance (left/rightLongDist) closer than the front gap blocks too.
  * Acceleration limit (accel_state, overtake_accel.py): raised from the left signal on and, in lane 1, until the lane-2
    cars are passed or the return is signaled, at most PASS_ACCEL_MAX_S (_update_passing; owner decision: ending it on
    arrival left the overtaken car beside ego for longer). An overtake that does not end in general lane 1 ends it.
  * Mode 1 return speed: no lane-2 car within RIGHT_LANE_SLOW_SCAN_M at or below cruise - 5 km/h (the set speed,
    not ego speed). Without a valid set speed, or with a front-right corner object the radar does not track (its
    speed is unknown), the return waits.
  * Mode 2 overtake: any general lane with a general lane on its left (general lane 2 confirmed, or the camera sees
    two or more real lanes on the left, where no bus-only lane can be the target); the same safety. Its trigger has
    its own thresholds: the lead 10 km/h or more below the set speed, and the nearest lane-1 car within 100 m at
    least 10 km/h faster than the lead (or none). While the request waits, no turn signal is lit and no lane-change
    request reaches the FSM: only the cluster blinks the lane on that side (cluster_intent_direction) and the HUD
    asks for torque (display 4/5). One momentary press toward the side approves (TorqueApproval: the torque
    condition of a lane change that needs torque, steeringPressed toward the side, beginning while the request is
    shown); it need not be held, and torque applied before the request showed never approves. Only then the lamp
    and the lane-change request go out (_approval_signal); the lane change starts once the lamp is seen lit and
    LaneChangeDelay passed, with every check passing again on the start frame. A lamp that does not light within
    LAMP_CONFIRM_TIMEOUT_S or stops, a check that holds the start, or no start within APPROVAL_START_MAX_S
    (+ LaneChangeDelay) withdraws the approval: the lamp goes off and the request waits for a new press (released
    first). No approval within APPROVAL_WAIT_MAX_S of shown request
    (left or right) ends the request and asks again only after NO_APPROVAL_COOLDOWN_S. While a request (left or
    right) waits, a lane-number dropout (the estimate unknown or not yet confirmed again) or a moment the camera
    loses the target lane or its dashed line (LANE_VIEW_REASONS) holds it and ends the request only after
    APPROVAL_TRIGGER_LOST_S, at most APPROVAL_WAIT_MAX_S + APPROVAL_TRIGGER_LOST_S after the request (waiting
    time); the session's own lane shown again is accepted before CONFIRM_S. A car (BSD, rear side, front gap), the
    opposite lamp or the driver's opposite torque still end it at once.
  * Mode 2 return: only from general lane 1 (HIGH), with or without an earlier overtake. Lane-2 cars within the
    scan range must all drive at or above the set speed - 2 km/h (condition A), or radar and front corner radar must
    both report the lane empty with healthy, fresh data (condition B). Right torque approves first, then the right
    lamp lights, as for the overtake.
  * Mode 3 (message only): judges when to overtake and when to return exactly like mode 2, but the request is only a
    message (display 6 left, 7 right) for at most APPROVAL_WAIT_MAX_S, shown again NO_APPROVAL_COOLDOWN_S later at the
    earliest. Nothing is requested, lit, blinked or accelerated, and torque approves nothing: request, lamp,
    start_allowed, accel_state and cluster_intent_direction stay idle in every state. The driver's lever, an ATC lane
    change or a lane change already running ends the message.
"""
from dataclasses import dataclass
from enum import IntEnum
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.desire_lib.constants import (BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
                                                                    OVERTAKE_ACCEL_IDLE, OVERTAKE_ACCEL_ACTIVE,
                                                                    OVERTAKE_ACCEL_INHIBIT)
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import OPERATION_TEXT, BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import BusLane, LaneConfidence, LaneLayout, LaneNumber
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import BusLaneMonitor, LanePosition, line_is_dashed
from openpilot.selfdrive.controls.lib.desire_lib.lane_sides import LEFT, RIGHT, LaneSides
from openpilot.selfdrive.controls.lib.desire_lib.rear_side import REAR_SAT_M, RearSideMonitor
from openpilot.selfdrive.controls.lib.desire_lib.side_state import side_bsd_data_valid

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

# start conditions
LEAD_MAX_DIST_M = 100.0
LEAD_MIN_SPEED_KPH = 60.0
LEAD_SLOWER_THAN_CRUISE_KPH = 15.0
RETURN_SLOWER_THAN_CRUISE_KPH = 5.0   # mode 1: a lane-2 car this much (or more) below the set speed holds the return
SPEED_EPS_KPH = 1e-3                  # Float32 radar speed rounding at the boundaries
LEFT_LANE_FASTER_KPH = 15.0
LEFT_LANE_SCAN_M = 150.0
ROUTE_MANEUVER_BLOCK_M = 2000.0
ROUTE_MANEUVER_PASSED_M = -200.0
# carrotMan.xDistToTurn beyond this is not a usable route distance (corrupt or uninitialized value).
ROUTE_DIST_PLAUSIBLE_M = 1_000_000.0
TRIGGER_CONFIRM_S = 3.0
TRIGGER_LOST_S = 0.5
LEAD_RADAR_GAP_S = 0.2          # the lead shown by the camera alone this long is still the car the radar just measured

# target-lane safety
SIDE_CLEAR_CONFIRM_S = 1.0
SIDE_FRONT_GAP_MIN_M = 25.0
SIDE_FRONT_GAP_TIME_S = 1.2
ADJ_LANE_MIN_LAT_M = 1.8
ADJ_LANE_MAX_LAT_M = 5.4
BSD_HOLD_S = 1.0

# turn signal
LAMP_CONFIRM_TIMEOUT_S = 1.0
LAMP_LOST_S = 1.5
START_WAIT_MAX_S = 10.0         # mode 1: allowed to start but not started (LaneChangeNeedTorque 1: no torque)
FSM_IDLE_MAX_S = 0.3            # the FSM must follow a signaled request

# passing / return
LANE1_MIN_S = 5.0
PASS_MARGIN_M = 14.0
TARGET_LENGTH_M = 5.0
REAR_PASSED_M = TARGET_LENGTH_M + PASS_MARGIN_M   # a lane-2 car at least this far behind ego
REAR_CLEARANCE_M = REAR_SAT_M   # 19.9/20.0 m: the display's end, the car is 20 m behind or farther (owner decision)
REAR_NEAR_HOLD_S = 2.0          # a lane-2 car closer than REAR_CLEARANCE_M blocks the return at least this long
REAR_MIN_DIST_M = 0.1           # display corner radar: 0 m means nothing detected
REAR_CONFIRM_TIMEOUT_S = 60.0   # in lane 1 this long without a car measured 19 m behind: stop waiting for one
RIGHT_LANE_SLOW_SCAN_M = 100.0
PASS_ACCEL_MAX_S = 20.0         # the raised acceleration limit goes on in lane 1 while passing, at most this long
PASS_OVER_S = 1.0               # ... and ends once no lane-2 car is left to pass for this long

COOLDOWN_S = 10.0

# mode 2 (driver approval)
MODE_OFF, MODE_AUTO, MODE_APPROVAL, MODE_ADVICE = 0, 1, 2, 3
DRIVER_MODES = (MODE_APPROVAL, MODE_ADVICE)  # the driver is asked or told: same start, return and hold rules
# Mode 2 has its own trigger thresholds; mode 1 keeps LEAD_SLOWER_THAN_CRUISE_KPH / LEFT_LANE_SCAN_M / LEFT_LANE_FASTER_KPH.
APPROVAL_LEAD_SLOWER_THAN_CRUISE_KPH = 10.0   # the lead this much (or more) below the set speed
APPROVAL_LEFT_LANE_SCAN_M = 100.0             # the nearest lane-1 car within this distance ...
APPROVAL_LEFT_LANE_FASTER_KPH = 10.0          # ... at least this much faster than the lead (no car: fast)
APPROVAL_WAIT_MAX_S = 5.0       # request shown (everything allowed): waiting for the driver's torque (overtake and return)
APPROVAL_START_MAX_S = 5.0      # approved: the lane change must start within this (+ LaneChangeDelay), lamp included
APPROVAL_RETURN_BELOW_CRUISE_KPH = 2.0   # return condition A: every lane-2 car at or above the set speed - this
NO_APPROVAL_COOLDOWN_S = 30.0   # no approval within APPROVAL_WAIT_MAX_S: do not ask again for this long
APPROVAL_TRIGGER_LOST_S = 2.0   # mode 2 request: a lane-number or lane-view dropout ends it only after this; the
                                # start is held meanwhile (other trigger losses: TRIGGER_LOST_S, a car: at once)
# _approval_lane_block reasons that only say the estimate dropped out for a moment (never a measured other lane)
LANE_DROPOUT_REASONS = ("lane number not confirmed", "lane number unknown", "bus lane layout unknown")
# target-lane reasons from the camera's view of the lane alone (never a measured car): held the same way in mode 2
LANE_VIEW_REASONS = ("no lane 1", "no lane 2", "left line not dashed", "right line not dashed",
                     "general lane 1 not confirmed")
LINE_TYPE_REASONS = ("left line not dashed", "right line not dashed")
CORNER_MATCH_M = 5.0            # a front corner object and a radar track this close (or within 10 %) are the same car
CORNER_MATCH_REL = 0.1

# general lanes
ESTIMATE_LOST_S = 3.0           # in lane 1: the session's lane not shown this long ends the session (no return)
RETURN_VERIFY_S = 8.0           # after the return: the session's general lane 2 must be shown again within this
RETURN_MISMATCH_COOLDOWN_S = 60.0

ATC_IDLE_TYPES = ("", "none")
V_CRUISE_MIN_KPH = 30.0
V_CRUISE_MAX_KPH = 200.0


class AtcPhase(IntEnum):
  """carrotMan.atcType (carrot_serv.update_auto_turn) split into what ATC is doing.

  NONE      no route maneuver ("", "none", "none prepare")
  PREPARE   "<maneuver> prepare": the maneuver is still beyond the ATC start distance (160-350 m); ATC is not acting
  ACTIVE    "<maneuver>": ATC acts inside the start distance (turn/fork/atc left/right, straight)
  CANCELED  "<maneuver> canceled": the driver paused the acting ATC maneuver
  A turn already made ("turn left/right done", carrot_serv atc_guidance.atc_turn_done_type) is NONE: ATC no longer acts.
  """
  NONE = 0
  PREPARE = 1
  ACTIVE = 2
  CANCELED = 3


class OvertakeState(IntEnum):
  IDLE = 0
  ARMED = 1
  SIGNAL_LEFT = 2
  CHANGING_LEFT = 3
  PASSING = 4
  RETURN_WAIT = 5
  SIGNAL_RIGHT = 6
  CHANGING_RIGHT = 7


# modelV2.meta.autoOvertakeState: 0 none, 1 추월 대기, 2 추월 중, 3 복귀 대기 (4-7: display_state)
DISPLAY = {
  OvertakeState.IDLE: 0,
  OvertakeState.ARMED: 1,
  OvertakeState.SIGNAL_LEFT: 2,
  OvertakeState.CHANGING_LEFT: 2,
  OvertakeState.PASSING: 2,
  OvertakeState.RETURN_WAIT: 3,
  OvertakeState.SIGNAL_RIGHT: 3,
  OvertakeState.CHANGING_RIGHT: 3,
}

# a mode 2 request without an answer, a mode 3 message shown to its end: the next one waits NO_APPROVAL_COOLDOWN_S
REQUEST_OVER = ("no driver approval", "message shown")

SIGNAL_STATES = (OvertakeState.SIGNAL_LEFT, OvertakeState.SIGNAL_RIGHT)
CHANGING_STATES = (OvertakeState.CHANGING_LEFT, OvertakeState.CHANGING_RIGHT)


@dataclass(frozen=True)
class OvertakeSession:
  """Recorded when the left lane change is requested: where the overtake started and on which road layout."""
  start_general: int
  start_physical: int
  layout: LaneLayout
  operation: BusOperation = BusOperation.ACTIVE        # how the bus-only lane was numbered (ACTIVE: excluded)
  bus_operation: BusOperation = BusOperation.UNKNOWN   # what the schedule said at the start
  origin: str = "overtake"   # "overtake": a left change started it; "lane 1": mode 2 found ego in general lane 1

  @property
  def summary(self) -> str:
    scheduled, numbered = OPERATION_TEXT[self.bus_operation], OPERATION_TEXT[self.operation]
    origin = "" if self.origin == "overtake" else f" from {self.origin}"
    return f"session G{self.start_general or '?'} P{self.start_physical or '?'}{origin} op:{scheduled}/num:{numbered}"

  @property
  def lane1_return(self) -> bool:
    """The left change ends in general lane 1, where a return is evaluated."""
    return self.target_general == 1

  @property
  def target_general(self) -> int:
    return self.start_general - 1

  @property
  def target_physical(self) -> int:
    return self.start_physical - 1

  @property
  def bus_lane_beyond_target(self) -> bool:
    """The bus-only lane is the next lane left of the target: a blue line there is expected once ego crossed."""
    return self.layout.bus_lane == BusLane.PRESENT and self.layout.bus_lane_position == self.target_physical - 1


class TorqueApproval:
  """Mode 2: one press of the driver's steering torque toward the requested side approves one lane change.

  The press is the torque condition of a lane change that needs torque (LaneChangeNeedTorque 1, DesireHelper
  torque_applied): carState.steeringPressed (EPS torque over the car's threshold) with the torque toward the side.
  Only a press that begins while the request is shown counts: its first frame is a shown frame and the request was
  already shown on the frame before. It is kept from then on: the driver need not keep steering. Torque applied
  before that never approves, however long it is held: before the request (ARMED, PASSING, RETURN_WAIT), while it
  is held (a dropout or a solid line), on the frame it first shows, or the press that gave an approval that was
  withdrawn (lamp not lit, a check failed, expired). The driver releases and presses again.
  track() follows the press on every frame (AutoOvertake.update calls it first), so the start of a press is known
  whatever the state.
  """
  def __init__(self) -> None:
    self.held = {BLINKER_LEFT: False, BLINKER_RIGHT: False}     # pressed toward the side on the last frame
    self.began = {BLINKER_LEFT: False, BLINKER_RIGHT: False}    # a press toward the side began on this frame
    self.reset()

  def reset(self) -> None:
    """No approval. The press history (held/began) is kept: a press held through it still cannot approve."""
    self.approved = False
    self.age = 0.0              # time since the approval
    self.release_needed = False  # a press is held that began too early: it must be released first
    self.was_shown = False      # the request was shown on the last waiting frame

  def withdraw(self) -> None:
    self.reset()

  @property
  def state(self) -> str:
    return "approved" if self.approved else "release" if self.release_needed else "waiting"

  @staticmethod
  def pressed(carstate, direction: int) -> bool:
    toward = carstate.steeringTorque > 0 if direction == BLINKER_LEFT else carstate.steeringTorque < 0
    return bool(carstate.steeringPressed) and toward

  def track(self, carstate) -> None:
    """Every frame, before anything else: which side's press is held and which began on this frame."""
    for direction in (BLINKER_LEFT, BLINKER_RIGHT):
      pressed = self.pressed(carstate, direction)
      self.began[direction] = pressed and not self.held[direction]
      self.held[direction] = pressed

  def update(self, direction: int, shown: bool) -> bool:
    """Called on every waiting frame, after track(). True on the frame the press approves."""
    was_shown, self.was_shown = self.was_shown, shown
    if self.approved:
      return False
    if shown and was_shown and self.began[direction]:
      self.approved = True
      self.age = 0.0
      self.release_needed = False
      return True
    self.release_needed = self.held[direction]
    return False


def _finite(value, default=math.nan) -> float:
  try:
    value = float(value)
  except (TypeError, ValueError):
    return default
  return value if math.isfinite(value) else default


def adjacent_lane_leads(leads):
  """Radar tracks centered in the adjacent lane (|dPath| 1.8 .. 5.4 m), nearest first."""
  result = []
  for lead in leads or ():
    if not getattr(lead, "status", False):
      continue
    d_rel = _finite(getattr(lead, "dRel", math.nan))
    v_lead = _finite(getattr(lead, "vLead", math.nan))
    d_path = abs(_finite(getattr(lead, "dPath", math.nan)))
    if math.isfinite(d_rel) and math.isfinite(v_lead) and d_rel > 0.0 and \
       ADJ_LANE_MIN_LAT_M <= d_path <= ADJ_LANE_MAX_LAT_M:
      result.append(lead)
  result.sort(key=lambda lead: float(lead.dRel))
  return result


def overtake_mode(raw) -> int:
  """AutoOvertake param -> mode. 0/1 keep their earlier meaning (off/on); only an explicit 2 selects driver approval
  and only an explicit 3 the message alone."""
  try:
    raw = int(raw)
  except (TypeError, ValueError):
    return MODE_OFF
  if raw in DRIVER_MODES:
    return raw
  return MODE_AUTO if raw > 0 else MODE_OFF


def rear_right_distance(carstate) -> float:
  """Display corner radar, rear right: distance (m) to the car behind ego in the right lane, 0 when there is none.

  The lateral distance is measured from ego's center line (unsigned), so a car following ego in its own lane
  (< 1.8 m) or two lanes over (> 5.4 m) is not a lane-2 car.
  """
  dist = _finite(getattr(carstate, "rightRearLongDist", 0.0), 0.0)
  lat = abs(_finite(getattr(carstate, "rightRearLatDist", 0.0), 0.0))
  if dist > REAR_MIN_DIST_M and ADJ_LANE_MIN_LAT_M <= lat <= ADJ_LANE_MAX_LAT_M:
    return dist
  return 0.0


def atc_phase(atc_type: str) -> AtcPhase:
  atc_type = str(atc_type).strip().lower()
  phase, base = AtcPhase.ACTIVE, atc_type
  for suffix, suffix_phase in ((" canceled", AtcPhase.CANCELED), (" prepare", AtcPhase.PREPARE)):
    if atc_type.endswith(suffix):
      phase, base = suffix_phase, atc_type[:-len(suffix)].strip()
      break
  if atc_type.endswith(" done"):
    return AtcPhase.NONE
  return AtcPhase.NONE if base in ATC_IDLE_TYPES else phase


def atc_acting(atc_type: str) -> bool:
  """ATC acts on a maneuver (or the driver paused it): an overtake yields. A distant "prepare" is not acting."""
  return atc_phase(atc_type) in (AtcPhase.ACTIVE, AtcPhase.CANCELED)


def route_maneuver_distance(carrotMan) -> tuple[bool, float]:
  """(a route maneuver is announced, its distance in m or nan when the distance is unusable)."""
  try:
    turn_info = int(getattr(carrotMan, "xTurnInfo", -1))
  except (TypeError, ValueError, OverflowError):
    return True, math.nan
  if turn_info <= 0:
    return False, math.nan
  dist = _finite(getattr(carrotMan, "xDistToTurn", math.nan))
  return True, dist if abs(dist) <= ROUTE_DIST_PLAUSIBLE_M else math.nan


class AutoOvertake:
  def __init__(self) -> None:
    self.lane = LanePosition()
    self.lanes = LaneNumber()
    self.sides: LaneSides | None = None   # the shared lane estimate (DesireHelper.lane_context), read only
    self.bus_lane = BusLaneMonitor()
    self.session: OvertakeSession | None = None
    self.session_bus_operation = BusOperation.UNKNOWN   # the last scheduled operation seen during the session
    self.lane_lost_timer = 0.0
    self.return_check: OvertakeSession | None = None   # the finished session whose return is being verified
    self.return_check_timer = 0.0
    self.return_result = ""
    self.log_event = ""              # one-frame record for DesireHelper's desireLog
    self.cancel_event = ""           # one-frame record of why a visible sequence ended (logged last)
    self.state = OvertakeState.IDLE
    self.state_timer = 0.0
    self.cooldown = 0.0
    self.retry_holdoff = 0.0

    self.trigger_timer = 0.0
    self.trigger_lost_timer = 0.0
    self.clear_timer = 0.0
    self.radar_lead: tuple[float, float] | None = None   # (dRel, vLead) of the last radar lead, LEAD_RADAR_GAP_S
    self.radar_lead_age = 0.0

    self.lamp_confirmed = False
    self.lamp_on_timer = 0.0         # time since the lamp was first seen on
    self.lamp_off_timer = 0.0        # time since the lamp was last seen on
    self.start_allowed_timer = 0.0
    self.approval_wait_timer = 0.0   # mode 2 request: shown and waiting for the driver's torque this long
    self.request_wait_timer = 0.0    # mode 2 request: waiting for the torque (shown or held, not approved) this long
    self.lane_view_timer = 0.0       # mode 2 request: the camera's view of the target lane lost this long
    self.fsm_idle_timer = 0.0
    self.seen_starting = False
    self.seen_finishing = False

    self.rear_confirmed = False      # a lane-2 car was measured >= REAR_PASSED_M behind since reaching lane 1
    self.rear_waived = False         # none was measured within REAR_CONFIRM_TIMEOUT_S: the return no longer waits
    self.rear_near_hold = 0.0        # a lane-2 car was measured closer than REAR_CLEARANCE_M behind
    self.rear_distance = 0.0
    self.passed = False
    self.lane1_timer = 0.0
    self.pass_accel_timer = 0.0      # after an automatic overtake reached lane 1: raised acceleration limit left
    self.pass_over_timer = 0.0       # no lane-2 car left to pass this long

    self.bsd_hold = {"left": 0.0, "right": 0.0}
    self.rear = {"left": RearSideMonitor("left"), "right": RearSideMonitor("right")}
    self.mode = MODE_AUTO
    self.approval = TorqueApproval()
    self.awaiting_approval = False   # mode 2: request shown (every check passed), waiting for the driver's torque
    self.return_speed = ""           # last return speed evaluation (diagnostics)
    self.return_note = ""            # mode 2 lane-1 evaluation reason last logged
    self.return_note_timer = 0.0

    # outputs
    self.request = BLINKER_NONE      # lane-change request for the FSM
    self.lamp = BLINKER_NONE         # turn signal to light (modelV2.meta.atcBlinker)
    self.start_allowed = False       # the FSM may start the requested lane change this frame
    self.reason = ""

  # ───────────────────────── outputs ─────────────────────────
  @property
  def display_state(self) -> int:
    """modelV2.meta.autoOvertakeState (display only). Mode 2 adds 4 (left torque request) and 5 (right torque request);
    its return evaluation in general lane 1 without an overtake shows nothing until it asks for the driver's torque.
    Mode 3 shows only its messages: 6 (an overtake is possible), 7 (a return is possible)."""
    if self.mode == MODE_ADVICE:
      return 0 if not self.awaiting_approval else 6 if self.state == OvertakeState.SIGNAL_LEFT else 7
    if self.mode == MODE_APPROVAL:
      if self.awaiting_approval:
        return 4 if self.state == OvertakeState.SIGNAL_LEFT else 5
      if self.state == OvertakeState.RETURN_WAIT and self._lane1_session:
        return 0
    return DISPLAY[self.state]

  @property
  def _passing_in_lane1(self) -> bool:
    """In lane 1 after an automatic overtake, not past the lane-2 cars yet (_update_passing)."""
    return self.state in (OvertakeState.PASSING, OvertakeState.RETURN_WAIT) and self.pass_accel_timer > 0.0

  @property
  def accel_state(self) -> int:
    """Longitudinal permission, not the HUD state (which also shows held requests as 2)."""
    if self.mode == MODE_APPROVAL:
      if self.state == OvertakeState.CHANGING_LEFT:
        # Entering CHANGING_LEFT already required the approved, confirmed-lamp start.
        return OVERTAKE_ACCEL_ACTIVE
      if (self.state == OvertakeState.SIGNAL_LEFT and self.approval.approved
          and self.lamp_confirmed and self.request == self.lamp == BLINKER_LEFT):
        return OVERTAKE_ACCEL_ACTIVE
      if self._passing_in_lane1:
        return OVERTAKE_ACCEL_ACTIVE   # the approved overtake goes on until the lane-2 cars are passed
      # Waiting, held, withdrawing, right-return or cancelled: do not carry a previous boost into an unapproved request.
      return OVERTAKE_ACCEL_INHIBIT
    if self.mode == MODE_AUTO and (self.state in (OvertakeState.SIGNAL_LEFT, OvertakeState.CHANGING_LEFT) or self._passing_in_lane1):
      return OVERTAKE_ACCEL_ACTIVE
    return OVERTAKE_ACCEL_IDLE

  @property
  def cluster_intent_direction(self) -> int:
    """Display only: preparation/signaling/execution, never ordinary passing. Mode 3 is a message on the comma only."""
    if self.mode == MODE_ADVICE:
      return BLINKER_NONE
    if self.state in (OvertakeState.ARMED, OvertakeState.SIGNAL_LEFT, OvertakeState.CHANGING_LEFT):
      return BLINKER_LEFT
    if self.state in (OvertakeState.SIGNAL_RIGHT, OvertakeState.CHANGING_RIGHT):
      return BLINKER_RIGHT
    if self.state == OvertakeState.RETURN_WAIT and not self._lane1_session:
      return BLINKER_RIGHT
    return BLINKER_NONE

  @property
  def active(self) -> bool:
    return self.state != OvertakeState.IDLE

  @property
  def requires_torque(self) -> bool:
    """Mode 2: the FSM may start this module's lane change only once the driver's torque approved it (mode 3: never)."""
    return self.mode in DRIVER_MODES

  @property
  def torque_approved(self) -> bool:
    """Mode 2: approved by the driver (one press, kept) and allowed to start on this frame (lamp seen lit)."""
    return self.approval.approved and self.start_allowed

  @property
  def approval_pending(self) -> bool:
    """Mode 2: a lane change is offered and not approved yet. Nothing may request it or light its lamp; only the
    cluster's lane blink (cluster_intent_direction) and the HUD's torque request (display_state 4/5) show it.
    Mode 3 never leaves this state: its message is all there is."""
    return self.mode in DRIVER_MODES and self.state in SIGNAL_STATES and not self.approval.approved

  @property
  def show_debug(self) -> bool:
    """A mode-2 return evaluation in lane 1 runs most of the time there: its reasons are logged on change instead."""
    return self.active and not (self.state == OvertakeState.RETURN_WAIT and self._lane1_session)

  @property
  def _lane1_session(self) -> bool:
    return self.session is not None and self.session.origin == "lane 1"

  def rear_new_risk(self, direction: int) -> bool:
    return self.rear["left" if direction == BLINKER_LEFT else "right"].new_risk

  @property
  def owns_lane_change(self) -> bool:
    """The FSM's current lane change was started by this module (BSD is then always honored)."""
    return self.state in CHANGING_STATES and not self.seen_finishing

  def bsd_active(self, direction: int) -> bool:
    return self.bsd_hold["left" if direction == BLINKER_LEFT else "right"] > 0.0

  @property
  def debug(self) -> str:
    session = f" | {self.session.summary}" if self.session is not None else ""
    mode = "" if self.mode == MODE_AUTO else f" M{self.mode}"
    approval = (f" | torque:{self.approval.state}"
                if self.mode == MODE_APPROVAL and (self.awaiting_approval or self.approval.approved) else "")
    speed = f" | {self.return_speed}" if self.return_speed and self.state >= OvertakeState.PASSING else ""
    bsd = "".join(side[0].upper() for side in ("left", "right") if self.bsd_hold[side] > 0.0)
    return (f"OVT{mode}:{self.state.name}" + (f" {self.reason}" if self.reason else "") + f" | {self.lanes.summary}"
            + session + approval + speed + f" | {self.rear['left'].summary} {self.rear['right'].summary}"
            + (f" | BSD {bsd}" if bsd else ""))

  # ───────────────────────── helpers ─────────────────────────
  def _set_state(self, state: OvertakeState, reason: str = ""):
    if state != self.state:
      self.state = state
      self.state_timer = 0.0
      self.clear_timer = 0.0
      self.trigger_lost_timer = 0.0
      self.lamp_confirmed = False
      self.lamp_on_timer = self.lamp_off_timer = 0.0
      self.start_allowed_timer = 0.0
      self.approval_wait_timer = 0.0
      self.request_wait_timer = 0.0
      self.lane_view_timer = 0.0
      self.fsm_idle_timer = 0.0
      self.seen_starting = self.seen_finishing = False
      self.approval.reset()
      self.awaiting_approval = False
    if reason:
      self.reason = reason

  def _reset_target(self):
    self.rear_confirmed = False
    self.rear_waived = False
    self.rear_near_hold = 0.0
    self.rear_distance = 0.0
    self.passed = False
    self.lane1_timer = 0.0

  def _end_passing(self):
    self.pass_accel_timer = self.pass_over_timer = 0.0

  def cancel(self, reason: str, cooldown: bool = True):
    if self.state != OvertakeState.IDLE:
      # IDLE shows no debug line: record why a visible sequence ended, once (DesireHelper logs it last).
      self.cancel_event = f"OVT cancel {self.state.name}: {reason} | {self.lanes.summary}"
    if cooldown:
      self.cooldown = max(self.cooldown, COOLDOWN_S)
    self.trigger_timer = 0.0
    self.retry_holdoff = 0.0
    self.session = None
    self.lane_lost_timer = 0.0
    self._reset_target()
    self._end_passing()
    self._set_state(OvertakeState.IDLE, reason)
    self.request = self.lamp = BLINKER_NONE
    self.start_allowed = False
    self.approval.reset()
    self.awaiting_approval = False

  def _back_to_return_wait(self, reason: str, holdoff: float = COOLDOWN_S):
    # A blocked return keeps the sequence: the car is in lane 1 because of an automatic overtake (or, in mode 2,
    # the driver drives there).
    self.retry_holdoff = holdoff
    self._set_state(OvertakeState.RETURN_WAIT, reason)
    self.request = self.lamp = BLINKER_NONE
    self.start_allowed = False
    self.approval.reset()
    self.awaiting_approval = False

  def _update_rear(self, carstate):
    for side, dist, lat in (("left", "leftRearLongDist", "leftRearLatDist"),
                            ("right", "rightRearLongDist", "rightRearLatDist")):
      valid = side_bsd_data_valid(carstate, side) and (side == "left" or bool(carstate.rightRearRadarValid))
      self.rear[side].update(getattr(carstate, dist, 0.0), getattr(carstate, lat, 0.0), valid, carstate.vEgo)

  def _update_lead(self, radarState):
    """The radar measurement of the lead drops out for a few frames while the camera keeps showing the car. Keep the
    last one for LEAD_RADAR_GAP_S; no lead at all or an unusable radar value ends it at once."""
    lead = radarState.leadOne
    if not lead.status or lead.radar:
      usable = lead.status and lead.dRel > 0.0 and math.isfinite(_finite(lead.vLead))
      self.radar_lead = (float(lead.dRel), float(lead.vLead)) if usable else None
      self.radar_lead_age = 0.0
      return
    self.radar_lead_age += DT_MDL
    if self.radar_lead_age > LEAD_RADAR_GAP_S + 1e-6:
      self.radar_lead = None

  def _update_bsd(self, carstate):
    for side, blindspot in (("left", carstate.leftBlindspot), ("right", carstate.rightBlindspot)):
      self.bsd_hold[side] = BSD_HOLD_S if blindspot else max(0.0, self.bsd_hold[side] - DT_MDL)

  @staticmethod
  def _lamp_on(carstate, direction: int) -> bool:
    return bool(carstate.blinkerLampFeedbackValid and (
      carstate.leftBlinkerLampRaw and not carstate.rightBlinkerLampRaw if direction == BLINKER_LEFT
      else carstate.rightBlinkerLampRaw and not carstate.leftBlinkerLampRaw
    ))

  @staticmethod
  def _v_cruise_kph(carstate) -> float:
    v_cruise = _finite(getattr(carstate, "vCruise", math.nan))
    return v_cruise if V_CRUISE_MIN_KPH <= v_cruise <= V_CRUISE_MAX_KPH else math.nan

  def _lane_exists(self, direction: int) -> bool:
    """A real lane beside ego in the camera's view of the last second. The shared estimate can deny it. It lags where a
    lane ends (lane_sides), so it never stands in for a lane the camera does not show; only while it is sure of the
    lane do frames on which the outer line faded between two dashes not count as "no lane" (LanePosition *_lane_seen)."""
    left = direction == BLINKER_LEFT
    estimate = self.sides.exists(LEFT if left else RIGHT) if self.sides is not None else None
    if estimate is False:
      return False
    if self.lane.left_lane_exists if left else self.lane.right_lane_exists:
      return True
    return estimate is True and (self.lane.left_lane_seen if left else self.lane.right_lane_seen)

  def _side_safe(self, carstate, radarState, direction: int, check_lane: bool = True) -> tuple[bool, str]:
    """check_lane False: only the cars (BSD, rear side, front gap), not the camera's view of the lane."""
    side = "left" if direction == BLINKER_LEFT else "right"
    if self.bsd_hold[side] > 0.0:
      return False, f"{side} BSD"
    if not side_bsd_data_valid(carstate, side):
      return False, f"{side} BSD data unavailable"
    if direction == BLINKER_LEFT:
      if check_lane and not self._lane_exists(direction):
        return False, "no lane 1"
      line = carstate.leftLaneLine
      leads = adjacent_lane_leads(radarState.leadsLeft)
    else:
      if check_lane and not self._lane_exists(direction):
        return False, "no lane 2"
      line = carstate.rightLaneLine
      leads = adjacent_lane_leads(radarState.leadsRight)
    if check_lane and not line_is_dashed(line):
      return False, f"{side} line not dashed"
    # Rear side (rear_side.RearSideMonitor): a measured rear car, one approaching from beyond the display range, a
    # short time-to-contact, or rear data that cannot report a clear lane. Every reason here only blocks.
    rear = self.rear[side].status()
    if rear.blocked:
      return False, rear.reason
    min_gap = max(SIDE_FRONT_GAP_MIN_M, SIDE_FRONT_GAP_TIME_S * max(0.0, carstate.vEgo))
    if leads and float(leads[0].dRel) < min_gap:
      return False, f"{side} front gap"
    # The display corner radar sees the front side too (within ~1 m of the radar track on the EV6 logs) and also a
    # car the front radar does not track yet.
    corner = _finite(getattr(carstate, "leftLongDist" if direction == BLINKER_LEFT else "rightLongDist", 0.0), 0.0)
    if REAR_MIN_DIST_M < corner < min_gap:
      return False, f"{side} front corner gap"
    return True, ""

  def _decel_control_active(self, carrotMan, v_cruise_kph: float) -> bool:
    source = str(getattr(carrotMan, "desiredSource", "")).strip().lower()
    desired = _finite(getattr(carrotMan, "desiredSpeed", math.nan))
    # ROAD and MODEL speed targets still apply to longitudinal control, but do not by themselves block overtaking.
    return source not in ("", "road", "model") and math.isfinite(desired) and desired < v_cruise_kph - 0.5

  @staticmethod
  def _route_blocks(carrotMan) -> bool:
    """The 2 km route guard. ATC acting (or paused by the driver) always blocks; a "prepare" only through the guard."""
    atc_type = str(getattr(carrotMan, "atcType", ""))
    phase = atc_phase(atc_type)
    if phase in (AtcPhase.ACTIVE, AtcPhase.CANCELED):
      return True
    announced, dist = route_maneuver_distance(carrotMan)
    if announced and not math.isfinite(dist):
      return True  # a maneuver whose distance is lost or corrupt cannot be shown to be far away
    if phase == AtcPhase.PREPARE and not (announced and dist >= ROUTE_MANEUVER_BLOCK_M):
      # A prepare is far only if its maneuver is measured beyond the guard; otherwise the guard (or missing data) blocks.
      return True
    return announced and ROUTE_MANEUVER_PASSED_M < dist < ROUTE_MANEUVER_BLOCK_M

  def _atc_holds_side(self, carrotMan, side: str) -> bool:
    """ATC acts toward side, or prepares a maneuver toward side that the 2 km route guard already covers."""
    atc_type = str(getattr(carrotMan, "atcType", "")).strip().lower()
    phase = atc_phase(atc_type)
    if side not in atc_type or phase in (AtcPhase.NONE, AtcPhase.CANCELED):
      return False
    return phase == AtcPhase.ACTIVE or self._route_blocks(carrotMan)

  def _trigger(self, carstate, radarState, carrotMan, fsm_state) -> tuple[bool, str]:
    if self.cooldown > 0.0:
      return False, "cooldown"
    if fsm_state != LaneChangeState.off:
      return False, "lane change active"
    lane_block = self._approval_lane_block() if self.mode in DRIVER_MODES else self.lanes.start_block_reason()
    if lane_block:
      return False, lane_block
    session = self.session
    # A session started without a lane number (mode 2, the camera shows physical 3+) has nothing to compare: the lane
    # block above already requires physical 3+ on every frame.
    if session is not None and session.start_general and self.lanes.in_lane(
        session.start_general, session.start_physical, session.layout, session.operation):
      return False, "lane number changed"
    if self.bus_lane.active:
      return False, "bus lane"
    v_cruise_kph = self._v_cruise_kph(carstate)
    if not math.isfinite(v_cruise_kph):
      return False, "no cruise speed"
    if self.mode in DRIVER_MODES:
      lead_slower, left_scan, left_faster = (APPROVAL_LEAD_SLOWER_THAN_CRUISE_KPH, APPROVAL_LEFT_LANE_SCAN_M,
                                             APPROVAL_LEFT_LANE_FASTER_KPH)
    else:
      lead_slower, left_scan, left_faster = LEAD_SLOWER_THAN_CRUISE_KPH, LEFT_LANE_SCAN_M, LEFT_LANE_FASTER_KPH
    lead = radarState.leadOne
    measured = lead.status and lead.radar
    d_rel, v_lead = (lead.dRel, _finite(lead.vLead)) if measured else self.radar_lead or (0.0, math.nan)
    if not (math.isfinite(v_lead) and 0.0 < d_rel <= LEAD_MAX_DIST_M):
      return False, "no radar lead"
    lead_kph = float(v_lead) * CV.MS_TO_KPH
    if lead_kph < LEAD_MIN_SPEED_KPH:
      return False, "lead below 60"
    # Float32 radar speed can round an exact threshold slightly above its nominal value.
    if v_cruise_kph - lead_kph < lead_slower - 1e-5:
      return False, "lead not slow"
    left = [lead for lead in adjacent_lane_leads(radarState.leadsLeft) if float(lead.dRel) <= left_scan]
    # An empty lane 1 counts as fast: nothing is ahead there.
    # Allow for Float32 radar speed rounding at the inclusive speed-difference boundary.
    if left and float(left[0].vLead) * CV.MS_TO_KPH < lead_kph + left_faster - 1e-5:
      return False, "lane 1 not faster"
    if self._decel_control_active(carrotMan, v_cruise_kph):
      return False, "decel control"
    if self._route_blocks(carrotMan):
      return False, "route maneuver"
    return True, ""

  def _approval_lane_block(self) -> str:
    """Mode 2 start lane: any general lane with a general lane on its left; '' when allowed.

    The lane-1 limit of mode 1 does not apply. Kept: a known general lane must be confirmed (HIGH) and not lane 1; an
    unknown number is allowed only where the camera sees two or more real lanes on the left (physical 3+), so the
    target is physical 2+ and can never be the bus-only lane (physical 1); bus-lane, layout and mismatch blocks stay.
    """
    lanes = self.lanes
    if lanes.in_bus_lane:
      return "in bus lane"
    if lanes.mismatch:
      return lanes.mismatch
    if lanes.renumber_hold > 0.0:
      return "lane renumbered"
    if lanes.general_lane == 1:
      return "general lane 1"
    if lanes.general_lane >= 2:
      if lanes.general_lane_count == 1:
        return "one general lane"
      if lanes.confidence == LaneConfidence.HIGH or self._session_lane_shown():
        return ""
      return "lane number not confirmed"
    if lanes.physical_lane_min >= 3 and self._lane_exists(BLINKER_LEFT):
      return ""
    if lanes.bus_lane == BusLane.UNKNOWN:
      return "bus lane layout unknown"
    return "lane number unknown"

  def _lane_view_held(self, safe: bool, reason: str) -> bool:
    """Mode 2 request waiting for approval: True while only the camera's view of the lane fails (LANE_VIEW_REASONS),
    for at most APPROVAL_TRIGGER_LOST_S. The caller then checks the cars alone and holds the start."""
    if safe or self.mode not in DRIVER_MODES or reason not in LANE_VIEW_REASONS:
      self.lane_view_timer = 0.0
      return False
    self.lane_view_timer += DT_MDL
    return self.lane_view_timer <= APPROVAL_TRIGGER_LOST_S + 1e-6

  def _session_lane_shown(self) -> bool:
    """Mode 2 left request: the estimate shows the session's start lane again (a dropout just reset its CONFIRM_S).

    The session was recorded from a confirmed (HIGH) estimate a moment ago; the same general and physical lane of the
    same layout shown again is that lane, not a new one. Only while the request is signaled."""
    session = self.session
    if self.state != OvertakeState.SIGNAL_LEFT or session is None or session.origin != "overtake":
      return False
    if session.start_general < 2:
      return False
    return not self.lanes.in_lane(session.start_general, session.start_physical, session.layout, session.operation)

  def _track_rear(self, carstate, require_evidence: bool = True):
    """Any lane-2 car measured REAR_PASSED_M behind confirms the pass; the radar does not identify the car.

    Some display-radar streams stop reporting a car before 20 m. Accept pass evidence at 19 m,
    but keep the separate near-car return block: a lane-2 car measured closer than REAR_CLEARANCE_M blocks the return
    for REAR_NEAR_HOLD_S. The display ends at 19.9/20.0 m, so both values mean 20 m or farther (at every logged return
    of the driver it showed 19.9). A car that appears there from far behind is blocked by rear_side.RearSideMonitor.
    BSD, the lane-2 front gap and the slow-car check still apply on every frame.

    The overtaken car may never be measured (it left the highway, or the display radar missed it). After
    REAR_CONFIRM_TIMEOUT_S in lane 1 the 19 m confirmation is waived; a lane-2 car actually measured closer than
    REAR_CLEARANCE_M behind still blocks the return.
    """
    if not carstate.rightRearRadarValid:
      self.rear_distance = 0.0
      self.passed = False
      return
    self.rear_distance = rear_right_distance(carstate)
    if self.rear_distance >= REAR_PASSED_M:
      self.rear_confirmed = True
    if 0.0 < self.rear_distance < REAR_CLEARANCE_M:
      self.rear_near_hold = REAR_NEAR_HOLD_S
    else:
      self.rear_near_hold = max(0.0, self.rear_near_hold - DT_MDL)
    evidence = self.rear_confirmed or self.rear_waived or not require_evidence
    self.passed = evidence and self.rear_near_hold <= 0.0

  def _return_speed(self, carstate, radarState) -> tuple[bool, str]:
    """Speed condition of the return lane, against the cruise set speed (never ego speed). Every lane-2 car within
    RIGHT_LANE_SLOW_SCAN_M counts, not only the nearest. Cars behind ego are not in the front radar's lists.

    mode 1: no car at or below set speed - RETURN_SLOWER_THAN_CRUISE_KPH (100 km/h: 95 holds, 96 passes).
    mode 2: A) every car at or above set speed - APPROVAL_RETURN_BELOW_CRUISE_KPH (100 km/h: 98 passes, 97 holds), or
    B) no car, confirmed by radar and front corner radar.
    Both: an unknown set speed, or a front-right corner object without a radar track (unknown speed), holds."""
    v_cruise_kph = self._v_cruise_kph(carstate)
    if not math.isfinite(v_cruise_kph):
      self.return_speed = "set speed unknown"
      return False, "no cruise speed"
    leads = [lead for lead in adjacent_lane_leads(radarState.leadsRight) if float(lead.dRel) <= RIGHT_LANE_SLOW_SCAN_M]
    speeds = [float(lead.vLead) * CV.MS_TO_KPH for lead in leads]
    corner = _finite(getattr(carstate, "rightLongDist", 0.0), 0.0)
    corner_untracked = (REAR_MIN_DIST_M < corner <= RIGHT_LANE_SLOW_SCAN_M
                        and not any(abs(float(lead.dRel) - corner) <= max(CORNER_MATCH_M, CORNER_MATCH_REL * corner)
                                    for lead in leads))
    listed = ",".join(f"{v:.0f}@{float(lead.dRel):.0f}" for v, lead in zip(speeds, leads, strict=True)) or "none"
    slowest = min(speeds) if speeds else math.nan
    delta = f" d{slowest - v_cruise_kph:+.0f}" if speeds else ""
    self.return_speed = f"cruise {v_cruise_kph:.0f} lane2 [{listed}]{delta}" + (f" corner {corner:.0f}m" if corner_untracked else "")
    if corner_untracked:
      return False, "front-right object without radar speed"
    if self.mode in DRIVER_MODES:
      if not speeds:
        return True, "lane 2 empty (radar + corner)"
      if slowest < v_cruise_kph - APPROVAL_RETURN_BELOW_CRUISE_KPH - SPEED_EPS_KPH:
        return False, "lane 2 car below set speed -2"
      return True, "lane 2 cars at or above set speed -2"
    if speeds and slowest <= v_cruise_kph - RETURN_SLOWER_THAN_CRUISE_KPH + SPEED_EPS_KPH:
      return False, "slow car in lane 2"
    return True, "lane 2 speed ok" if speeds else "lane 2 empty"

  def _update_passing(self, carstate, radarState):
    """How long the raised acceleration limit goes on in lane 1. It ends for good PASS_OVER_S after the last lane-2 car
    that keeps the return waiting (too slow ahead, beside, closer than REAR_CLEARANCE_M behind), after
    PASS_ACCEL_MAX_S, or when the return is signaled. Only the limit: speed and distance control stay as they are."""
    if self.pass_accel_timer <= 0.0:
      return
    self.pass_accel_timer = max(0.0, self.pass_accel_timer - DT_MDL)
    behind = rear_right_distance(carstate) if carstate.rightRearRadarValid else 0.0
    to_pass = (not self._return_speed(carstate, radarState)[0] or self.bsd_hold["right"] > 0.0
               or 0.0 < behind < REAR_CLEARANCE_M)
    self.pass_over_timer = 0.0 if to_pass else self.pass_over_timer + DT_MDL
    if self.pass_over_timer >= PASS_OVER_S or self.state not in (OvertakeState.PASSING, OvertakeState.RETURN_WAIT):
      self._end_passing()

  def _return_lane_safe(self, carstate, radarState, carrotMan, check_lane: bool = True) -> tuple[bool, str]:
    if check_lane and not self._in_target_lane():
      return False, "general lane 1 not confirmed"
    if not carstate.rightRearRadarValid:
      return False, "rear radar unavailable"
    if not self.passed:
      if self.mode in DRIVER_MODES:
        return False, "lane 2 car behind"
      return False, "lane 2 car behind" if self.rear_near_hold > 0.0 else "not measured 19 m behind"
    if self.mode in DRIVER_MODES and self.lane1_timer < LANE1_MIN_S:
      return False, "lane 1 too briefly"
    safe, reason = self._side_safe(carstate, radarState, BLINKER_RIGHT, check_lane=check_lane)
    if safe:
      safe, reason = self._return_speed(carstate, radarState)
    if safe and self._atc_holds_side(carrotMan, "left"):
      return False, "ATC left"
    return safe, reason

  # ───────────────────────── general lanes ─────────────────────────
  def _log_session_operation(self):
    """A schedule that turns over during a session is recorded; the session's target lane does not move."""
    session = self.session
    if session is None or self.lanes.bus_operation == self.session_bus_operation:
      return
    old, new = OPERATION_TEXT[self.session_bus_operation], OPERATION_TEXT[self.lanes.bus_operation]
    self.session_bus_operation = self.lanes.bus_operation
    target = f"G{session.target_general} P{session.target_physical}"
    self.log_event = f"OVT bus lane operation {old}->{new} during the session: target kept {target} | {self.lanes.summary}"

  def _target_lane_reason(self) -> str:
    """'' while the estimate shows the session's general lane 1 (its start lane - 1, same layout)."""
    session = self.session
    if session is None:
      return "no overtake session"
    return self.lanes.in_lane(session.target_general, session.target_physical, session.layout, session.operation)

  def _in_target_lane(self) -> bool:
    return not self._target_lane_reason()

  def _start_return_check(self, session: OvertakeSession | None):
    self.return_check = session
    self.return_check_timer = 0.0
    self.return_result = "checking" if session is not None else "no overtake session"

  def _finish_return_check(self, result: str):
    if self.return_check is None:
      return
    self.return_check = None
    self.return_result = result
    self.log_event = f"OVT return {result} | {self.lanes.summary}"
    if result.startswith("not verified"):
      # The estimate the overtake relied on may be wrong: no new overtake for a while. Nothing else is done.
      self.cooldown = max(self.cooldown, RETURN_MISMATCH_COOLDOWN_S)

  def _update_return_check(self):
    """The return lane change is done: does the estimate show the session's start lane again? Display/record only."""
    session = self.return_check
    if session is None:
      return
    self.return_check_timer += DT_MDL
    reason = self.lanes.in_lane(session.start_general, session.start_physical, session.layout, session.operation)
    if reason == "lane layout changed":
      self._finish_return_check(reason)
    elif not reason and self.lanes.confidence == LaneConfidence.HIGH:
      self._finish_return_check("verified")
    elif self.return_check_timer > RETURN_VERIFY_S:
      self._finish_return_check(f"not verified: {reason or 'not confirmed'}")

  def _signal(self, carstate, direction: int, lane_change_delay: float, safe: bool, fsm_state, fsm_direction,
              *, trigger_ok: bool = True):
    """Mode 1 turn-signal phase: the lamp and the request go out at once. Returns None (the lane change started),
    '' (keep going) or why the request ends. Mode 2 uses _approval_signal."""
    self.request = self.lamp = direction
    raw_valid = carstate.blinkerLampFeedbackValid
    opposite_lamp = carstate.rightBlinkerLampRaw if direction == BLINKER_LEFT else carstate.leftBlinkerLampRaw
    if raw_valid and opposite_lamp:
      return "opposite lamp"
    if self._lamp_on(carstate, direction):
      if not self.lamp_confirmed:
        self.lamp_confirmed = True
        self.lamp_on_timer = 0.0
      self.lamp_off_timer = 0.0
    else:
      self.lamp_off_timer += DT_MDL
    if self.lamp_confirmed:
      self.lamp_on_timer += DT_MDL
    elif self.state_timer > LAMP_CONFIRM_TIMEOUT_S:
      return "lamp not lit"
    if self.lamp_confirmed and self.lamp_off_timer > LAMP_LOST_S:
      return "lamp stopped"

    if not safe:
      return "target lane blocked"

    # No fixed minimum signal time: the lane change may start once the lamp is seen lit, after the driver's
    # own LaneChangeDelay (0 by default).
    self.start_allowed = trigger_ok and raw_valid and self.lamp_confirmed and self.lamp_on_timer >= lane_change_delay
    if self.start_allowed:
      self.start_allowed_timer += DT_MDL
      if self.start_allowed_timer > START_WAIT_MAX_S:
        return "lane change not started"

    expected = LaneChangeDirection.left if direction == BLINKER_LEFT else LaneChangeDirection.right
    if fsm_state == LaneChangeState.laneChangeStarting and fsm_direction == expected:
      return None
    return self._fsm_follows(fsm_state, self.state_timer)

  def _fsm_follows(self, fsm_state, since: float) -> str:
    """The FSM must take a signaled request (off -> preLaneChange) within FSM_IDLE_MAX_S. since: time it was sent."""
    if fsm_state == LaneChangeState.off and since > DT_MDL * 1.5:
      self.fsm_idle_timer += DT_MDL
      if self.fsm_idle_timer > FSM_IDLE_MAX_S:
        return "lane change request ended"
    else:
      self.fsm_idle_timer = 0.0
    return ""

  def _approval_signal(self, carstate, direction: int, lane_change_delay: float, safe: bool, fsm_state, fsm_direction,
                       *, trigger_ok: bool = True, hold_reason: str = ""):
    """Mode 2 turn-signal phase. Returns None (the lane change started), '' (keep going) or why the request ends.

    Waiting: no lane-change request and no lamp (request/lamp stay BLINKER_NONE, so the FSM stays off and
    modelV2.meta.atcBlinker is 0). The request is shown (awaiting_approval: HUD 4/5, the cluster blinks the side's
    lane) on frames where every check passes and the lamp feedback is valid; one press toward the side that begins
    while it is shown approves (TorqueApproval; a press held from before must be released first). trigger_ok False
    (a held lane number or lane view) only holds it.
    Approved: the lamp and the lane-change request go out from that frame. The start is allowed once the lamp is
    seen lit and LaneChangeDelay passed, with every check passing again on the frame (DesireHelper adds its own).
    The approval is withdrawn (lamp off, wait for a new press) when the lamp is not lit within
    LAMP_CONFIRM_TIMEOUT_S or stops, when a check holds the start, or when the lane change has not started within
    APPROVAL_START_MAX_S + LaneChangeDelay.
    Ends the request at once: the opposite lamp, a car in the target lane (safe False), the FSM not taking an
    approved request, and no approval within APPROVAL_WAIT_MAX_S of shown request (or the waiting cap).
    """
    raw_valid = bool(carstate.blinkerLampFeedbackValid)
    opposite_lamp = carstate.rightBlinkerLampRaw if direction == BLINKER_LEFT else carstate.leftBlinkerLampRaw
    if raw_valid and opposite_lamp:
      return "opposite lamp"
    if not safe:
      return "target lane blocked"

    if self.approval.approved:
      expected = LaneChangeDirection.left if direction == BLINKER_LEFT else LaneChangeDirection.right
      if fsm_state == LaneChangeState.laneChangeStarting and fsm_direction == expected:
        return None
      self.approval.age += DT_MDL
      if self._lamp_on(carstate, direction):
        if not self.lamp_confirmed:
          self.lamp_confirmed = True
          self.lamp_on_timer = 0.0
        self.lamp_off_timer = 0.0
      else:
        self.lamp_off_timer += DT_MDL
      if self.lamp_confirmed:
        self.lamp_on_timer += DT_MDL
      withdraw = ""
      if not self.lamp_confirmed and self.approval.age > LAMP_CONFIRM_TIMEOUT_S:
        withdraw = "lamp not lit"
      elif self.lamp_confirmed and self.lamp_off_timer > LAMP_LOST_S:
        withdraw = "lamp stopped"
      elif not trigger_ok:
        withdraw = f"start held ({hold_reason})" if hold_reason else "start held"
      elif self.approval.age > APPROVAL_START_MAX_S + max(0.0, lane_change_delay):
        withdraw = "approval expired"
      if withdraw:
        self._withdraw_approval(direction, withdraw)
        return ""
      self.request = self.lamp = direction
      self.start_allowed = raw_valid and self.lamp_confirmed and self.lamp_on_timer >= lane_change_delay
      return self._fsm_follows(fsm_state, self.approval.age)

    # waiting for the driver's torque: nothing is requested and no lamp is lit
    shown = trigger_ok and raw_valid
    self.awaiting_approval = shown
    if self.approval.update(direction, shown):
      self.awaiting_approval = False
      self.lamp_confirmed = False
      self.lamp_on_timer = self.lamp_off_timer = 0.0
      self.fsm_idle_timer = 0.0
      self.request = self.lamp = direction
      side = "left" if direction == BLINKER_LEFT else "right"
      self.log_event = f"OVT M2 approved {side}: lamp requested | {self.lanes.summary}"
      return ""
    if shown:
      self.approval_wait_timer += DT_MDL
      if self.approval_wait_timer > APPROVAL_WAIT_MAX_S:
        return "no driver approval"
    self.request_wait_timer += DT_MDL
    if self.request_wait_timer > APPROVAL_WAIT_MAX_S + APPROVAL_TRIGGER_LOST_S:
      return "no driver approval"   # held requests (dropouts) never stretch the wait beyond this (approved time
                                    # is not waiting: a withdrawn approval leaves the rest of the wait)
    return ""

  def _advice(self, carstate, direction: int, safe: bool, fsm_state, *, hold_reason: str = "") -> str:
    """Mode 3: only the message (awaiting_approval -> display 6/7). Returns '' (keep going) or why it ends.

    Never touches request, lamp or start_allowed. It ends at once on the opposite lamp, a car in the target lane or a
    lane change the FSM runs (the driver's own or ATC's), and after APPROVAL_WAIT_MAX_S. A moment without the lead, the
    lane number or the camera's view of the lane (mode 2 holds the start then) keeps a message already shown, so that
    it does not blink; a line that is not dashed hides it."""
    opposite_lamp = carstate.rightBlinkerLampRaw if direction == BLINKER_LEFT else carstate.leftBlinkerLampRaw
    if carstate.blinkerLampFeedbackValid and opposite_lamp:
      return "opposite lamp"
    if fsm_state != LaneChangeState.off:
      return "lane change active"
    if not safe:
      return "target lane blocked"
    shown = not hold_reason or (self.approval_wait_timer > 0.0 and hold_reason not in LINE_TYPE_REASONS)
    self.awaiting_approval = shown
    if shown:
      if self.approval_wait_timer <= 0.0:
        side = "overtake left" if direction == BLINKER_LEFT else "return right"
        self.log_event = f"OVT M3 message: {side} | {self.lanes.summary}"
      self.approval_wait_timer += DT_MDL
    self.request_wait_timer += DT_MDL
    if (self.approval_wait_timer > APPROVAL_WAIT_MAX_S
        or self.request_wait_timer > APPROVAL_WAIT_MAX_S + APPROVAL_TRIGGER_LOST_S):
      return "message shown"
    return ""

  def _withdraw_approval(self, direction: int, reason: str):
    """Mode 2: the approved lane change may not start. Lamp and request off; the request waits for a new press."""
    self.approval.withdraw()
    self.lamp_confirmed = False
    self.lamp_on_timer = self.lamp_off_timer = 0.0
    self.fsm_idle_timer = 0.0
    self.request = self.lamp = BLINKER_NONE
    self.start_allowed = False
    side = "left" if direction == BLINKER_LEFT else "right"
    self.reason = f"approval withdrawn: {reason}"
    self.log_event = f"OVT M2 approval withdrawn ({side}): {reason} | {self.lanes.summary}"

  def _changing(self, direction: int, fsm_state) -> str:
    """Common lane-change phase. Returns 'done', 'aborted' or ''."""
    if fsm_state == LaneChangeState.laneChangeStarting:
      self.seen_starting = True
    elif fsm_state == LaneChangeState.laneChangeFinishing:
      self.seen_finishing = True
    elif fsm_state == LaneChangeState.off:
      return "done" if self.seen_finishing else "aborted"
    # one lane only: stop asking as soon as the lane change is finishing
    if not self.seen_finishing:
      self.request = self.lamp = direction
    return ""

  # ───────────────────────── main ─────────────────────────
  def update(self, *, carstate, modeldata, radarState, carrotMan, lateral_active: bool, enabled: bool,
             need_torque: int, lane_change_delay: float, driver_lever: bool, fsm_state, fsm_direction,
             crossing_window_open: bool = True, bus_operation: BusOperation = BusOperation.UNKNOWN,
             apply_schedule: bool = False, mode: int = MODE_AUTO, sides: LaneSides | None = None):
    """crossing_window_open: DesireHelper can still abort the executing lane change before the line (its BSD abort
    window). Without it a blue line seen mid-change is the far line of the target lane, never the crossed one.
    bus_operation / apply_schedule: bus_lane_schedule's answer and whether the general lanes are numbered with it.
    mode: overtake_mode(AutoOvertake); a change while active ends the sequence and any pending approval.
    sides: the lane estimate ATC uses, already updated with this frame; None keeps the camera rules alone."""
    self.approval.track(carstate)   # every frame: a press that began before the request must never approve it
    self.sides = sides
    self.request = self.lamp = BLINKER_NONE
    self.start_allowed = False
    self.awaiting_approval = False
    self.log_event = ""
    self.cancel_event = ""
    mode = mode if mode in (MODE_OFF, MODE_AUTO, *DRIVER_MODES) else MODE_OFF
    if mode != self.mode:
      if self.active:
        self.cancel(f"mode changed {self.mode}->{mode}")
        self.log_event = f"OVT mode changed {self.mode}->{mode}: sequence and approval cleared"
      self.approval.reset()
      self.mode = mode
    self.cooldown = max(0.0, self.cooldown - DT_MDL)
    self.retry_holdoff = max(0.0, self.retry_holdoff - DT_MDL)
    self.state_timer += DT_MDL
    # Followed on every frame: the hold must cover the time before the feature or the highway link turns on.
    self.bus_lane.update(int(getattr(carstate, "leftLaneLine", -1)))

    link_ok = int(getattr(carstate, "navLinkClass", 0)) == 1 and bool(getattr(carstate, "navDataValid", False))
    if not enabled or not link_ok or (need_torque < 0 and mode != MODE_ADVICE) or mode == MODE_OFF:
      # Nothing runs off a highway link or while the feature/LFA ATC master toggle/auto lane change is off (mode 3 does
      # not need the auto lane change).
      self.trigger_timer = 0.0
      self.radar_lead = None
      if self.active:
        self.cancel("disabled" if link_ok else "not highway")
      self.lane.reset()
      self.lanes.reset()
      self._finish_return_check("disabled" if link_ok else "not highway")
      self.bsd_hold = {"left": 0.0, "right": 0.0}
      for monitor in self.rear.values():
        monitor.reset()
      return

    errors = getattr(radarState, "radarErrors", None)
    radar_fault = radarState is None or any(getattr(errors, name, False) for name in
                                           ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"))
    if not carstate.canValid or radar_fault:
      self.trigger_timer = 0.0
      self.radar_lead = None
      self.lane.reset()
      self.lanes.reset()
      self._finish_return_check("invalid vehicle/radar data")
      if self.active:
        self.cancel("invalid vehicle/radar data")
      return

    self._update_bsd(carstate)
    self._update_rear(carstate)
    self._update_lead(radarState)
    self.lane.update(modeldata, carstate.leftLaneLine)
    self.lanes.update(self.lane, modeldata, carstate, fsm_state, fsm_direction, bus_operation=bus_operation,
                      apply_schedule=apply_schedule, sides=sides)
    self._update_return_check()
    self._log_session_operation()

    if self.active and (not lateral_active or driver_lever or carstate.brakePressed):
      self.cancel("driver" if lateral_active else "lateral off")
      return

    atc_type = str(getattr(carrotMan, "atcType", ""))
    state = self.state

    if state in (OvertakeState.IDLE, OvertakeState.ARMED):
      trigger_ok, reason = self._trigger(carstate, radarState, carrotMan, fsm_state)
      if driver_lever or not lateral_active:
        trigger_ok, reason = False, "driver"
      if state == OvertakeState.IDLE:
        self.trigger_timer = self.trigger_timer + DT_MDL if trigger_ok else 0.0
        if self.trigger_timer >= TRIGGER_CONFIRM_S:
          self._set_state(OvertakeState.ARMED, "armed")
        elif self.mode in DRIVER_MODES and self._lane1_return_possible(fsm_state, driver_lever, lateral_active):
          lanes = self.lanes
          self.session = OvertakeSession(2, lanes.physical_lane + 1, lanes.layout, lanes.numbering_operation,
                                         lanes.bus_operation, origin="lane 1")
          self.session_bus_operation = lanes.bus_operation
          self._reset_target()
          self._set_state(OvertakeState.RETURN_WAIT, "return check")
          self.log_event = f"OVT M{self.mode} return check in general lane 1 | {lanes.summary}"
        return
      # ARMED
      if not trigger_ok:
        self.trigger_lost_timer += DT_MDL
        if self.trigger_lost_timer > TRIGGER_LOST_S:
          self.trigger_timer = 0.0
          self._reset_target()
          self._set_state(OvertakeState.IDLE, reason)
        return
      self.trigger_lost_timer = 0.0
      safe, reason = self._side_safe(carstate, radarState, BLINKER_LEFT)
      self.clear_timer = self.clear_timer + DT_MDL if safe else 0.0
      if self.clear_timer >= SIDE_CLEAR_CONFIRM_S:
        lanes = self.lanes
        self.session = OvertakeSession(lanes.general_lane, lanes.physical_lane, lanes.layout,
                                       lanes.numbering_operation, lanes.bus_operation)
        self.session_bus_operation = lanes.bus_operation
        self.log_event = f"OVT {self.session.summary} | {lanes.summary}"
        self._set_state(OvertakeState.SIGNAL_LEFT, "signal left")
        if self.mode == MODE_AUTO:   # mode 2: nothing is requested or lit before the driver's approval (mode 3: never)
          self.request = self.lamp = BLINKER_LEFT
      elif not safe:
        self.reason = reason
      return

    if self.session is None:
      # Every state past ARMED belongs to an overtake that started in general lane 2. Without that record nothing
      # may signal or return, however ego came to be in lane 1.
      self.cancel("no overtake session")
      return

    if state == OvertakeState.SIGNAL_LEFT:
      if self.mode != MODE_ADVICE and self._steering_against(carstate, BLINKER_LEFT):
        self.cancel("driver steering")
        return
      if atc_acting(atc_type) or (atc_phase(atc_type) == AtcPhase.PREPARE and self._route_blocks(carrotMan)):
        self.cancel("ATC has priority")
        return
      if self.bus_lane.active:
        self.cancel("bus lane")
        return
      trigger_ok, trigger_reason = self._trigger(carstate, radarState, carrotMan, LaneChangeState.off)
      self.trigger_lost_timer = 0.0 if trigger_ok else self.trigger_lost_timer + DT_MDL
      lost_limit = (APPROVAL_TRIGGER_LOST_S if self.mode in DRIVER_MODES and trigger_reason in LANE_DROPOUT_REASONS
                    else TRIGGER_LOST_S)
      if self.trigger_lost_timer > lost_limit:
        self.cancel(trigger_reason)
        return
      safe, safe_reason = self._side_safe(carstate, radarState, BLINKER_LEFT)
      hold_reason = "" if trigger_ok else trigger_reason
      if self._lane_view_held(safe, safe_reason):
        # Mode 2: the camera lost the target lane for a moment. No start; the cars are still checked.
        hold_reason = safe_reason
        safe, safe_reason = self._side_safe(carstate, radarState, BLINKER_LEFT, check_lane=False)
        trigger_ok = False
      if self.mode == MODE_ADVICE:
        result = self._advice(carstate, BLINKER_LEFT, safe, fsm_state, hold_reason=hold_reason)
      elif self.mode == MODE_APPROVAL:
        result = self._approval_signal(carstate, BLINKER_LEFT, lane_change_delay, safe, fsm_state, fsm_direction,
                                       trigger_ok=trigger_ok, hold_reason=hold_reason)
      else:
        result = self._signal(carstate, BLINKER_LEFT, lane_change_delay, safe, fsm_state, fsm_direction,
                              trigger_ok=trigger_ok)
      if result is None:
        self._set_state(OvertakeState.CHANGING_LEFT, "changing left")
        self.request = self.lamp = BLINKER_LEFT
      elif result:
        self.cancel(safe_reason or result)
        if result in REQUEST_OVER:
          self.cooldown = max(self.cooldown, NO_APPROVAL_COOLDOWN_S)
      return

    if state == OvertakeState.CHANGING_LEFT:
      # The crossed line was not blue for BUS_LANE_HOLD_S before the start. With the bus-only lane just beyond the
      # target, its blue line becomes ego's left line at the crossing: only while DesireHelper can still abort is
      # a blue line taken for the crossed one.
      if self.bus_lane.active and (crossing_window_open or not self.session.bus_lane_beyond_target):
        self.cancel("bus lane")
        return
      if self._steering_against(carstate, BLINKER_LEFT):
        self.cancel("driver steering")
        return
      if crossing_window_open and fsm_state == LaneChangeState.laneChangeStarting and self.rear_new_risk(BLINKER_LEFT):
        # DesireHelper releases the request before the line (no opposite steering) once this module stops owning it.
        self.cancel("left rear risk before crossing")
        return
      result = self._changing(BLINKER_LEFT, fsm_state)
      if result == "done":
        self._reset_target()  # only evidence measured from lane 1 counts
        self.pass_accel_timer, self.pass_over_timer = PASS_ACCEL_MAX_S, 0.0
        if self.mode == MODE_APPROVAL:
          if self.session.lane1_return:
            self._set_state(OvertakeState.RETURN_WAIT, "overtaken, return check")
          else:
            self.cancel("overtake done (no return outside general lane 1)")
        else:
          self._set_state(OvertakeState.PASSING, "passing")
      elif result == "aborted":
        self.cancel("lane change aborted")
      return

    # ── in lane 1 ──
    self._update_passing(carstate, radarState)
    if self._atc_holds_side(carrotMan, "right"):
      self.cancel("ATC exit has priority")
      return

    if state != OvertakeState.CHANGING_RIGHT:
      target_reason = self._target_lane_reason()
      if target_reason == "lane layout changed":
        self.cancel(target_reason)
        return
      self.lane_lost_timer = self.lane_lost_timer + DT_MDL if target_reason else 0.0
      if self.lane_lost_timer > ESTIMATE_LOST_S:
        self.cancel(f"lane estimate lost: {target_reason}")
        return

    if state == OvertakeState.PASSING:
      if not self._in_target_lane():
        self._reset_target()
        self.reason = "general lane 1 not confirmed"
        return
      self.lane1_timer += DT_MDL
      if not self.rear_confirmed and self.lane1_timer >= REAR_CONFIRM_TIMEOUT_S:
        self.rear_waived = True
      self._track_rear(carstate)
      if self.passed and self.lane1_timer >= LANE1_MIN_S:
        self._set_state(OvertakeState.RETURN_WAIT, "passed" if self.rear_confirmed else "no car 19 m behind in 60 s")
      return

    if state == OvertakeState.RETURN_WAIT:
      approval = self.mode in DRIVER_MODES
      if self._in_target_lane():
        self._track_rear(carstate, require_evidence=not approval)
        if approval:
          self.lane1_timer += DT_MDL
      elif approval:
        self.lane1_timer = 0.0
      safe, reason = self._return_lane_safe(carstate, radarState, carrotMan)
      if safe and self.retry_holdoff > 0.0:
        safe, reason = False, "retry holdoff"
      self.clear_timer = self.clear_timer + DT_MDL if safe else 0.0
      if approval:
        self._note_return(reason if not safe else f"candidate: {reason}")
      if self.clear_timer >= SIDE_CLEAR_CONFIRM_S:
        self._set_state(OvertakeState.SIGNAL_RIGHT, f"signal right ({reason})" if approval else "signal right")
        if not approval:   # mode 2: nothing is requested or lit before the driver's approval (mode 3: never)
          self.request = self.lamp = BLINKER_RIGHT
      elif not safe:
        self.reason = reason
      return

    if state == OvertakeState.SIGNAL_RIGHT:
      if self.mode != MODE_ADVICE and self._steering_against(carstate, BLINKER_RIGHT):
        self.cancel("driver steering")
        return
      approval = self.mode in DRIVER_MODES
      if self._in_target_lane():
        self._track_rear(carstate, require_evidence=not approval)
        if approval:
          self.lane1_timer += DT_MDL
      safe, safe_reason = self._return_lane_safe(carstate, radarState, carrotMan)
      trigger_ok, hold_reason = True, ""
      if self._lane_view_held(safe, safe_reason):
        # Mode 2: the camera lost lane 1 or the target lane for a moment. No start; the rest is still checked.
        hold_reason = safe_reason
        safe, safe_reason = self._return_lane_safe(carstate, radarState, carrotMan, check_lane=False)
        trigger_ok = False
      if not safe:
        self._back_to_return_wait(safe_reason)
        return
      if self.mode == MODE_ADVICE:
        result = self._advice(carstate, BLINKER_RIGHT, safe, fsm_state, hold_reason=hold_reason)
      elif approval:
        result = self._approval_signal(carstate, BLINKER_RIGHT, lane_change_delay, safe, fsm_state, fsm_direction,
                                       trigger_ok=trigger_ok, hold_reason=hold_reason)
      else:
        result = self._signal(carstate, BLINKER_RIGHT, lane_change_delay, safe, fsm_state, fsm_direction,
                              trigger_ok=trigger_ok)
      if result is None:
        self._set_state(OvertakeState.CHANGING_RIGHT, "changing right")
        self.request = self.lamp = BLINKER_RIGHT
      elif result:
        holdoff = NO_APPROVAL_COOLDOWN_S if result in REQUEST_OVER else COOLDOWN_S
        self._back_to_return_wait(result, holdoff)
      return

    if state == OvertakeState.CHANGING_RIGHT:
      if self._steering_against(carstate, BLINKER_RIGHT):
        self.cancel("driver steering")
        return
      if fsm_state == LaneChangeState.laneChangeStarting:
        # Refresh right-rear clearance for DesireHelper's existing pre-crossing abort window.
        # The policy stays in CHANGING_RIGHT until the FSM actually aborts or finishes.
        self._track_rear(carstate, require_evidence=self.mode not in DRIVER_MODES)
        if crossing_window_open and self.rear_new_risk(BLINKER_RIGHT):
          self._back_to_return_wait("right rear risk before crossing")
          return
      result = self._changing(BLINKER_RIGHT, fsm_state)
      if result == "done":
        self._start_return_check(self.session)
        self.cancel("returned")
      elif result == "aborted":
        self._back_to_return_wait("return aborted")

  def _lane1_return_possible(self, fsm_state, driver_lever: bool, lateral_active: bool) -> bool:
    """Mode 2: ego drives in general lane 1 (confirmed) with lane 2 on its right: evaluate a return."""
    lanes = self.lanes
    return (self.cooldown <= 0.0 and fsm_state == LaneChangeState.off and not driver_lever and lateral_active
            and lanes.general_lane == 1 and lanes.physical_lane > 0 and not lanes.in_bus_lane
            and lanes.confidence == LaneConfidence.HIGH and lanes.general_lane_count != 1 and not lanes.mismatch)

  def _note_return(self, note: str):
    """Mode 2 return evaluation: record a changed reason at most once a second (desireLog), never every frame."""
    self.return_note_timer = max(0.0, self.return_note_timer - DT_MDL)
    if note != self.return_note and self.return_note_timer <= 0.0 and not self.log_event:
      self.return_note = note
      self.return_note_timer = 1.0
      speed = f" | {self.return_speed}" if self.return_speed else ""
      rear = f"{self.rear['left'].summary} {self.rear['right'].summary}"
      self.log_event = f"OVT M{self.mode} return: {note} | {self.lanes.summary}{speed} | {rear}"

  @staticmethod
  def _steering_against(carstate, direction: int) -> bool:
    if not carstate.steeringPressed:
      return False
    return carstate.steeringTorque < 0 if direction == BLINKER_LEFT else carstate.steeringTorque > 0
