"""Whether an ATC intersection turn ("turn left" / "turn right") is actually over, apart from the navigation guidance.

carrot_serv keeps a turn's guidance after its point (stock navigation: the same item down to -35 m,
VEHICLE_NAVI_PASSED_HOLD_M; carrot navigation: until its own end), and DesireHelper keeps the ATC turn signal
request while the guidance says "turn left/right". The request, and with it the lamp, therefore outlives the turn.
This tracker follows the vehicle through the turn and says when it is over:

  IDLE       no ATC turn guidance
  APPROACH   "turn left/right" guidance for an item, the vehicle has not started turning
  TURNING    the vehicle is rotating toward the guidance side near the guidance point
  COMPLETED  it rotated at least COMPLETE_HEADING_DEG toward that side, then drove straight again

COMPLETED needs all of: heading change (integrated modelV2.orientationRate yaw) toward the side, a steering wheel
back near center, a low yaw rate, and movement above SignalHold's stop speed for a time and a distance. A remaining
distance <= 0 or a small steering angle alone never completes a turn. When any input is missing for too long, the
item cannot complete here and the existing behavior (the request ends with the guidance) applies.

A completed item is remembered (CompletedTurn) so that the same guidance does not request the lamp again: a distance
correction, a GPS jump, repeated reception after a dropout, a navigation source change or a reroute that still
announces the turn just made. A different maneuver (another xTurnInfo, e.g. the opposite turn) or a same-side turn
clearly ahead of the completed one is a new item.

While the completed record is kept, completed_side names its side. With AtcTurnBlinkerOff 1 DesireHelper publishes it
(modelV2.meta.atcTurnDone) and carrot_serv ends the guidance item's ATC turn too: atcType "turn left/right done" and no
turn deceleration (atc_guidance.atc_turn_done_type). The record follows the item (xTurnInfo and odometer position),
not atcType, so the ended guidance does not undo it.

The thresholds below have not been validated on a real ATC turn: the logs available when this was written contain no
ATC turn (atcType never "turn ..."). The AtcTurnBlinkerOff param keeps the result in shadow (log only) by default.
"""
from dataclasses import dataclass
from enum import IntEnum
import math

from openpilot.selfdrive.controls.lib.desire_lib.atc_request import ATC_REQUEST_TYPES, NO_ITEM, AtcItem, same_item
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT

TURN_TYPES = {"turn left": BLINKER_LEFT, "turn right": BLINKER_RIGHT}

# APPROACH -> TURNING: rotating toward the side with the wheel turned that way, near the guidance point.
TURN_START_HEADING_DEG = 15.0
TURN_START_STEER_DEG = 30.0
TURN_START_MAX_REMAINING_M = 80.0   # carrot_serv announces "turn ..." from 43..60 m (start_turn_dist)
TURN_START_MIN_REMAINING_M = -60.0  # past the point (stock hold -35 m, carrot -50 m) without turning: not this turn
# TURNING -> COMPLETED
COMPLETE_HEADING_DEG = 60.0         # gentler junctions stay on the guidance end (no false completion)
STRAIGHT_YAW_DPS = 4.0
STRAIGHT_STEER_DEG = 30.0           # below SignalHold's HOLD_WHEEL_DEG (45): the car side does not hold the lamp
COMPLETE_MIN_SPEED = 2.0            # above SignalHold's HOLD_STOP_SPEED (1.5 m/s): not a stop hold either
STRAIGHT_MIN_S = 1.0
STRAIGHT_MIN_M = 5.0
TURN_MIN_TRAVEL_M = 10.0
TURN_MAX_TRAVEL_M = 150.0           # no completion within this: "not confirmed", the guidance end applies
YAW_INVALID_MAX_S = 0.5             # longer gaps in the yaw input make the item unable to complete
APPROACH_GUIDANCE_GAP_S = 3.0       # APPROACH survives a guidance dropout this long
# A completed turn's record
NEW_ITEM_MIN_REMAINING_M = 15.0     # a same-side item at most this far ahead is the turn just made
NEW_ITEM_GAP_M = 40.0               # ... and a new one lies at least this far beyond the completed point
RELEASE_TRAVEL_M = 300.0            # all guidance of the completed item is over (stock -35 m, carrot -50 m)
# Diagnostics: the actual lamp after the request ended
LAMP_OFF_CONFIRM_S = 1.0            # longer than the dark phase of the 0.7 s flasher period
LAMP_HOLD_REPORT_S = 1.5
LAMP_WATCH_MAX_S = 130.0            # SignalHold's HOLD_STOP_MAX is 120 s


class TurnState(IntEnum):
  IDLE = 0
  APPROACH = 1
  TURNING = 2
  COMPLETED = 3


def _side_name(side: int) -> str:
  return "left" if side == BLINKER_LEFT else "right" if side == BLINKER_RIGHT else "none"


def _source_name(vehicle_navi: bool) -> str:
  return "stock" if vehicle_navi else "carrot"


@dataclass
class CompletedTurn:
  side: int
  turn_info: int
  anchor: float | None
  vehicle_navi: bool
  odometer: float


class AtcTurnTracker:
  def __init__(self) -> None:
    self.t = 0.0
    self.events: list[str] = []
    self.done: CompletedTurn | None = None
    self.block_why = ""
    self.block_source = False
    self.last_guidance_absent = False
    self._blocking = False
    self._reset_tracking()
    self._reset_lamp_watch()
    self.prev_request = BLINKER_NONE

  def _reset_tracking(self) -> None:
    self.state = TurnState.IDLE if getattr(self, "done", None) is None else TurnState.COMPLETED
    self.side = BLINKER_NONE
    self.item: AtcItem = NO_ITEM
    self.vehicle_navi = False
    self.heading = 0.0
    self.heading_max = 0.0
    self.yaw_invalid_s = 0.0
    self.unreliable = False
    self.turn_start_odo = 0.0
    self.straight_s = 0.0
    self.straight_m = 0.0
    self.guidance_gap_s = 0.0
    self.guidance_seen = False

  def _reset_lamp_watch(self):
    self.watch_side = BLINKER_NONE
    self.watch_t0 = 0.0
    self.lamp_off_s = 0.0
    self.hold_reported = False

  def _event(self, text: str):
    self.events.append(f"ATC turn: {text}")

  @property
  def log_event(self) -> str:
    return "; ".join(self.events)

  @property
  def completed_side(self) -> int:
    """Side of the completed turn while its record is kept (released by a new maneuver, a new same-side item clearly
    ahead or RELEASE_TRAVEL_M), else BLINKER_NONE. carrot_serv applies it only to a current turn item of that side."""
    return self.done.side if self.done is not None else BLINKER_NONE

  @property
  def suppress(self) -> bool:
    """The current ATC guidance belongs to a completed turn: it must not request the turn signal again."""
    return self.state == TurnState.COMPLETED and self._blocking

  # ─────────────────────────────────────────────
  def update(self, *, atc_type: str, item: AtcItem, vehicle_navi: bool, odometer: float, v_ego: float,
             steering_deg: float, yaw_rate: float, dt: float) -> None:
    """atc_type: the guidance DesireHelper acts on this frame ("none" when it is blocked or not current).
    item: atc_request.atc_item for it (NO_ITEM when not current). yaw_rate: rad/s, left positive (NaN: missing)."""
    self.t += dt
    self.events = []
    self._blocking = False
    side = TURN_TYPES.get(atc_type, BLINKER_NONE)
    anchor = item.anchor if item.turn_info > 0 else None
    has_item = anchor is not None

    if self.done is not None:
      self._update_completed(atc_type, item, vehicle_navi, odometer, done=self.done, anchor=anchor)
    if self.done is not None:
      self.last_guidance_absent = not has_item
      return

    if self.state == TurnState.IDLE:
      if side != BLINKER_NONE and anchor is not None:
        self._start_approach(side, item, vehicle_navi, odometer, anchor=anchor)
      return

    # APPROACH / TURNING: follow the item and the vehicle
    if anchor is not None and side != BLINKER_NONE:
      if side != self.side or not same_item(item, self.item):
        reason = "opposite side" if side != self.side else "new item"
        self._event(f"{self.state.name.lower()} {_side_name(self.side)} replaced ({reason}, {_source_name(vehicle_navi)})")
        self._reset_tracking()
        self._start_approach(side, item, vehicle_navi, odometer, anchor=anchor)
        return
      if vehicle_navi != self.vehicle_navi:
        self._event(f"source {_source_name(self.vehicle_navi)} -> {_source_name(vehicle_navi)}, same item")
        self.vehicle_navi = vehicle_navi
      self.item = item
      self.guidance_gap_s = 0.0
    else:
      if self.guidance_seen:
        self._event(f"guidance end {_side_name(self.side)} remaining={self._remaining(odometer):.0f}m " +
                    f"state={self.state.name.lower()}")
      self.guidance_seen = False
      self.guidance_gap_s += dt
      if self.state == TurnState.APPROACH and self.guidance_gap_s > APPROACH_GUIDANCE_GAP_S:
        self._event(f"approach {_side_name(self.side)} dropped (no guidance)")
        self._reset_tracking()
        return
    if has_item and side != BLINKER_NONE:
      self.guidance_seen = True

    sign = 1.0 if self.side == BLINKER_LEFT else -1.0
    yaw_valid = math.isfinite(yaw_rate)
    steer_valid = math.isfinite(steering_deg)
    if yaw_valid:
      self.heading += math.degrees(yaw_rate) * sign * dt
      self.heading_max = max(self.heading_max, self.heading)
      self.yaw_invalid_s = 0.0
    else:
      self.yaw_invalid_s += dt
      if self.yaw_invalid_s > YAW_INVALID_MAX_S and not self.unreliable:
        self.unreliable = True
        self._event(f"{_side_name(self.side)} yaw input missing: cannot confirm completion")
    steer_toward = steering_deg * sign if steer_valid else 0.0
    remaining = self._remaining(odometer)

    if self.state == TurnState.APPROACH:
      if remaining < TURN_START_MIN_REMAINING_M:
        self._event(f"approach {_side_name(self.side)} passed the point without turning")
        self._reset_tracking()
        return
      if (yaw_valid and steer_valid and self.heading >= TURN_START_HEADING_DEG and steer_toward >= TURN_START_STEER_DEG
          and remaining <= TURN_START_MAX_REMAINING_M):
        self.state = TurnState.TURNING
        self.turn_start_odo = odometer
        self._event(f"turning {_side_name(self.side)} hdg={self.heading:.0f} steer={steering_deg:.0f} " +
                    f"remaining={remaining:.0f}m v={v_ego * 3.6:.0f}")
      return

    # TURNING
    straight = (yaw_valid and steer_valid and abs(math.degrees(yaw_rate)) <= STRAIGHT_YAW_DPS
                and abs(steering_deg) <= STRAIGHT_STEER_DEG and v_ego >= COMPLETE_MIN_SPEED)
    if straight:
      self.straight_s += dt
      self.straight_m += v_ego * dt
    else:
      self.straight_s = self.straight_m = 0.0
    travel = odometer - self.turn_start_odo
    if (not self.unreliable and self.heading >= COMPLETE_HEADING_DEG and self.straight_s >= STRAIGHT_MIN_S
        and self.straight_m >= STRAIGHT_MIN_M and travel >= TURN_MIN_TRAVEL_M):
      self.done = CompletedTurn(self.side, self.item.turn_info, self.item.anchor, self.vehicle_navi, odometer)
      self.block_why = "same item" if has_item else ""  # the completion event covers the guidance still on now
      self.block_source = self.vehicle_navi
      self.last_guidance_absent = not has_item
      self._event(f"completed {_side_name(self.side)} hdg={self.heading:.0f} straight={self.straight_s:.1f}s " +
                  f"remaining={remaining:.0f}m guidance={'on' if has_item else 'off'} src={_source_name(self.vehicle_navi)}")
      side_done = self.side
      self._reset_tracking()
      self.side = side_done
      self.state = TurnState.COMPLETED
      self._blocking = has_item and atc_type in ATC_REQUEST_TYPES
    elif travel > TURN_MAX_TRAVEL_M:
      self._event(f"{_side_name(self.side)} not confirmed after {travel:.0f}m hdg_max={self.heading_max:.0f}")
      self._reset_tracking()

  def _remaining(self, odometer: float) -> float:
    return self.item.anchor - odometer if self.item.anchor is not None else math.nan

  def _start_approach(self, side: int, item: AtcItem, vehicle_navi: bool, odometer: float, *, anchor: float) -> None:
    self._reset_tracking()
    self.state = TurnState.APPROACH
    self.side, self.item, self.vehicle_navi = side, item, vehicle_navi
    self.guidance_seen = True
    self._event(f"approach {_side_name(side)} src={_source_name(vehicle_navi)} remaining={anchor - odometer:.0f}m")

  def _update_completed(self, atc_type: str, item: AtcItem, vehicle_navi: bool, odometer: float, *,
                        done: CompletedTurn, anchor: float | None) -> None:
    travel = odometer - done.odometer
    release = ""
    if travel > RELEASE_TRAVEL_M:
      release = f"after {travel:.0f}m"
    elif anchor is not None and item.turn_info != done.turn_info:
      release = "new maneuver" if atc_type not in TURN_TYPES else "new turn (other side)"
    elif anchor is not None and done.anchor is not None:
      remaining = anchor - odometer
      if remaining > NEW_ITEM_MIN_REMAINING_M and anchor - done.anchor > NEW_ITEM_GAP_M:
        release = "new turn (same side)"
    if release:
      self._event(f"completed {_side_name(done.side)} released: {release}")
      self.done = None
      self._reset_tracking()
      side = TURN_TYPES.get(atc_type, BLINKER_NONE)
      if side != BLINKER_NONE and anchor is not None:
        self._start_approach(side, item, vehicle_navi, odometer, anchor=anchor)
      return
    self.state = TurnState.COMPLETED
    if anchor is None:
      self._blocking = False
      self.block_why = ""  # the next reception is logged again (repeated reception)
      return
    self._blocking = atc_type in ATC_REQUEST_TYPES
    if not self._blocking:
      return
    # One event per kind of block, not per frame.
    if vehicle_navi != self.block_source:
      why, detail = "source", f"source {_source_name(self.block_source)} -> {_source_name(vehicle_navi)}"
      self.block_source = vehicle_navi
    elif self.last_guidance_absent:
      why = detail = "repeated reception"
    elif done.anchor is not None and abs(anchor - done.anchor) > NEW_ITEM_MIN_REMAINING_M:
      why, detail = "distance correction", f"distance correction {anchor - done.anchor:+.0f}m"
    else:
      why = detail = "same item"
    if why != self.block_why and not (why == "same item" and self.block_why):
      self.block_why = why
      self._event(f"{atc_type} relight blocked ({detail}, remaining={anchor - odometer:.0f}m)")

  # ─────────────────────────────────────────────
  def observe_output(self, *, request: int, lamp_left: bool, lamp_right: bool, feedback_valid: bool, lever: int,
                     v_ego: float, steering_deg: float, reason: str, dt: float) -> None:
    """Diagnostics only: when the ATC turn request (modelV2.meta.atcBlinker for a turn) ended and when the lamp
    actually went out. A lamp still flashing after the request with no lever input is the car side holding it
    (SignalHold in blinker_kick: stopped or wheel turned) or the stock lever."""
    if self.prev_request in (BLINKER_LEFT, BLINKER_RIGHT) and request != self.prev_request:
      self._event(f"request end {_side_name(self.prev_request)} ({reason}) v={v_ego * 3.6:.0f} steer={steering_deg:.0f}")
      self._reset_lamp_watch()
      self.watch_side, self.watch_t0 = self.prev_request, self.t
    self.prev_request = request
    if self.watch_side == BLINKER_NONE:
      return
    if request in (BLINKER_LEFT, BLINKER_RIGHT):
      self._reset_lamp_watch()
      return
    elapsed = self.t - self.watch_t0
    if lever != 0:
      self._event(f"lamp watch {_side_name(self.watch_side)} ended by the driver lever at +{elapsed:.1f}s")
      self._reset_lamp_watch()
      return
    if not feedback_valid:
      self._event(f"lamp {_side_name(self.watch_side)} feedback unavailable: off time unknown")
      self._reset_lamp_watch()
      return
    lit = lamp_left if self.watch_side == BLINKER_LEFT else lamp_right
    self.lamp_off_s = 0.0 if lit else self.lamp_off_s + dt
    if self.lamp_off_s >= LAMP_OFF_CONFIRM_S:
      off_at = max(0.0, elapsed - self.lamp_off_s)
      self._event(f"lamp {_side_name(self.watch_side)} off +{off_at:.1f}s after request end")
      self._reset_lamp_watch()
    elif elapsed >= LAMP_HOLD_REPORT_S and not self.hold_reported and lit:
      self.hold_reported = True
      why = "stopped" if v_ego < 1.5 else "wheel turned" if abs(steering_deg) > 45.0 else "moving, wheel centered"
      self._event(f"lamp {_side_name(self.watch_side)} still on +{elapsed:.1f}s after request end ({why})")
    elif elapsed >= LAMP_WATCH_MAX_S:
      self._event(f"lamp {_side_name(self.watch_side)} still on after {elapsed:.0f}s")
      self._reset_lamp_watch()
