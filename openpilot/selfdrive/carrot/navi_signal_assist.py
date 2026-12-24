"""Mode-3 navigation assistance plus mode-3/4 distance-independent signal reference.

This consumes the direct custom navigation observation, not the HUD's selected
countdown or its color priority. The helper never grants departure permission.
The weighted vote can change a model-red classification only when its caller
independently permits a bounded rolling release.
"""
from dataclasses import dataclass
import math
import time


SOURCE = 'naver_traffic_signal_live_data'
MAX_SOURCE_AGE = 1.5
# carrotNavi publishes at 2 Hz; the vehicle-context checks remain separate.
MAX_SERVICE_AGE = 1.0
MAX_ROAD_AGE = 10.
RED_CONFIRM = .2
GREEN_CONFIRM = .7
# The app drops the red countdown 1-2 s before zero, about when the light really
# changes, but keeps sending RED until its green arrives (2-5 s later in logs).
RED_COUNTDOWN_END = 3    # s left; a countdown lost earlier than this is a data gap, not an ended red
LATE_GREEN_WINDOW = 6.   # s after the last countdown; a red still reported then counts again
MODE4_NAV_WEIGHT = .70
MODE4_COMMA_WEIGHT = .30


def _get(obj, name, default=None):
  if isinstance(obj, dict):
    return obj.get(name, default)
  return getattr(obj, name, default)


def _uint(value):
  return value if type(value) is int and 0 <= value < 2**64 else None


def _live_navigation(status):
  """Route guidance or SafeGuiding (안심주행); never simulation or off-route.

  SafeGuiding is handled exactly like route guidance. The custom CarrotNM APK
  reports it as mode='guidance', guidanceActive=True with routePresent=False;
  an APK that reports mode='safe_driving', guidanceActive=False is accepted too.
  """
  if _get(status, 'offRoute') is not False:
    return False
  mode, active = _get(status, 'mode'), _get(status, 'guidanceActive')
  return (mode == 'guidance' and active is True) or (mode == 'safe_driving' and active is False)


def _meta(meta):
  if _get(meta, 'present') is not True:
    return None
  values = tuple(_uint(_get(meta, name)) for name in
                 ('sequence', 'sourceTimestampMillis', 'receivedMonoTimeNanos'))
  return values if all(value is not None for value in values) and values[1] > 0 and values[2] > 0 else None


@dataclass(frozen=True)
class NaviSignalDecision:
  available: bool = False
  color: str = 'unknown'
  confirmed: bool = False
  hold: bool = False
  warn: bool = False
  released: bool = False
  reason: str = 'disabled'
  sequence: int = -1
  session: str = ''
  distance_m: int = -1
  distance_valid: bool = False
  # Local match to the selected driver movement after source/candidate checks.
  # This is independent of the APK's unchanged directionMatchVerified field;
  # it does not claim a camera-verified lane or physical signal identity.
  direction_verified: bool = False
  # RED whose own countdown has just run out: too late to argue against a model green.
  # Never a green permission, and it does not release a hold.
  countdown_ended: bool = False


@dataclass(frozen=True)
class WeightedSignalVote:
  eligible: bool
  nav_weight: float
  comma_weight: float
  preferred: str
  safe_state: str


def mode4_weighted_signal(comma_state: str, nav: NaviSignalDecision | None, *,
                          allow_green_release: bool = False) -> WeightedSignalVote:
  """70:30 preference for a confirmed, locally matched navigation movement.

  Navigation recognition has no distance threshold and permits absent distance.
  This is categorical priority, not a calibrated probability or a braking target.
  Conflicting navigation red/yellow suppresses Comma green to UNKNOWN, except a
  red whose countdown has just ended: Comma then decides alone. A nav
  green can clear a rolling model-red or model-unknown stop only if the caller
  separately verifies the physical stop-line distance, motion and all safety interlocks;
  the vote itself never authorizes a stopped vehicle to depart.
  """
  fallback = WeightedSignalVote(False, 0., 1., comma_state, comma_state)
  if (nav is None or comma_state not in ('off', 'red', 'green')
      or not nav.available or not nav.confirmed
      or nav.color not in ('red', 'yellow', 'green')
      or not nav.direction_verified
      or (nav.color == 'red' and nav.countdown_ended)):
    return fallback
  nav_vote = 'red' if nav.color in ('red', 'yellow') else 'green'
  red_score = MODE4_NAV_WEIGHT * (nav_vote == 'red') + MODE4_COMMA_WEIGHT * (comma_state == 'red')
  green_score = MODE4_NAV_WEIGHT * (nav_vote == 'green') + MODE4_COMMA_WEIGHT * (comma_state == 'green')
  preferred = 'red' if red_score > green_score else 'green'
  # A confirmed green NAV reference remains GREEN in the preference even when
  # the camera/model has no usable signal classification (OFF). This is NOT
  # a control-state override and never supplies acceleration permission.
  guarded = comma_state
  if comma_state == 'green' and preferred == 'red':
    guarded = 'off'  # Inhibit conflicting green; no navigation-only braking.
  elif (comma_state in ('red', 'off') and preferred == 'green' and allow_green_release
        and nav.distance_valid and type(nav.distance_m) is int and nav.distance_m >= 0):
    # Treat the confirmed NAV green as a normal green recognition for an
    # already-moving vehicle with an independently verified matching stop-line.
    # Includes a temporarily UNKNOWN model signal during a rolling stop.
    # No NAV-only standstill departure or bypass of driver/camera/lead holds.
    guarded = 'green'
  # Otherwise retain the original control state, even if NAV prefers green.
  return WeightedSignalVote(True, MODE4_NAV_WEIGHT, MODE4_COMMA_WEIGHT, preferred, guarded)


class NaviSignalAssist:
  def __init__(self):
    self.mode = None
    self.mode_since = math.inf
    self.last_now = -math.inf
    self.cooldown = -math.inf
    self.reference_only = None  # Keep reference-only and guided stop paths isolated.
    self.reset()
    self._reset_countdown()

  def reset(self):
    self.hold = False
    self.warned = False
    self.direction = None
    self.key = None
    self.release_key = None
    self.sequence = -1
    self.received = -math.inf
    self.source_stamp = -1
    self.last_distinct_receipt = -math.inf
    self.color = 'unknown'
    self.pending = 'unknown'
    self.pending_since = -math.inf
    self.count = 0
    self.confirmed = False

  def _reset_countdown(self):
    self.countdown_key = None
    self.countdown_left = None
    self.countdown_seen = -math.inf

  def _countdown_ended(self, now, key, color, remaining):
    """True shortly after a red counted down to its end without a new color.

    Needs a countdown seen on this same red. A red that never had one, or lost
    it with time left, keeps its full weight; so does one reported for longer
    than the late-green window, which may already be the next signal. The last
    countdown outlives a short source gap, which often falls on the change.
    """
    if color != 'red' or key != self.countdown_key:
      self._reset_countdown()
    if color == 'red' and remaining is not None and remaining > 0:
      self.countdown_key, self.countdown_left, self.countdown_seen = key, remaining, now
      return False
    return (self.countdown_left is not None and self.countdown_left <= RED_COUNTDOWN_END
            and 0 <= now - self.countdown_seen <= LATE_GREEN_WINDOW)

  def _clear_votes(self, *, clear_release=False):
    self.pending = 'unknown'
    self.pending_since = -math.inf
    self.count = 0
    self.confirmed = False
    if clear_release:
      self.release_key = None

  def _unknown(self, reason):
    self._clear_votes(clear_release=True)
    return NaviSignalDecision(hold=self.hold, reason=reason)

  @staticmethod
  def _observation(navi, now, direction='STRAIGHT', *, require_guidance=True):
    """Require provenance shared with the direct traffic_signal item.

    signalHud alone can contain legacy/global or nested-route observations.
    trafficSignal.visible is intentionally false in the current custom APK.
    """
    if (_uint(_get(navi, 'schemaVersion')) != 1 or _get(navi, 'connected') is not True
        or not isinstance(_get(navi, 'sessionId'), str) or not _get(navi, 'sessionId')):
      return None, 'disconnected'
    direct = _get(navi, 'trafficSignal')
    hud = _get(navi, 'signalHud')
    direct_meta = _meta(_get(direct, 'meta'))
    hud_meta = _meta(_get(hud, 'meta'))
    if (_get(direct, 'source') != SOURCE or _get(direct, 'visible') is not False
        or direct_meta is None or direct_meta != hud_meta):
      return None, 'not_direct_source'
    receipt = direct_meta[2] / 1e9
    if not 0 <= now - receipt <= MAX_SOURCE_AGE:
      return None, 'source_stale'
    if require_guidance:
      # Mode 3 retains strict live-navigation gates for any vehicle intervention:
      # fresh route guidance or SafeGuiding, never simulation, off-route or stale.
      status = _get(navi, 'navigationStatus')
      status_meta = _meta(_get(status, 'meta'))
      if (status_meta is None or not 0 <= now - status_meta[2] / 1e9 <= MAX_SOURCE_AGE
          or not _live_navigation(status)):
        return None, 'not_live_guidance'
    # Mode 4 accepts fresh references the same way in route guidance and safe
    # driving. Any model correction is separately gated by the caller.
    vehicle = _get(navi, 'vehicle')
    if _get(_get(vehicle, 'meta'), 'present') is True and _get(vehicle, 'virtualGps') is not False:
      return None, 'virtual_gps'
    lane = _get(navi, 'laneCurrent')
    lane_meta = _get(lane, 'meta')
    lane_receipt = _uint(_get(lane_meta, 'receivedMonoTimeNanos'))
    if (_get(lane_meta, 'present') is True and lane_receipt is not None and lane_receipt > 0
        and 0 <= now - lane_receipt / 1e9 <= MAX_ROAD_AGE
        and _get(lane, 'roadCategoryValid') is True and _get(lane, 'roadCategory') in (0, 1)):
      return None, 'motorway'
    candidates = _get(hud, 'candidates')
    try:
      if candidates is None or not 1 <= len(candidates) <= 4:
        return None, 'no_candidates'
      if direction not in ('STRAIGHT', 'LEFT'):
        return None, 'unsupported_movement'
      by_direction = {}
      group = None
      directions = set()
      for candidate in candidates:
        candidate_direction, state = _get(candidate, 'direction'), _get(candidate, 'state')
        index, candidate_group = _uint(_get(candidate, 'signalIndex')), _uint(_get(candidate, 'groupIndex'))
        if (candidate_direction not in ('STRAIGHT', 'LEFT', 'RIGHT', 'U_TURN')
            or state not in ('RED', 'YELLOW', 'GREEN', 'RED_BLINK', 'YELLOW_BLINK', 'GREEN_BLINK')
            or index is None or index > 11 or candidate_group is None or candidate_group > 7):
          return None, 'malformed_candidates'
        if candidate_direction in directions:
          return None, 'duplicate_direction'
        directions.add(candidate_direction)
        if group is not None and group != candidate_group:
          return None, 'mixed_groups'
        group = candidate_group
        remaining = _uint(_get(candidate, 'remainingSec')) if _get(candidate, 'remainingValid') is True else None
        by_direction[candidate_direction] = (state, index, remaining)
      selected = by_direction.get(direction)
      reason = 'navigation_reference'
      if direction == 'LEFT':
        if selected is not None and selected[0] not in ('RED', 'YELLOW', 'GREEN'):
          # Blinking is not an explicit protected-left permission.
          selected = ('RED', selected[1], None)
          reason = 'left_turn_not_allowed'
        elif selected is None:
          straight = by_direction.get('STRAIGHT')
          if straight is None or straight[0] not in ('RED', 'YELLOW', 'GREEN'):
            return None, 'no_left_signal'
          # This is an internal permission veto, never a fabricated wire lamp.
          selected = ('RED', -1, None)
          reason = 'left_turn_not_allowed'
      if selected is None:
        return None, 'no_straight_signal'
      if selected[0] not in ('RED', 'YELLOW', 'GREEN'):
        return None, 'blinking_straight'
    except (AttributeError, TypeError, ValueError, OverflowError):
      return None, 'malformed_candidates'
    state, _, remaining = selected
    # signalIndex is an array position, not a physical signal identity. Other
    # indications may appear before the same movement without changing it.
    key = (str(_get(navi, 'sessionId')), group, direction)
    return (key, state.lower(), *direct_meta, receipt, remaining), reason

  def update(self, now, navi, *, mode, valid, received_s, enabled, drive, speed,
             gas, brake, turning, departure, direction='STRAIGHT'):
    """Return an observation and optional veto; never a green permission."""
    finite_now = isinstance(now, (int, float)) and math.isfinite(now)
    if mode != self.mode:
      self.reset()
      self._reset_countdown()
      self.mode, self.mode_since = mode, now if finite_now else math.inf
      self.cooldown = -math.inf
    if finite_now and not math.isfinite(self.mode_since):
      self.mode_since = now
    # Route guidance and safe driving (안심주행) take the same path in both
    # modes: mode 3 keeps its navigation hold/prepare actions in safe driving
    # too, and mode 4 is recognition-only in both.
    # Mode 3 remains recognition-only when cruise/control is not enabled;
    # it must never acquire NAV-owned stop authority from an inactive system.
    reference_only = mode == 4 or (mode == 3 and not enabled)
    if reference_only != self.reference_only:
      # Never inherit a previously guided red hold or confirmed observation
      # when changing to/from reference-only recognition.
      self.reset()
      self._reset_countdown()
      self.reference_only = reference_only
      self.mode_since = now if finite_now else math.inf
    if reference_only:
      # No red stop-latch, departure veto, warnings, releases or deceleration.
      # Only fresh and temporally stable NAV observations can be prioritized
      # in the final recognition display.
      if not finite_now or now < self.last_now:
        self.reset()
        self.last_now = now if finite_now else -math.inf
        return NaviSignalDecision(reason='clock_discontinuity')
      self.last_now = now
      if (not valid or not isinstance(received_s, (int, float))
          or not math.isfinite(received_s) or not 0 <= now - received_s <= MAX_SERVICE_AGE
          or not drive):
        self.reset()
        return NaviSignalDecision(reason='invalid_context')
      if turning or direction not in ('STRAIGHT', 'LEFT'):
        self.reset()
        return NaviSignalDecision(reason='turning_or_unknown_direction')
      try:
        observation, reason = self._observation(navi, now, direction, require_guidance=False)
      except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        observation, reason = None, 'malformed'
      if observation is None or reason not in ('navigation_reference', 'left_turn_not_allowed'):
        self.reset()
        return NaviSignalDecision(reason=reason)
      key, color, sequence, stamp, _, receipt, remaining = observation
      if receipt < self.mode_since:
        self.reset()
        return NaviSignalDecision(reason='pre_mode_observation')
      if key != self.key:
        self.reset()
        self.key = key
      if (sequence < self.sequence or stamp < self.source_stamp or receipt < self.received):
        self.reset()
        return NaviSignalDecision(reason='reordered_source')
      distinct = sequence > self.sequence and stamp > self.source_stamp
      if not distinct:
        # A repeated frame must never re-arm a confirmation or alter its color.
        if (sequence != self.sequence or stamp != self.source_stamp
            or color != self.color or now - self.last_distinct_receipt > MAX_SOURCE_AGE):
          self.reset()
          return NaviSignalDecision(reason='repeated_or_stale_source')
      else:
        gap = receipt - self.last_distinct_receipt
        if color != self.pending or gap > MAX_SOURCE_AGE:
          self.pending, self.pending_since, self.count = color, receipt, 0
        self.count += 1
        self.last_distinct_receipt = receipt
        self.color = color
        duration = GREEN_CONFIRM if color == 'green' else RED_CONFIRM
        self.confirmed = self.count >= 2 and receipt - self.pending_since >= duration - 1e-9
      self.sequence, self.source_stamp, self.received = sequence, stamp, receipt
      direct = _get(navi, 'trafficSignal')
      distance = _get(direct, 'distanceM')
      distance_valid = (_get(direct, 'distanceValid') is True
                        and type(distance) is int and 0 <= distance <= 100_000)
      # The branch selects STRAIGHT/LEFT from a fresh direct candidate group.
      # Keep the APK's wire verification flag untouched; a distance-only APK
      # can participate without pretending it verified our lane or approach.
      return NaviSignalDecision(available=True, color=color, confirmed=self.confirmed,
                                reason=(reason if reason == 'left_turn_not_allowed' else 'navigation_reference_only'),
                                sequence=sequence,
                                session=key[0], distance_m=distance if distance_valid else -1,
                                distance_valid=distance_valid,
                                direction_verified=direction in ('STRAIGHT', 'LEFT'),
                                countdown_ended=self._countdown_ended(now, key, color, remaining))
    if mode != 3 or not enabled or not drive:
      self.reset()
      self.last_now = now if finite_now else -math.inf
      return NaviSignalDecision()
    if not finite_now or now < self.last_now:
      self.last_now = now if finite_now else -math.inf
      return self._unknown('clock_discontinuity')
    self.last_now = now
    if direction not in ('STRAIGHT', 'LEFT'):
      return self._unknown('unsupported_movement')
    if direction != self.direction:
      # Physical intent retires only this helper's previous movement veto.
      # It creates neither a release event nor a green acceleration permission.
      self.reset()
      self.direction = direction
    if gas:
      self.reset()
      self.cooldown = now + 10.
      return NaviSignalDecision(reason='driver_gas')
    if not isinstance(speed, (int, float)) or not math.isfinite(speed):
      return self._unknown('invalid_speed')
    if abs(speed) > 5 / 3.6:
      # Moving references remain usable for bounded preparation, but a stop
      # from a previous stop/creep phase cannot reappear after departure.
      self.hold = self.warned = False
      self.release_key = None
    if now < self.cooldown:
      return NaviSignalDecision(reason='driver_cooldown')
    if (not valid or not isinstance(received_s, (int, float)) or not math.isfinite(received_s)
        or not 0 <= now - received_s <= MAX_SERVICE_AGE):
      return self._unknown('invalid_context')
    if turning:
      return self._unknown('turning')
    try:
      observation, reason = self._observation(navi, now, direction)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return self._unknown('malformed')
    if observation is None:
      return self._unknown(reason)
    key, color, sequence, stamp, _, receipt, remaining = observation
    if receipt < self.mode_since:
      return self._unknown('pre_mode_observation')
    if key != self.key:
      self._clear_votes(clear_release=True)
      self.key, self.sequence, self.source_stamp = key, -1, -1
      self.received = self.last_distinct_receipt = -math.inf
    if sequence < self.sequence or receipt < self.received or stamp < self.source_stamp:
      # Reacquire from this lower baseline on a subsequent genuine source
      # update, but do not inherit release rights across a clock/sequence jump.
      self.sequence, self.source_stamp, self.received = sequence, stamp, receipt
      self.last_distinct_receipt = -math.inf
      return self._unknown('reordered_source')
    repeated = sequence == self.sequence or stamp == self.source_stamp
    if repeated:
      if (color != self.color or (sequence == self.sequence and (receipt != self.received or stamp != self.source_stamp))
          or not 0 <= now - self.last_distinct_receipt <= MAX_SOURCE_AGE):
        return self._unknown('repeated_or_stale_source')
    else:
      gap = receipt - self.last_distinct_receipt
      if color != self.pending or gap > MAX_SOURCE_AGE:
        self._clear_votes(clear_release=gap > MAX_SOURCE_AGE)
        self.pending, self.pending_since = color, receipt
      self.count += 1
      self.last_distinct_receipt = receipt
      self.color = color
      duration = GREEN_CONFIRM if color == 'green' else RED_CONFIRM
      self.confirmed = self.count >= 2 and receipt - self.pending_since >= duration - 1e-9
    self.sequence, self.source_stamp, self.received = sequence, stamp, receipt
    released = False
    if self.confirmed and color in ('red', 'yellow') and abs(speed) <= .3:
      self.hold = True
      self.release_key = key
    elif self.confirmed and color == 'green' and self.hold and self.release_key == key:
      self.hold = self.warned = False
      self.release_key = None
      released = True
    warn = self.hold and departure and not brake and not self.warned
    self.warned |= warn
    # Mode 3 keeps its original signal auxiliary hold/prepare actions while
    # using the same explicit distance and locally selected movement as 4.
    direct = _get(navi, 'trafficSignal')
    distance = _get(direct, 'distanceM')
    distance_valid = (_get(direct, 'distanceValid') is True
                      and type(distance) is int and 0 <= distance <= 100_000)
    return NaviSignalDecision(True, color, self.confirmed, self.hold, warn, released,
                              reason, sequence, key[0],
                              distance_m=distance if distance_valid else -1,
                              distance_valid=distance_valid,
                              direction_verified=direction in ('STRAIGHT', 'LEFT'),
                              countdown_ended=self._countdown_ended(now, key, color, remaining))


class NaviSignalRuntime:
  """An optional subscription, outside plannerd's required service checks."""
  def __init__(self, sm_factory=None):
    self.sm_factory = sm_factory
    self.sm = None

  def read(self, mode, now=None):
    if mode not in (3, 4):
      self.sm = None
      return None, False, 0., time.monotonic() if now is None else now
    try:
      if self.sm is None:
        if self.sm_factory is None:
          from openpilot.cereal import messaging
          self.sm = messaging.SubMaster(['carrotNavi'])
        else:
          self.sm = self.sm_factory()
      self.sm.update(0)
      current = time.monotonic() if now is None else now
      valid = bool(self.sm.seen['carrotNavi'] and self.sm.valid['carrotNavi'] and self.sm.alive['carrotNavi'])
      return self.sm['carrotNavi'], valid, self.sm.recv_time['carrotNavi'], current
    except (AttributeError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError):
      return None, False, 0., time.monotonic() if now is None else now
