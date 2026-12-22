"""Emergency Stop Assist decisions: request, road section, lane, shoulder, stop, cancel.

Pure logic without messaging: one Observation in, one Decision out, every model frame. Rules of thumb:
  * missing or invalid sensor data never reads as safe; it holds the lane change or the shoulder entry
  * the driver always wins: pedal, steering, CANCEL or the remote button end the request on the same frame
  * a hold never ends the request; only a cancel, a fault or the driver does
  * nothing here resumes by itself after a cancel, a fault, a stop or a restart
"""
from dataclasses import dataclass, field
import math

from openpilot.selfdrive.carrot.esa.const import (
  ACTIVE, CANCEL_SHOW_S, DUPLICATE_PRESS_S, ENTRY_DECEL, ENTRY_RETRY_S, ENTRY_SPEED, ENTRY_TIMEOUT_S, FAULT_SHOW_S, FAULT_VOICE_REPEAT_S,
  LABEL_DWELL_S, LANE_CLEAR_S, LINE_CLEARANCE_M, REJECT_SHOW_S, RESTORE_DELAY_S, SEARCH_DECEL, SEARCH_SPEED, SETTLE_S, STANDSTILL,
  START_SHOW_S, STEER_OVERRIDE_S, STOP_DECEL, STOP_MARGIN_M, STOPPED_CONFIRM_S, TRAFFIC_EVENT_AHEAD_M, VOICE_REPEAT_S, ZONE_STATE,
  Cancel, State, Zone)
from openpilot.selfdrive.carrot.esa.output import NEUTRAL, Command, ControlGate
from openpilot.selfdrive.carrot.esa.shoulder import HALF_WIDTH_M, RoadGeometry, Shoulder, ShoulderMonitor, entry_speed_for
from openpilot.selfdrive.carrot.esa.zones import RoadZones, ZoneStatus

MIN_RIGHT_LANE_M = 2.8
MAX_RIGHT_LANE_M = 4.5
# No shoulder in sight yet: ESA keeps searching. Any other reason is a hold.
SEARCH_REASONS = frozenset({'narrow', 'tooWide', 'edgeUnknown', 'widthChange', 'confirming', 'curve', 'speed', 'stopSpace'})
DWELL_STATES = frozenset({State.laneWait, State.searching, State.hold})


@dataclass(frozen=True)
class Observation:
  setting_on: bool = False
  button: bool = False              # the 3 s press was completed on this frame
  # openpilot and driver
  op_active: bool = False
  lat_active: bool = False
  long_active: bool = False
  brake: bool = False
  gas: bool = False
  steering: bool = False
  cancel_button: bool = False
  drive: bool = False
  left_blinker: bool = False        # the driver's lever
  v_ego: float = 0.0
  # health
  can_ok: bool = False
  camera_ok: bool = False
  steer_fault: bool = False
  steer_temp_fault: bool = False
  brake_fault: bool = False
  restarted: bool = False           # this process restarted while a request was active
  # road
  nav_valid: bool = False
  link_class: int = 0
  frwinfo: int = 0
  toll: int = 0
  tunnel: int = 0
  traffic_event: float = math.inf   # m to the next accident / construction / closure on the path
  map_lanes: int = 0                # 0x4B4, 0 unknown
  # lanes
  line_type: int = -1               # right ego line: colour * 10 + type, -1 unknown
  road: RoadGeometry = field(default_factory=RoadGeometry)
  lane_changing: bool = False       # modelV2: a lane change to the right is really running
  outer_line: float = math.nan      # the shoulder's lane line, m right of the car centre (tracked while entering)
  # right side
  bsd_ok: bool = False
  corner_ok: bool = False
  side_blocked: bool = False
  rear_blocked: bool = False
  # front radar
  radar_ok: bool = False
  tracks: tuple = ()
  verified_clear: bool = False      # proof that the shoulder is free of people and debris; no EV6 sensor gives it


@dataclass(frozen=True)
class Decision:
  state: State
  cancel: Cancel
  reason: str                       # why this state, a key of REASON_TEXT, '' none
  entry_holds: tuple
  lane_holds: tuple
  zones: ZoneStatus
  shoulder: Shoulder
  command: Command                  # requested
  applied: Command                  # what passed the gate: always neutral in this release
  blocked: bool
  candidate: bool                   # every entry check passes but the obstacle proof (and the speed, which ESA lowers)
  committed: bool
  request_time: float
  end_time: float
  voice: State
  voice_seq: int
  transition: str                   # "from>to:cause" on the frame of a change


class EmergencyStop:
  def __init__(self):
    self.zones = RoadZones()
    self.shoulder = ShoulderMonitor()
    self.gate = ControlGate()
    self.state = State.off
    self.cancel = Cancel.none
    self.reason = ''
    self.odo = 0.0
    self.last_time: float | None = None
    self.state_time = self.request_time = self.end_time = -math.inf
    self.press_time = -math.inf
    self.steer_since = self.clear_since = self.stop_since = None
    self.settle_until = -math.inf
    self.was_changing = False
    self.changes = 0
    self.speed_cap = self.offset = math.nan
    self.accel = 0.0
    self.stop_hold = False
    self.entry = None             # (time, odo, outer line at the start, free length, speed cap before)
    self.committed = False
    self.retry_at = -math.inf
    self.label = None             # (state, since) waiting for LABEL_DWELL_S
    self.voice, self.voice_seq = State.off, 0
    self.spoken = {}

  # ── bookkeeping ──
  def _set(self, state: State, now: float, reason: str = '') -> None:
    if state != self.state:
      if self.state in ACTIVE and state not in ACTIVE:
        self.end_time = now
      if self.state == State.entering and state != State.stopped:
        self.speed_cap = self.entry[4]  # dropped entry: back to the cruising cap, not a crawl in the lane
        self.entry = None
        self.committed = False
      self.transition = f"{self.state.name}>{state.name}:{reason or '-'}"
      self.state, self.state_time, self.label = state, now, None
      self._speak(state, now)
    self.reason = reason

  def _speak(self, state: State, now: float) -> None:
    once = state in (State.requested, State.canceled, State.stopped, State.rejected)
    repeat = FAULT_VOICE_REPEAT_S if state == State.fault else 0.0 if once else VOICE_REPEAT_S
    if state != State.off and now - self.spoken.get(state, -math.inf) >= repeat:
      self.spoken[state] = now
      self.voice, self.voice_seq = state, self.voice_seq + 1

  def _end(self, state: State, now: float, reason: str, cancel: Cancel = Cancel.none) -> None:
    self.cancel = cancel
    self._set(state, now, reason)
    self.speed_cap, self.accel = math.nan, 0.0
    self.clear_since = None

  # ── checks ──
  @staticmethod
  def fault(o: Observation) -> str:
    return ('camera' if not o.camera_ok else 'can' if not o.can_ok else 'steerFault' if o.steer_fault else 'brakeFault' if o.brake_fault else '')

  def refusal(self, o: Observation, zones: ZoneStatus) -> str:
    """Why a request cannot start, '' when it can."""
    if not o.setting_on:
      return 'settingOff'
    if fault := self.fault(o):
      return fault
    if not o.op_active:
      return 'notActive'
    if not o.lat_active:
      return 'lateralOff'
    if not o.long_active:
      return 'longitudinalOff'
    if not o.drive:
      return 'gear'
    if o.brake or o.gas:
      return 'driverInput'
    if not zones.nav_valid:
      return 'navLost'
    if not zones.highway:
      return 'notHighway'
    if not o.radar_ok:
      return 'radarFault'
    if not o.bsd_ok:
      return 'bsdFault'
    return '' if o.corner_ok else 'cornerFault'

  def cancel_cause(self, o: Observation, now: float) -> Cancel:
    self.steer_since = (self.steer_since if self.steer_since is not None else now) if o.steering else None
    if o.brake:
      return Cancel.brake
    if o.gas:
      return Cancel.gas
    if o.cancel_button:
      return Cancel.cancelButton
    if self.steer_since is not None and now - self.steer_since >= STEER_OVERRIDE_S:
      return Cancel.steering
    if not o.setting_on:
      return Cancel.settingOff
    # A CAN dropout also reads as "not active": fault() names it.
    return Cancel.disengaged if o.can_ok and not (o.op_active and o.drive) else Cancel.none

  def lane_holds(self, o: Observation, zones: ZoneStatus, now: float) -> list[str]:
    """Why a lane change to the right must not be asked now. Near an exit, fork, toll gate or rest area the lane on the
    right may be the one that leaves the road. Without navigation data the camera and the side sensors still decide."""
    holds = [zones.reason] if zones.active != Zone.none or zones.nav_valid and not zones.highway else []
    if o.steer_temp_fault or not o.lat_active:
      holds.append('steerTempFault')
    if o.left_blinker:
      holds.append('driverBlinker')
    if not o.road.valid:
      holds.append('laneInfoLost')
    if o.line_type < 0:
      holds.append('lineUnknown')
    elif o.line_type % 10 != 0:
      holds.append('lineSolid')
    if not MIN_RIGHT_LANE_M <= o.road.far_line <= MAX_RIGHT_LANE_M:
      holds.append('rightWidth')
    holds += self._side_holds(o)
    if 0 < o.map_lanes <= self.changes + 1:
      holds.append('laneCount')
    if now < self.settle_until:
      holds.append('settle')
    return holds

  @staticmethod
  def _side_holds(o: Observation) -> list[str]:
    holds = []
    if not o.bsd_ok:
      holds.append('bsdFault')
    if not o.corner_ok:
      holds.append('cornerFault')
    if o.side_blocked:
      holds.append('sideBlocked')
    if o.rear_blocked:
      holds.append('rearApproach')
    return holds

  def entry_holds(self, o: Observation, zones: ZoneStatus, shoulder: Shoulder, now: float) -> list[str]:
    """Why the shoulder must not be entered now, the most basic reason first."""
    holds = [zones.reason] if zones.reason else []
    if not zones.nav_valid and 'navLost' not in holds:
      holds.append('navLost')
    if o.traffic_event <= TRAFFIC_EVENT_AHEAD_M:
      holds.append('trafficEvent')
    if shoulder.reason:
      holds.append(shoulder.reason)
    holds += self._side_holds(o)
    if not o.radar_ok:
      holds.append('radarFault')
    if o.steer_temp_fault or not o.lat_active:
      holds.append('steerTempFault')
    if o.left_blinker:
      holds.append('driverBlinker')
    if now < self.settle_until:
      holds.append('settle')
    if now < self.retry_at:
      holds.append('entryTimeout')
    if not shoulder.reason or shoulder.reason == 'confirming':
      if shoulder.free_length <= 0:
        holds.append('obstacle' if shoulder.obstacles else 'stopSpace')
      elif shoulder.free_from > 0:
        holds.append('obstacle')   # the free part starts behind an object that must be passed first
      elif o.v_ego > entry_speed_for(shoulder.free_length) + 0.3:
        holds.append('speed')
    if shoulder.unverified:
      holds.append('obstacleUnverified')
    return holds

  # ── main ──
  def update(self, o: Observation, now: float) -> Decision:
    dt = 0.0 if self.last_time is None else min(max(0.0, now - self.last_time), 0.5)
    moved = o.v_ego * dt
    self.last_time = now
    self.odo += moved
    self.transition = ''
    zones = self.zones.update(now, self.odo, o.nav_valid, o.link_class, o.frwinfo, o.toll, o.tunnel)
    shoulder = self.shoulder.update(o.road, o.line_type, o.tracks, radar_ok=o.radar_ok, verified_clear=o.verified_clear, v_ego=o.v_ego,
                                    now=now, odo=self.odo, moved=moved)
    entry = self.entry_holds(o, zones, shoulder, now)
    lane = self.lane_holds(o, zones, now)

    if self.state in ACTIVE:
      cause = self.cancel_cause(o, now)
      fault = self.fault(o)
      if o.button and now - self.press_time >= DUPLICATE_PRESS_S:
        self.press_time = now
        self._end(State.canceled, now, '', Cancel.remote)
      elif cause != Cancel.none:
        self._end(State.canceled, now, '', cause)
      elif fault:
        self._end(State.fault, now, fault)
      else:
        self._advance(o, zones, shoulder, entry, lane, now)
    else:
      self.steer_since = None
      if o.restarted:
        self._end(State.fault, now, 'restarted')
      elif o.button and now - self.press_time >= DUPLICATE_PRESS_S:
        self.press_time = now
        self._request(o, zones, now)
      else:
        shown = {State.canceled: CANCEL_SHOW_S, State.rejected: REJECT_SHOW_S, State.fault: FAULT_SHOW_S}.get(self.state, 0.0)
        driver = self.state == State.fault and now - self.state_time >= CANCEL_SHOW_S and (o.brake or o.gas or o.steering)
        if self.state != State.off and (driver or now - self.state_time >= shown):
          self._set(State.off, now)
          self.cancel = Cancel.none
        elif self.state == State.fault:
          self._speak(State.fault, now)

    command = self._command(o, zones, shoulder, entry, lane, now, dt)
    applied = self.gate.apply(command)
    return Decision(state=self.state, cancel=self.cancel, reason=self.reason, entry_holds=tuple(entry), lane_holds=tuple(lane), zones=zones,
                    shoulder=shoulder, command=command, applied=applied, blocked=self.gate.blocked,
                    candidate=not set(entry) - {'obstacleUnverified', 'speed'}, committed=self.committed, request_time=self.request_time,
                    end_time=self.end_time, voice=self.voice, voice_seq=self.voice_seq, transition=self.transition)

  def _request(self, o: Observation, zones: ZoneStatus, now: float) -> None:
    refusal = self.refusal(o, zones)
    if refusal:
      self._end(State.rejected, now, refusal)
      return
    self.cancel = Cancel.none
    self.request_time = now
    self.end_time = -math.inf
    self.clear_since = self.stop_since = None
    self.settle_until = self.retry_at = -math.inf
    self.changes, self.was_changing = 0, o.lane_changing
    self.entry, self.committed, self.stop_hold = None, False, False
    # Never faster than at the request; from a traffic jam at most the entry speed, so that ESA never crawls.
    self.speed_cap = max(o.v_ego, ENTRY_SPEED)
    self.spoken = {}
    self._set(State.requested, now)

  def _show(self, state: State, now: float, reason: str) -> None:
    """Labels of the waiting states change only when they last; every other state changes at once."""
    if state == self.state or state not in DWELL_STATES or self.state not in DWELL_STATES:
      self.label = None
      self._set(state, now, reason)
    elif self.label is None or self.label[0] != state:
      self.label = (state, now)
    elif now - self.label[1] >= LABEL_DWELL_S:
      self._set(state, now, reason)

  def _advance(self, o: Observation, zones: ZoneStatus, shoulder: Shoulder, entry: list, lane: list, now: float) -> None:
    if self.was_changing and not o.lane_changing:
      self.settle_until = now + SETTLE_S
      self.clear_since = None
      self.changes += 1
    self.was_changing = o.lane_changing
    if self.state == State.stopped:
      return
    if self.state == State.entering:
      self._advance_entry(o, entry, now)
      return
    if now - self.request_time < START_SHOW_S:
      return
    self.clear_since = None if lane else self.clear_since if self.clear_since is not None else now
    if o.lane_changing:
      self._show(State.laneChange, now, 'laneChanging')
    elif zones.active in ZONE_STATE:
      self._show(ZONE_STATE[zones.active], now, zones.reason)
    elif shoulder.reason == 'notRightmost':
      self._show(State.laneWait, now, lane[0] if lane else '')
    elif not entry:
      self.entry = (now, self.odo, o.outer_line, shoulder.free_length, self.speed_cap)
      self.speed_cap = min(self.speed_cap, o.v_ego + 0.3)
      self._set(State.entering, now)
    else:
      hold = next((r for r in entry if r not in SEARCH_REASONS and r != 'obstacleUnverified'), None)
      searching = next((r for r in entry if r in SEARCH_REASONS), None)
      if hold is None and not set(entry) - {'obstacleUnverified', 'speed'} and 'obstacleUnverified' in entry:
        hold = 'obstacleUnverified'  # ESA does not slow down for a place it will not enter
      self._show(State.hold if hold else State.searching, now, hold or searching)

  def _advance_entry(self, o: Observation, entry: list, now: float) -> None:
    started, _odo, line_start, _length, _cap = self.entry
    line = o.outer_line
    if not self.committed:
      # Before the mirror reaches the line every check still counts. The wanted speed falls anyway, and the strip
      # needs no new confirmation while the car moves toward it.
      stop = [r for r in entry if r not in ('speed', 'confirming')]
      if stop:
        self._show(State.hold, now, stop[0])
      elif math.isfinite(line) and line <= HALF_WIDTH_M:
        self.committed = True
      elif now - started >= ENTRY_TIMEOUT_S and not (math.isfinite(line) and math.isfinite(line_start) and line_start - line > 0.3):
        self.retry_at = now + ENTRY_RETRY_S
        self._show(State.hold, now, 'entryTimeout')
      return
    # Past the line: finishing the stop is safer than swerving back into traffic.
    inside = math.isfinite(line) and line <= -(HALF_WIDTH_M + LINE_CLEARANCE_M)
    if o.v_ego >= STANDSTILL:
      self.stop_since = None
      return
    self.stop_hold = True
    self.stop_since = self.stop_since if self.stop_since is not None else now
    if inside and now - self.stop_since >= STOPPED_CONFIRM_S:
      self._set(State.stopped, now)

  def _command(self, o: Observation, zones: ZoneStatus, shoulder: Shoulder, entry: list, lane: list, now: float, dt: float) -> Command:
    if self.stop_hold and (o.brake or o.gas or not o.drive):
      # Ending ESA and letting the brakes go are separate: the hold ends when the driver has the car.
      self.stop_hold = False
    active = self.state in ACTIVE
    suspend = active or now - self.end_time < RESTORE_DELAY_S
    if not active:
      return Command(stop_hold=self.stop_hold, suspend_atc=suspend, suspend_overtake=suspend, suspend_auto_speed=suspend) if (
        suspend or self.stop_hold) else NEUTRAL
    self._speed(o, shoulder, entry, dt)
    changing = (self.state == State.laneWait and self.clear_since is not None and not lane and
                now - self.clear_since >= LANE_CLEAR_S)
    entering = self.state == State.entering
    offset = shoulder.target_offset if entering and not self.committed else self.offset if entering or self.state == State.stopped else math.nan
    return Command(right_blinker=not o.left_blinker, lane_change_right=changing, target_speed=self.speed_cap, target_accel=self.accel, lateral_offset=offset,
                   stop_request=self.committed and self.state in (State.entering, State.stopped),
                   stop_hold=self.stop_hold, suspend_atc=True, suspend_overtake=True, suspend_auto_speed=True)

  def _speed(self, o: Observation, shoulder: Shoulder, entry: list, dt: float) -> None:
    """Upper cap only, falling, never rising: every existing limit below it stays in charge."""
    goal, decel = self.speed_cap, 0.0
    if self.state == State.stopped:
      self.speed_cap, self.accel = 0.0, 0.0
      return
    if self.state == State.entering:
      _started, odo, _line, length, _cap = self.entry
      if not self.committed:
        self.offset = shoulder.target_offset
        goal, decel = entry_speed_for(length), ENTRY_DECEL
        goal = 0.0 if o.v_ego <= goal + 0.3 else goal
      else:
        room = max(1.0, length - STOP_MARGIN_M - (self.odo - odo))
        goal, decel = 0.0, min(STOP_DECEL, max(SEARCH_DECEL, o.v_ego ** 2 / (2 * room)))
    elif not set(entry) - {'speed', 'confirming'} and shoulder.free_length > 0:
      goal, decel = entry_speed_for(shoulder.free_length), ENTRY_DECEL
    elif self.state in (State.searching, State.hold):
      goal, decel = SEARCH_SPEED, SEARCH_DECEL
    if goal < self.speed_cap:
      self.speed_cap = max(goal, self.speed_cap - decel * dt)
      self.accel = -decel
    else:
      self.accel = 0.0
