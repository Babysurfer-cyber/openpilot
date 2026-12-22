"""esad: reads the car, the model and the remote, runs core.EmergencyStop and publishes emergencyStopAssist (20 Hz).

Runs onroad while the EmergencyStopAssist setting is on. It subscribes only; no controller reads what it publishes, and
selfdrived ignores this process, so a crash here never disengages openpilot. The state lives in this process alone:
after a reboot or a restart of openpilot nothing resumes. If only this process restarts during a request, the driver
gets the "unavailable, take control" warning instead of a silent stop of the feature.
"""
import math
from pathlib import Path
import time

from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot.bluetooth.model import EMERGENCY_ACTION, RUNTIME, CommandReader, config, read_json
from openpilot.selfdrive.carrot.esa.const import ACTIVE, State
from openpilot.selfdrive.carrot.esa.core import Decision, EmergencyStop, Observation
from openpilot.selfdrive.carrot.esa.output import CONTROL_OUTPUT_ENABLED
from openpilot.selfdrive.carrot.esa.shoulder import GRID_M, RoadGeometry, Track, interp
from openpilot.selfdrive.controls.lib.desire_lib.rear_side import RearSideMonitor

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
ACTIVE_MARKER = Path('/dev/shm/carrot-esa-active')   # gone after a reboot
RESTART_WINDOW_S = 60.0
STALE_S = 0.5
EVENT_CATEGORIES = (1, 2, 4)      # Naver: accident, construction, closure
EVENT_STALE_S = 10.0


def geometry(model) -> RoadGeometry:
  lines, edges = model.laneLines, model.roadEdges
  probs, line_stds, edge_stds = model.laneLineProbs, model.laneLineStds, model.roadEdgeStds
  if len(lines) != 4 or len(edges) != 2 or len(probs) != 4 or len(line_stds) != 4 or len(edge_stds) != 2:
    return RoadGeometry()
  x, line, edge = list(lines[2].x), list(lines[2].y), list(edges[1].y)
  edge_x = list(edges[1].x)
  if len(x) < 2 or len(x) != len(line) or len(edge_x) != len(edge) or len(edge) < 2:
    return RoadGeometry()
  values = (*line, *edge, *x, *edge_x, *probs, *line_stds, *edge_stds)
  if not all(math.isfinite(v) for v in values):
    return RoadGeometry()
  far = lines[3].y[0] - lines[2].y[0] if len(lines[3].y) else 0.0
  return RoadGeometry(valid=True, right_line=tuple(interp(g, x, line) for g in GRID_M), edge=tuple(interp(g, edge_x, edge) for g in GRID_M),
                      line_prob=float(probs[2]), line_std=float(line_stds[2]), far_line_prob=float(probs[3]),
                      far_line=float(far) if probs[3] >= 0.3 else 0.0, edge_std=float(edge_stds[1]), curvature=float(model.action.desiredCurvature))


class OuterLine:
  """The shoulder's lane line relative to the car. While the car crosses it, it turns from the model's right ego line
  into the left one: follow the nearest line instead of an index."""
  MAX_STEP_M = 0.6

  def __init__(self):
    self.y = math.nan

  def update(self, model, entering: bool) -> float:
    lines = model.laneLines
    if len(lines) != 4 or any(len(line.y) == 0 for line in lines):
      self.y = math.nan
      return self.y
    if not entering or not math.isfinite(self.y):
      self.y = float(lines[2].y[0])
      return self.y
    y = min((float(lines[i].y[0]) for i in (1, 2)), key=lambda value: abs(value - self.y))
    if abs(y - self.y) <= self.MAX_STEP_M:
      self.y = y
    return self.y


class DriverInput:
  """Pedals, wheel, lever and CANCEL over every carState since the last model frame: a tap must not fall between two."""
  def __init__(self):
    self.clear()

  def clear(self):
    self.brake = self.gas = self.cancel = False

  def add(self, cs) -> None:
    self.brake |= bool(cs.brakePressed)
    self.gas |= bool(cs.gasPressed)
    self.cancel |= any(b.pressed and str(b.type) == 'cancel' for b in cs.buttonEvents)


def traffic_event(sm, now: float) -> float:
  if not (sm.alive['carrotNavi'] and sm.valid['carrotNavi']):
    return math.inf
  events = sm['carrotNavi'].trafficEvents
  if not events.valid or not 0 <= now - events.meta.receivedMonoTimeNanos * 1e-9 <= EVENT_STALE_S:
    return math.inf
  return min((float(e.distanceM) for e in events.events if e.category in EVENT_CATEGORIES and e.distanceM >= 0), default=math.inf)


class Adapter:
  """Messages to Observation. `verified_clear` is always False: see shoulder.py."""
  def __init__(self):
    self.rear = RearSideMonitor('right')
    self.outer = OuterLine()

  def observe(self, sm, driver: DriverInput, *, now: float, setting_on: bool, button: bool, restarted: bool, entering: bool) -> Observation:
    cs, model, controls, state = sm['carState'], sm['modelV2'], sm['carControl'], sm['selfdriveState']
    def fresh(service):
      return sm.seen[service] and sm.valid[service] and now - sm.recv_time[service] <= STALE_S
    can_ok, camera_ok = fresh('carState') and bool(cs.canValid), fresh('modelV2')
    monitored = can_ok and bool(cs.bsdDataMonitorAvailable)
    corner_ok = monitored and bool(cs.rightBsdCornerValid)
    self.rear.update(cs.rightRearLongDist, cs.rightRearLatDist, corner_ok, cs.vEgo)
    v = float(cs.vEgo)
    radar = sm['liveTracks']
    radar_ok = fresh('liveTracks') and not (radar.errors.canError or radar.errors.radarFault or radar.errors.radarUnavailableTemporary)
    meta = model.meta
    driver.add(cs)
    controls_ok = fresh('carControl')
    observation = Observation(
      setting_on=setting_on, button=button, restarted=restarted,
      op_active=fresh('selfdriveState') and bool(state.active), lat_active=controls_ok and bool(controls.latActive),
      long_active=controls_ok and bool(controls.longActive), brake=driver.brake, gas=driver.gas, steering=bool(cs.steeringPressed),
      cancel_button=driver.cancel, drive=str(cs.gearShifter) == 'drive', left_blinker=bool(cs.leftBlinker), v_ego=v,
      can_ok=can_ok, camera_ok=camera_ok, steer_fault=bool(cs.steerFaultPermanent), steer_temp_fault=bool(cs.steerFaultTemporary),
      brake_fault=bool(cs.accFaulted), nav_valid=can_ok and bool(cs.navDataValid), link_class=int(cs.navLinkClass), frwinfo=int(cs.navFrwinfo),
      toll=int(cs.navTollExist), tunnel=int(cs.navTunnelExist), traffic_event=traffic_event(sm, now),
      map_lanes=int(cs.vehicleNaviMapLaneCount) if cs.vehicleNaviMapLaneCountValid else 0,
      line_type=int(cs.rightLaneLine) if can_ok and cs.laneLineInfoValid else -1, road=geometry(model) if camera_ok else RoadGeometry(),
      lane_changing=meta.laneChangeDirection == LaneChangeDirection.right and
                    meta.laneChangeState in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing),
      outer_line=self.outer.update(model, entering) if camera_ok else math.nan,
      bsd_ok=monitored and bool(cs.rightBsdStockValid), corner_ok=corner_ok, side_blocked=bool(cs.rightBlindspot),
      rear_blocked=self.rear.status().blocked, radar_ok=radar_ok,
      tracks=tuple(Track(float(p.dRel), -float(p.yRel), float(p.vRel) + v, int(p.trackId)) for p in radar.points) if radar_ok else ())
    driver.clear()
    return observation


def fill(msg, o: Observation, d: Decision, core: EmergencyStop, *, button: str, connected: bool, rear_distance: float) -> None:
  z, s = d.zones, d.shoulder
  msg.state, msg.cancelCause, msg.voice = d.state.name, d.cancel.name, d.voice.name
  msg.reason, msg.transition, msg.voiceSeq = d.reason, d.transition, d.voice_seq
  msg.requestTime = d.request_time if math.isfinite(d.request_time) else 0.0
  msg.endTime = d.end_time if math.isfinite(d.end_time) else 0.0
  msg.requestButton, msg.remoteConnected = button, connected
  msg.controlEnabled, msg.controlBlocked = CONTROL_OUTPUT_ENABLED, d.blocked
  msg.highway, msg.linkClass, msg.navValid = z.highway, max(0, o.link_class), o.nav_valid
  msg.frwinfo, msg.tollExist, msg.tunnelExist = max(0, o.frwinfo), max(0, o.toll), max(0, o.tunnel)
  msg.frwinfoChangeTime, msg.tollChangeTime, msg.tunnelChangeTime = (core.zones.signals[n].changed_time for n in ('frwinfo', 'toll', 'tunnel'))
  msg.zone, msg.zoneLost, msg.clearanceZone, msg.clearanceLeft = z.active.name, z.lost, z.clearance.name, z.clearance_left
  msg.trafficEventDistance = o.traffic_event if math.isfinite(o.traffic_event) else -1.0
  msg.mapLaneCount, msg.laneChanges, msg.rightLineType = max(0, o.map_lanes), min(core.changes, 255), o.line_type
  msg.rightLineProb, msg.rightLineStd, msg.farLineProb, msg.rightLaneWidth = o.road.line_prob, o.road.line_std, o.road.far_line_prob, o.road.far_line
  msg.laneHolds, msg.entryHolds = list(d.lane_holds), list(d.entry_holds)
  msg.rightLineY, msg.roadEdgeY, msg.roadEdgeStd = list(o.road.right_line), list(o.road.edge), o.road.edge_std
  msg.shoulderWidth, msg.shoulderWidthMin, msg.shoulderWidthChange = s.width, s.width_min, s.width_change
  msg.shoulderConfidence, msg.shoulderConfirmed, msg.shoulderReason = s.confidence, s.confirmed, s.reason
  obstacles = msg.init('obstacles', len(s.obstacles))
  for item, (first, last, speed) in zip(obstacles, s.obstacles, strict=True):
    setattr(item, 'from', first)
    item.to, item.speed = last, speed
  msg.obstacleVerified, msg.freeFrom, msg.freeLength = not s.unverified, s.free_from, s.free_length
  msg.candidate, msg.committed, msg.barrierClearance = d.candidate, d.committed, s.clearance
  msg.bsdValid, msg.cornerValid, msg.rightBlindspot, msg.rearBlocked = o.bsd_ok, o.corner_ok, o.side_blocked, o.rear_blocked
  msg.rearDistance, msg.radarValid, msg.vEgo = rear_distance, o.radar_ok, o.v_ego
  for out, command in ((msg.requested, d.command), (msg.applied, d.applied)):
    out.rightBlinker, out.laneChangeRight, out.stopRequest, out.stopHold = (
      command.right_blinker, command.lane_change_right, command.stop_request, command.stop_hold)
    out.targetSpeed, out.targetAccel, out.lateralOffset = command.target_speed, command.target_accel, command.lateral_offset
    out.suspendAtc, out.suspendOvertake, out.suspendAutoSpeed = command.suspend_atc, command.suspend_overtake, command.suspend_auto_speed


class Remote:
  """The emergency button of the mapped remotes and whether one of them is connected."""
  def __init__(self):
    self.commands = CommandReader('emergency')
    self.next_status = 0.0
    self.connected = False
    self.button = ''

  def update(self, now: float) -> bool:
    if now >= self.next_status:
      self.next_status = now + 1.0
      status = read_json(RUNTIME / 'status.json', {}) or {}
      mapped = {mac for mac, device in config()['devices'].items() if device['enabled'] and EMERGENCY_ACTION in device['mapping'].values()}
      grabbed = status.get('grabbed', []) if isinstance(status, dict) else []
      fresh = isinstance(status, dict) and isinstance(status.get('time'), (int, float)) and 0 <= now - status['time'] <= 2.0
      self.connected = bool(fresh and isinstance(grabbed, list) and mapped & set(grabbed))
    if self.commands.read() != EMERGENCY_ACTION:
      return False
    self.button = self.commands.button
    return True


class ActiveMarker:
  """A stamp that exists only during a request. A clean stop removes it, so one found within a minute means that this
  process died during the request."""
  def __init__(self, path: Path = ACTIVE_MARKER):
    self.path = path
    self.stamp = -math.inf

  def died(self, now: float) -> bool:
    try:
      age = now - float(self.path.read_text())
    except (OSError, ValueError):
      age = math.inf
    self.path.unlink(missing_ok=True)
    return 0.0 <= age < RESTART_WINDOW_S

  def update(self, active: bool, now: float) -> None:
    if active and now - self.stamp >= 1.0:
      self.stamp = now
      self.path.write_text(str(now))
    elif not active and self.stamp > -math.inf:
      self.clear()

  def clear(self) -> None:
    self.stamp = -math.inf
    self.path.unlink(missing_ok=True)


def main():
  marker = ActiveMarker()
  try:
    run(marker)
  except KeyboardInterrupt:   # the manager stops it: setting off, offroad or shutdown
    marker.clear()
    raise


def run(marker: ActiveMarker) -> None:
  params = Params()
  pm = messaging.PubMaster(['emergencyStopAssist'])
  sm = messaging.SubMaster(['modelV2', 'carState', 'carControl', 'selfdriveState', 'liveTracks', 'carrotNavi'], poll='modelV2')
  car_states = messaging.sub_sock('carState', timeout=0)
  core, adapter, driver, remote = EmergencyStop(), Adapter(), DriverInput(), Remote()
  restarted = marker.died(time.monotonic())
  if restarted:
    cloudlog.error("esa: restarted during a request")
  setting_on, next_param = params.get_bool('EmergencyStopAssist'), 0.0
  while True:
    sm.update(100)
    now = time.monotonic()
    for event in messaging.drain_sock(car_states):
      driver.add(event.carState)
    if now >= next_param:
      next_param = now + 0.5
      setting_on = params.get_bool('EmergencyStopAssist')
    observation = adapter.observe(sm, driver, now=now, setting_on=setting_on, button=remote.update(now), restarted=restarted,
                                  entering=core.state == State.entering)
    restarted = False
    decision = core.update(observation, now)
    marker.update(core.state in ACTIVE, now)
    if decision.transition:
      cloudlog.event("esa", transition=decision.transition, cancel=decision.cancel.name, blocked=decision.blocked)
    msg = messaging.new_message('emergencyStopAssist')
    msg.valid = observation.can_ok and observation.camera_ok
    fill(msg.emergencyStopAssist, observation, decision, core, button=remote.button, connected=remote.connected, rear_distance=adapter.rear.dist)
    pm.send('emergencyStopAssist', msg)


if __name__ == '__main__':
  main()
