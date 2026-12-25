"""LanelessCentering: a small pull toward the lane centre on top of the model's own curvature (0 = off, 100 = the gains below).

Ported from bin9208's Rust controlsd (ajouatom/openpilot, bin9208/carrot-rust-dev 9d83325a2, centering.rs and
centering_strength.rs). Centering and Strength follow that code step by step, so a later version can be compared line by
line; LanelessCentering at the end is ours: when it may act on this branch.

The driving models hold a line of their own, and on some roads it is not the middle of the lane. Shifting the camera
picture (CameraYawTrimDeg) does not move the SC model; this does, because it is added after the model:

* P: the pure-pursuit curvature that moves the model's path point at the lookahead L (2 s of travel, 15..50 m) onto the lane
  centre at L. Path and centre bend together in a curve, so only their offset counts, not the road's curvature.
* I: the car's own offset from the lane centre, integrated, to remove what the model pulls back.

Both work in lateral acceleration (curvature * v^2). The sum is capped at 0.15 m/s^2 at 100 % plus 0.2 per m/s^2 of the
road's own lateral acceleration. Nothing switches: every condition is a weight between 0 and 1. The push lets go slowly as
lines fade or a curve tightens, and quickly when the driver steers or a turn, a lane change or ATC begins.

It never pulls toward a line with a vehicle or another object on it: radarState.lineObjectLeft/Right
(carrot/radar_motion/line_object.py).

Model y and curvature are positive to the right.
"""
import math
from bisect import bisect_left
from dataclasses import dataclass, field

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL as DT

MIN_SPEED = 30. / 3.6
LOOKAHEAD_S = 2.
LOOKAHEAD_MIN = 15.
LOOKAHEAD_MAX = 50.
CAR_POINT = 5.
INTEGRAL_GAIN = .02            # m/s^2 of integral per metre of car offset per second, at 100 %
INTEGRAL_MAX = .08
INTEGRAL_LEAK_S = 2.
ACCEL_MAX = .15                # at 100 %; scales with the setting up to STRENGTH_MAX
STRENGTH_MAX = 2.
CURVE_CAP_GAIN = .2            # m/s^2 of cap added per m/s^2 of the road's lateral acceleration, at 100 %
CURVE_ACCEL_MAX = 3.
BEND_TAU_S = .3
# Below these nothing happens, above them the condition counts in full.
SPEED_RANGE = (28. / 3.6, 36. / 3.6)
LINE_PROB_RANGE = (.25, .6)
WIDTH_LOW_RANGE = (2.3, 2.6)
# The other way round: in full up to the first, nothing past the second.
WIDTH_HIGH_RANGE = (4.2, 4.6)
CURVATURE_RANGE = (1. / 75., 1. / 40.)
CAR_OFFSET_RANGE = (1., 1.5)
PATH_OFFSET_RANGE = (.9, 1.5)
PATH_OFFSET_CURVE = .9
CURVE_FULL = 1.5
SURE_RANGE = (.5, .7)
LINES_MIN = .3                 # together the lines must be at least this sure (1 = one clear line)
LINES_FULL = .8
WIDTH_START = 3.3              # the width the car has driven in, learnt while both lines are clear
WIDTH_TAU_S = 2.
DEADBAND = .05
FAR_RANGE = (.3, .8)           # this far off the centre the setting takes over from the learnt strength
AWAY_FADE = .2                 # car offset beyond the centre at which a push further that way is gone
LANE_JUMP = .5                 # the lane centre jumps this far in one step: the model swapped lanes
LANE_JUMP_HOLD_S = 1.
HOLD_S = 1.5                   # without a lane to follow the last push dies out with this time constant
FRAME_S = .05
ACCEL_TAU_S = .5
ACCEL_RATE_MAX = .4            # m/s^2 per second the correction may change at 100 %
RAMP_IN_S = 1.5
RAMP_OUT_S = .7
OUT_RATE = .25                 # the same limit on what is finally added, ramps included
RELEASE_TAU_S = .15            # the same two as the correction lets go
RELEASE_RATE = 1.
RATE_STRENGTH_MIN = .5         # the limits above do not get slower than at 50 %
CLEAR_ROAD_ACCEL = .6
CLEAR_ROAD_TAU_S = 1.


def _clip(value: float, low: float, high: float) -> float:
  return min(max(value, low), high)


def _rising(value: float, bounds: tuple[float, float]) -> float:
  """0 at bounds[0] and below, 1 at bounds[1] and above; 0 for NaN."""
  t = (value - bounds[0]) / (bounds[1] - bounds[0])
  return 0. if math.isnan(t) else _clip(t, 0., 1.)


def _falling(value: float, bounds: tuple[float, float]) -> float:
  """1 at bounds[0] and below, 0 at bounds[1] and above; 0 for NaN."""
  return 0. if math.isnan(value) else 1. - _rising(value, bounds)


def _sign(value: float) -> float:
  return math.copysign(1., value)


def _lookahead(speed: float) -> float:
  return _clip(speed * LOOKAHEAD_S, LOOKAHEAD_MIN, LOOKAHEAD_MAX)


def _at(xs: list[float], ys: list[float], x: float) -> float | None:
  """Linear interpolation of y at x along increasing xs; None outside the data."""
  if len(xs) < 2 or len(xs) != len(ys) or not xs[0] <= x <= xs[-1]:
    return None
  i = max(bisect_left(xs, x), 1)
  x0, x1 = xs[i - 1], xs[i]
  if not (math.isfinite(x0) and math.isfinite(x1) and x0 < x1 and x0 <= x):
    return None
  value = ys[i - 1] + (x - x0) / (x1 - x0) * (ys[i] - ys[i - 1])
  return value if math.isfinite(value) else None


@dataclass
class Road:
  """The geometry of one modelV2: ego lane lines (shared x, each y) and the model's path."""
  lane_x: list[float] = field(default_factory=list)
  left_y: list[float] = field(default_factory=list)
  right_y: list[float] = field(default_factory=list)
  left_prob: float = 0.
  right_prob: float = 0.
  path_x: list[float] = field(default_factory=list)
  path_y: list[float] = field(default_factory=list)


@dataclass(slots=True)
class _Lane:
  """Where the lane centre is, as far as the lines tell."""
  car: float        # the centre from the car (5 m ahead, less the car's own bend)
  path: float       # the centre from the model's path at the lookahead
  bend: float       # the lane's own curvature between the two
  trust: float      # 0..1: how far to believe it
  plausible: float  # 0..1: how normal the width is; a pocket opening beside the lane widens it
  both: bool        # both lines clear and a normal width


class Centering:
  def __init__(self):
    self.reset()

  def reset(self):
    self.width = WIDTH_START
    self.blend = 0.                       # 0..1: how far speed, curvature and `allowed` let the correction act
    self.integral = 0.
    self.target = 0.                      # m/s^2 asked for by the last believable lane, and the same smoothed
    self.smoothed = 0.
    self.last_car: float | None = None    # the lane centre at the car point last step, to see a lane swap
    self.hold = 0.                        # seconds left of a hold after a lane swap
    self.bend = 0.
    self.road = 0.
    self.accel = 0.                       # lateral acceleration added this step (m/s^2)
    self.clear = False                    # acting in full on a nearly straight road: what the strength is learnt from

  def update(self, road: Road, strength: float, limit: float, allowed: bool, speed: float, model_curvature: float) -> float:
    """The curvature to add to the model's this step. `strength`: 1 = the gains above. `limit`: what the push may reach, the
    driver's setting also where the learnt strength is lower."""
    if not (math.isfinite(strength) and math.isfinite(speed) and math.isfinite(model_curvature)) or speed < 0.:
      self.reset()
      return 0.
    scale = _clip(strength, 0., STRENGTH_MAX)
    reach = _clip(limit, scale, STRENGTH_MAX) if scale > 0. and math.isfinite(limit) else scale
    gate = _rising(speed, SPEED_RANGE) * _falling(abs(model_curvature), CURVATURE_RANGE) if allowed and scale > 0. else 0.
    lane = self._lane(road, speed, model_curvature) if scale > 0. else None
    if lane is not None:
      self.bend += (lane.bend - self.bend) * DT / BEND_TAU_S
      if self.last_car is not None and abs(lane.car - self.last_car) > LANE_JUMP:
        self.hold = LANE_JUMP_HOLD_S
      self.last_car = lane.car
    # The road's lateral acceleration, as far as the lane lines and the model agree on it: at a junction the model bends,
    # the lane does not.
    along = self.bend * _sign(model_curvature)
    curve = min(min(abs(model_curvature), max(along, 0.)) * speed ** 2, CURVE_ACCEL_MAX)
    cap = (ACCEL_MAX + CURVE_CAP_GAIN * curve) * reach
    held = self.hold > 0.
    self.hold = max(self.hold - DT, 0.)
    trust = lane.trust if lane is not None and not held else 0.
    # The driver steers, or a turn or a lane change begins: let go now.
    leaving = gate == 0.
    if lane is not None and trust > 0.:
      if gate > 0.:
        integral_max = INTEGRAL_MAX * scale
        self.integral = _clip(self.integral + INTEGRAL_GAIN * scale * lane.car * DT * trust, -integral_max, integral_max)
      path = _sign(lane.path) * max(abs(lane.path) - DEADBAND, 0.)
      pursuit = 2. * path * speed ** 2 / _lookahead(speed) ** 2
      gain = scale + (reach - scale) * _rising(abs(lane.car), FAR_RANGE)
      push = _clip(gain * pursuit + self.integral, -cap, cap)
      # + car: the centre is to the right; a - push would take the car further left, away from it.
      if push * lane.car < 0.:
        push *= max(1. - abs(lane.car) / AWAY_FADE, 0.)
      wider = PATH_OFFSET_CURVE * min(curve / CURVE_FULL, 1.) * _rising(min(road.left_prob, road.right_prob), SURE_RANGE)
      staying = _falling(abs(lane.path), (PATH_OFFSET_RANGE[0] + wider, PATH_OFFSET_RANGE[1] + wider))
      leaving = leaving or staying < .5
      # A lane half believed moves the target half as fast.
      self.target += (push * staying * lane.plausible - self.target) * trust * DT / FRAME_S
    if trust < LINES_MIN:
      self.target *= math.exp(-DT / HOLD_S)
    self.target = _clip(self.target, -cap, cap)
    if gate == 0.:
      self.integral *= math.exp(-DT / INTEGRAL_LEAK_S)
    self.blend += _clip(gate - self.blend, -DT / RAMP_OUT_S, DT / RAMP_IN_S)
    # The centre and the path 25-30 m ahead move a little between model frames; taken as they come the wheel would tap.
    rate = max(scale, RATE_STRENGTH_MIN) * DT
    if leaving and abs(self.target) < abs(self.smoothed):
      tau, change, out = RELEASE_TAU_S, RELEASE_RATE * rate, RELEASE_RATE * rate
    else:
      tau, change, out = ACCEL_TAU_S, ACCEL_RATE_MAX * rate, OUT_RATE * rate
    self.smoothed += _clip((self.target - self.smoothed) * DT / tau, -change, change)
    if self.blend <= 0.:
      self.smoothed = self.target = 0.
    self.accel += _clip(self.blend * self.smoothed - self.accel, -out, out)
    self.road += (model_curvature * speed ** 2 - self.road) * DT / CLEAR_ROAD_TAU_S
    self.clear = (not held and self.blend > .9 and abs(self.road) < CLEAR_ROAD_ACCEL and speed > SPEED_RANGE[1]
                  and lane is not None and lane.both and abs(lane.car) < CAR_OFFSET_RANGE[0])
    return self.accel / max(speed, MIN_SPEED) ** 2

  def _lane(self, road: Road, speed: float, model_curvature: float) -> _Lane | None:
    """The lane centre from both lines, or from the clearer one and the width driven so far as the other fades."""
    ahead = _lookahead(speed)
    half = (ahead - CAR_POINT) / 2.
    lines = [_at(road.lane_x, ys, x) for x in (CAR_POINT, CAR_POINT + half, ahead) for ys in (road.left_y, road.right_y)]
    path = _at(road.path_x, road.path_y, ahead)
    if path is None or None in lines:
      return None
    near_left, near_right, middle_left, middle_right, far_left, far_right = lines
    left, right = (_rising(prob, LINE_PROB_RANGE) if 0. <= prob <= 1. else 0. for prob in (road.left_prob, road.right_prob))
    width = near_right - near_left
    both = left > .9 and right > .9
    if both and 2.5 <= width < 4.4:
      self.width += (width - self.width) * DT / WIDTH_TAU_S
    plausible = _rising(width, WIDTH_LOW_RANGE) * _falling(width, WIDTH_HIGH_RANGE)
    if left + right <= LINES_MIN or plausible <= 0.:
      return None
    shared = min(left, right) / max(left, right)

    def centre(l: float, r: float) -> float:
      alone = l + self.width / 2. if left >= right else r - self.width / 2.
      return shared * (l + r) / 2. + (1. - shared) * alone

    # Less the bend the car's own curvature puts 5 m ahead, which is not an offset of the car.
    near = centre(near_left, near_right)
    car = near - model_curvature * CAR_POINT * CAR_POINT / 2.
    far = centre(far_left, far_right)
    return _Lane(car, far - path, (near - 2. * centre(middle_left, middle_right) + far) / half ** 2,
                 plausible * min((left + right) / LINES_FULL, 1.) * _falling(abs(car), CAR_OFFSET_RANGE),
                 plausible, both and plausible >= 1.)


# How strong centring may be on this car (LanelessCenteringAuto, LanelessCenteringLearned). What centring costs is a small
# shake: the lines and the path move a little from frame to frame and part of that reaches the wheel. The strength is as
# high as keeps that shake (0.6-2 Hz) at SHAKE_MAX, between 50 and 100 % and never above the driver's setting. Measured only
# on a clear, nearly straight road; each such minute moves it a tenth of the way.
LEARNT_DEFAULT = 80
LEARNT_MIN = 50
LEARNT_MAX = 100
SHAKE_MAX = 3.5e-3             # m/s^2 RMS
BAND_HZ = (.6, 2.)
SETTLE_S = 2.
WINDOW_S = 60.
STEP = .1
RESPONSE = (.7, 1.5)           # the car's movement per command at these rates


class _Band:
  """The part of a signal between the frequencies of BAND_HZ."""
  def __init__(self):
    self.low = [0., 0., 0.]

  def update(self, value: float, starting: bool) -> float:
    if starting:
      self.low = [value] * 3
    low, fast, slow = self.low, DT * math.tau * BAND_HZ[1], DT * math.tau * BAND_HZ[0]
    low[0] += (value - low[0]) * fast
    low[1] += (low[0] - low[1]) * fast
    low[2] += (low[1] - low[2]) * slow
    return low[1] - low[2]


class Strength:
  def __init__(self):
    self.learnt: float | None = None  # percent; None until the stored value is read
    self.read = 0                     # the stored value last read and the one last handed out to be stored
    self.saved: int | None = None
    self.bands = [_Band() for _ in range(3)]
    self.clear_s = 0.                 # seconds the road has been clear without a break
    self.window = [0.] * 4            # steps and the squares summed over them

  def apply(self, setting: int, stored: int) -> float:
    """The strength to use (1 = 100 %) for the driver's setting in percent. A stored value put there by hand or restored
    from a backup replaces the learnt one."""
    if self.learnt is None or (stored != self.read and stored != self.saved):
      self.learnt = float(_clip(stored if stored > 0 else LEARNT_DEFAULT, LEARNT_MIN, LEARNT_MAX))
      self.saved = None
      self.window = [0.] * 4
    self.read = stored
    return min(float(setting), self.learnt) * .01

  def learn(self, clear: bool, strength: float, accel: float, commanded: float, driven: float) -> int | None:
    """One step with the m/s^2 added, commanded and driven; the value to store when it should change."""
    if not (clear and strength > 0. and math.isfinite(accel) and math.isfinite(commanded) and math.isfinite(driven)):
      self.pause()
      return None
    starting = self.clear_s == 0.
    self.clear_s += DT
    values = [band.update(value, starting) for band, value in zip(self.bands, (accel, commanded, driven), strict=True)]
    values[0] /= strength
    if self.clear_s < SETTLE_S:
      return None
    self.window[0] += 1.
    for i, value in enumerate(values):
      self.window[i + 1] += value ** 2
    if self.window[0] * DT < WINDOW_S or self.learnt is None:
      return None
    steps, correction, commanded, driven = self.window
    self.window = [0.] * 4
    response = _clip(math.sqrt(driven / commanded), *RESPONSE) if commanded > 0. else 1.
    shake = math.sqrt(correction / steps) * response
    fits = _clip(100. * SHAKE_MAX / max(shake, 1e-6), LEARNT_MIN, LEARNT_MAX)
    self.learnt += (fits - self.learnt) * STEP
    rounded = math.floor(self.learnt + .5)
    if rounded == (self.read if self.saved is None else self.saved):
      return None
    self.saved = rounded
    return rounded

  def pause(self):
    """The road is not clear, or centring is not in use: keep what was measured, start the filters again."""
    self.clear_s = 0.


MODEL_MAX_AGE_S = .2
RADAR_MAX_AGE_S = .3
MIN_PUSH = .01                 # m/s^2: which side the car is being pushed to
IDLE_ATC = ("", "none", "straight")


def road_from_model(model) -> Road:
  lines, probs, path = model.laneLines, model.laneLineProbs, model.position
  if len(lines) < 3 or len(probs) < 3:
    return Road()
  return Road(list(lines[1].x), list(lines[1].y), list(lines[2].y), float(probs[1]), float(probs[2]), list(path.x), list(path.y))


def keeping_lane(model, atc_type: str) -> bool:
  """Neither the model nor the navigation is about to leave the lane."""
  if model.meta.laneChangeState != log.LaneChangeState.off:
    return False
  desire = list(model.meta.desireState)[1:5]   # turn and lane change, left and right
  if len(desire) < 4 or not all(0. <= p <= 1. for p in desire) or sum(desire) >= .2:
    return False
  return atc_type in IDLE_ATC or atc_type.endswith((" prepare", " canceled", " done"))


class LanelessCentering:
  """What controlsd adds to the model's curvature, and when it may."""
  def __init__(self, params):
    self.params = params
    self.centering = Centering()
    self.strength = Strength()
    self.road = Road()
    self.keeping = False
    self.read_settings()

  def read_settings(self):
    self.setting = max(self.params.get_int("LanelessCentering"), 0)
    self.auto = self.setting > 0 and self.params.get_int("LanelessCenteringAuto") > 0
    self.stored = self.params.get_int("LanelessCenteringLearned") if self.auto else 0

  @property
  def accel(self) -> float:
    return self.centering.accel

  def reset(self):
    self.centering.reset()
    self.strength.pause()

  def update(self, sm, CS, desired_curvature: float, curvature: float) -> float:
    """Every control frame with lateral control active. desired_curvature and curvature: commanded and driven so far."""
    if self.setting <= 0 and self.centering.accel == 0.:
      return 0.
    model = sm['modelV2']
    if (sm.frame - sm.recv_frame['modelV2']) * DT > MODEL_MAX_AGE_S:
      self.reset()
      return 0.
    if sm.updated['modelV2']:
      self.road = road_from_model(model)
      self.keeping = keeping_lane(model, str(sm['carrotMan'].atcType).strip().lower())
    strength = self.strength.apply(self.setting, self.stored) if self.auto else self.setting * .01
    allowed = (self.keeping and not CS.steeringPressed and not CS.leftBlinker and not CS.rightBlinker
               and self._side_is_free(sm))
    correction = self.centering.update(self.road, strength, self.setting * .01, allowed, CS.vEgo, model.action.desiredCurvature)
    if self.auto:
      v_sq = CS.vEgo ** 2
      learnt = self.strength.learn(self.centering.clear, strength, self.centering.accel, desired_curvature * v_sq, curvature * v_sq)
      if learnt is not None:
        self.stored = learnt
        self.params.put_int_nonblocking("LanelessCenteringLearned", learnt)
    return correction

  def _side_is_free(self, sm) -> bool:
    """Nothing on the lane line of the side the car is pushed to (or would be pushed to next), and that line is seen."""
    radar = sm['radarState']
    if (sm.frame - sm.recv_frame['radarState']) * DT > RADAR_MAX_AGE_S:
      return False
    push = self.centering.accel if abs(self.centering.accel) > MIN_PUSH else self.centering.last_car or 0.
    line = radar.lineObjectLeft if push < 0. else radar.lineObjectRight
    return line.valid and not line.status
