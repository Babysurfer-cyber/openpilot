"""Closed loop for the ESA decisions: a point car on a straight highway that obeys the *requested* command.

This replaces the vehicle in the tests: nothing here touches messaging or CAN. The road is a list of right-hand strips
over the travelled distance. Lateral positions are metres to the right of the outer line of the current lane.
"""
from dataclasses import dataclass, field, replace
import math

from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.esa.core import Decision, EmergencyStop, Observation
from openpilot.selfdrive.carrot.esa.shoulder import GRID_M, RoadGeometry, Track

DT = 0.05
LANE_W = 3.6
KPH = CV.KPH_TO_MS


@dataclass
class Car:
  x: float
  v: float = 0.0
  off: float = 1.3       # m right of the outer line


@dataclass
class World:
  """`lanes_right`: lanes right of the car at the start. `width(x)`: strip between the outer line and the road edge."""
  v: float = 100 * KPH
  lanes_right: int = 0
  width: object = 2.8                       # number or function of the position
  signals: object = None                    # function of the position -> dict(frwinfo=, toll=, tunnel=, ...)
  objects: list = field(default_factory=list)
  rear: object = None                       # function of the time -> dict(side_blocked=, rear_blocked=)
  verified: bool = True
  lead_v: float = math.inf
  t: float = 0.0
  x: float = -1100.0                        # 0 is where request() asks; the run-up ends the "nothing known yet" clearance
  offset: float = -LANE_W / 2               # car centre, m right of the current lane's right line
  changing: float = 0.0
  accel: float = 0.0

  def __post_init__(self):
    self.esa = EmergencyStop()
    self.base = Observation(setting_on=True, op_active=True, lat_active=True, long_active=True, drive=True, can_ok=True, camera_ok=True,
                            nav_valid=True, link_class=1, bsd_ok=True, corner_ok=True, radar_ok=True)
    self.history: list[Decision] = []

  def width_at(self, x: float) -> float:
    return self.width(x) if callable(self.width) else self.width

  def observation(self, **overrides) -> Observation:
    rightmost = self.lanes_right == 0
    line = -self.offset
    strip = [self.width_at(self.x + g) for g in GRID_M] if rightmost else [LANE_W + 2.8] * len(GRID_M)
    road = RoadGeometry(valid=True, right_line=(line,) * len(GRID_M), edge=tuple(line + w for w in strip), line_prob=0.95, line_std=0.05,
                        far_line_prob=0.0 if rightmost else 0.9, far_line=0.0 if rightmost else LANE_W, edge_std=0.3)
    tracks = tuple(Track(o.x - self.x, line + o.off, o.v, i) for i, o in enumerate(self.objects)) if rightmost else ()
    values = {'v_ego': self.v, 'road': road, 'line_type': 11 if rightmost else 10, 'outer_line': line, 'lane_changing': self.changing > 0,
              'tracks': tracks, 'verified_clear': self.verified}
    if self.signals:
      values.update(self.signals(self.x))
    if self.rear:
      values.update(self.rear(self.t))
    return replace(self.base, **{**values, **overrides})

  def step(self, obey: bool = True, **overrides) -> Decision:
    d = self.esa.update(self.observation(**overrides), self.t)
    assert not d.applied.requested, "real control output must stay blocked"
    assert d.blocked == d.command.requested
    self.history.append(d)
    c = d.command
    if obey:
      wanted = min(c.target_speed if math.isfinite(c.target_speed) else math.inf, self.lead_v)
      self.accel = 0.0
      if self.v > wanted:
        self.accel = -min(4.0, (self.v - wanted) / DT)
      if c.stop_hold and self.v < 0.1:
        self.v, self.accel = 0.0, 0.0
      if c.lane_change_right and self.changing <= 0 and self.lanes_right > 0:
        self.changing = LANE_W
      if self.changing > 0:
        step = 1.0 * DT
        self.changing -= step
        self.offset += step
        if self.changing <= 0:
          self.offset -= LANE_W
          self.lanes_right -= 1
      if math.isfinite(c.lateral_offset):
        self.offset += max(-1.0 * DT, min(1.0 * DT, c.lateral_offset - self.offset)) * min(1.0, self.v / 2.0)
    self.v = max(0.0, self.v + self.accel * DT)
    self.x += self.v * DT
    for o in self.objects:
      o.x += o.v * DT
    self.t += DT
    return d

  def run(self, seconds: float, until=None, **overrides) -> Decision:
    d = None
    for _ in range(round(seconds / DT)):
      d = self.step(**overrides)
      if until is not None and until(d):
        break
    return d

  def warm_up(self) -> None:
    while self.x < 0:
      self.step()

  def request(self) -> Decision:
    self.warm_up()
    self.t0 = self.t
    return self.step(button=True)

  def states(self) -> list[str]:
    names = []
    for d in self.history:
      if not names or names[-1] != d.state.name:
        names.append(d.state.name)
    return names
