"""EV6 physical lane observations. This module has no output to a controller.

A count constrains a set of possibilities. Only a marked neighbor or a bounded
road margin can anchor the count. Distance alone never creates extra neighbors.
"""
from dataclasses import dataclass
import math

from openpilot.selfdrive.controls.lib.desire_lib.lane_crossing import FAR_M, MAX_FRAME_GAP_NS, NEAR_M, LaneChangeCrossing
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import MAP_LANE_COUNT_RANGE, TRACK_WINDOW_S, lane_min_width, line_is_white
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import (
  BUS_LANE_HOLD_S, LANE_AVERAGE_S, LANE_LINE_MIN_PROB, line_is_blue, line_is_dashed, line_is_lane1_boundary,
)

# fill_model_msg uses the same X_IDXS for all six polylines (0, 12, 18.75, 31.69 m).
STATIONS = (0, 8, 10, 13)
STABLE_NS = int(LANE_AVERAGE_S * 1e9)
LOG_INTERVAL_NS = 1_000_000_000


@dataclass(frozen=True, slots=True)
class Side:
  source: str = "unknown"
  width: float = 0.0
  margin: float = 0.0
  neighbor: bool = False
  dashed: bool = False
  widening: bool = False
  narrowing: bool = False

  @property
  def outermost(self) -> bool | None:
    return True if self.source == "edge" else False if self.neighbor else None

  def fits(self, count: int, minimum: float) -> bool:
    if self.source == "edge":
      return count == 0
    if self.source == "one":
      return count == 1
    if self.neighbor and count < 1:
      return False
    # Reject an impossible map layout even when the far edge is uncertain.
    required = count * minimum
    if self.neighbor:
      required += self.width - minimum
    return self.margin >= required


@dataclass(frozen=True, slots=True)
class Estimate:
  total: int = 0
  physical: int = 0
  possible: tuple[int, ...] = ()
  left: Side = Side()
  right: Side = Side()
  reason: str = ""
  layout_changing: bool = False
  crossing: int = 0
  tracked: int = 0
  age_s: float | None = None

  @property
  def outermost(self) -> tuple[bool | None, bool | None]:
    if self.layout_changing or self.reason not in ("", "confirming", "no-count", "weak-side", "ambiguous"):
      return None, None
    return self.left.outermost, self.right.outermost

  @property
  def confidence(self) -> str:
    if self.physical:
      return "confirmed"
    return "estimated" if self.possible else "unknown"


def _observe_side(inner, outer, edge, sign, raw, prob, std, minimum):
  gaps = tuple(sign * (e - y) for e, y in zip(edge, inner, strict=True))
  widths = tuple(sign * (o - y) for o, y in zip(outer, inner, strict=True))
  # Compare parallel profiles, including the near field. Reject a taper of
  # half a lane even if the average would make the extra space look drivable.
  marked = prob > LANE_LINE_MIN_PROB
  changes = [gaps[-1] - gaps[0]]
  if marked:
    changes.append(widths[-1] - widths[0])
  widening = max(changes) >= minimum / 2
  narrowing = min(changes) <= -minimum / 2
  margin, width = min(gaps), min(widths)
  neighbor = marked and width >= minimum and margin >= minimum and min(e - w for e, w in zip(gaps, widths, strict=True)) >= -std
  source = "unknown"
  solid = line_is_lane1_boundary(raw) or (line_is_white(raw) and not line_is_dashed(raw))
  if widening or narrowing or max(gaps) - margin >= minimum / 2 or (marked and max(widths) - width >= minimum / 2):
    source = "taper"
    neighbor = False
  elif min(gaps) < -std or (marked and min(widths) <= 0.0):
    source = "conflict"
  elif solid and not marked and 0 <= margin and max(gaps) < minimum and std < minimum / 2:
    source = "edge"
  elif line_is_white(raw) and (line_is_dashed(raw) or raw % 10 == 1) and neighbor:
    # White solid paint in tunnels can separate two physical lanes. A
    # separate dashed-line test is mandatory even in the gate projection.
    remaining = max(e - w for e, w in zip(gaps, widths, strict=True))
    source = "one" if remaining + std < minimum else "neighbor"
  return Side(source, width, margin, neighbor, line_is_white(raw) and line_is_dashed(raw), widening, narrowing)


class LaneShadow:
  """One independent time line per car. A missing frame cannot refresh a number."""
  def __init__(self):
    self.time_ns = 0
    self.layout: tuple[int, int] | None = None
    self.last_known_ns = 0
    self.pending = 0
    self.anchor = 0
    self.crossing = LaneChangeCrossing()
    self.approach_ns = 0
    self.centered_ns = 0
    self.blue_until_ns = 0
    self.crossings = 0
    self.last_step = 0
    self.support_ns = 0
    self.last_support_ns = 0
    self.continuous_since_ns = 0

  def _invalidate(self):
    self.pending = self.anchor = self.centered_ns = self.last_known_ns = 0
    self.crossing.reset()

  def _motion(self, md, now, left, right, reliable):
    # Arm only after a centered observation followed by movement up to
    # a boundary. The return of a confident line on the opposite side
    # must then be observed twice. Neither a lamp nor an FSM is evidence.
    if self.crossing.direction is not None:
      # The straddle can last longer than a confidence dropout. Continue
      # only while we still see the approach, with a bounded total window.
      toward = left if self.crossing.direction == "left" else right
      if 0 < toward <= NEAR_M and max(left, right) >= FAR_M:
        self.approach_ns = now
      if now - self.approach_ns > STABLE_NS or now - self.centered_ns > TRACK_WINDOW_S * 1e9:
        self.crossing.reset()
      elif self.crossing.update(md, self.crossing.direction):
        step = -1 if self.crossing.direction == "left" else 1
        self.crossing.reset()
        self.centered_ns = 0
        self.crossings += 1
        self.last_step = step
        return step
    if reliable and min(left, right) > NEAR_M:
      self.centered_ns = now
      self.crossing.reset()
    elif (self.centered_ns and now - self.centered_ns <= STABLE_NS and self.crossing.direction is None
          and 0 < min(left, right) <= NEAR_M and max(left, right) >= FAR_M):
      self.approach_ns = now
      self.crossing.begin("left" if left < right else "right")
      self.crossing.update(md, self.crossing.direction)
    return 0

  def update(self, md, cs, *, fresh: bool) -> Estimate:
    now = int(md.timestampEof)
    previous, self.time_ns = self.time_ns, now
    total = int(cs.vehicleNaviMapLaneCount) if fresh and cs.canValid and cs.vehicleNaviMapLaneCountValid else 0
    if not MAP_LANE_COUNT_RANGE[0] <= total <= MAP_LANE_COUNT_RANGE[1]:
      total = 0
    road = int(cs.navLinkClass) if fresh and cs.canValid and cs.navDataValid else -1
    layout = total, road
    changed = self.layout is not None and self.layout != layout
    self.layout = layout
    if changed or not previous or not 0 < now - previous <= MAX_FRAME_GAP_NS:
      self._invalidate()
    if not fresh or not cs.canValid or now <= 0 or now <= previous or road < 0 or not cs.laneLineInfoValid:
      self._invalidate()
      return Estimate(total, reason="stale-input", layout_changing=changed)

    lines, edges = md.laneLines, md.roadEdges
    probs, stds = tuple(md.laneLineProbs), tuple(md.roadEdgeStds)
    if (len(lines) != 4 or len(edges) != 2 or len(probs) != 4 or len(stds) != 2
        or not all(0 <= p <= 1 for p in probs) or not all(0 < s < math.inf for s in stds)):
      self._invalidate()
      return Estimate(total, reason="invalid-confidence")
    ys = [line.y for line in lines] + [edge.y for edge in edges]
    if any(len(y) <= STATIONS[-1] for y in ys):
      self._invalidate()
      return Estimate(total, reason="short-geometry")
    points = [tuple(y[i] for i in STATIONS) for y in ys]
    if not all(math.isfinite(v) for row in points for v in row):
      self._invalidate()
      return Estimate(total, reason="invalid-geometry")

    outer_l, ego_l, ego_r, outer_r, edge_l, edge_r = points
    minimum = lane_min_width(cs)
    widths = tuple(r - l for l, r in zip(ego_l, ego_r, strict=True))
    if not ego_l[0] < 0 < ego_r[0] or min(widths) < minimum or max(widths) >= 2 * minimum or max(widths) - min(widths) >= minimum / 2:
      self._invalidate()
      return Estimate(total, reason="ego-geometry", layout_changing=True)

    reliable = min(probs[1:3]) > LANE_LINE_MIN_PROB
    raw_l, raw_r = cs.leftLaneLine, cs.rightLaneLine
    if line_is_blue(raw_l) or line_is_blue(raw_r):
      self.blue_until_ns = now + int(BUS_LANE_HOLD_S * 1e9)
    left = _observe_side(ego_l, outer_l, edge_l, -1, raw_l, probs[0], stds[0], minimum)
    right = _observe_side(ego_r, outer_r, edge_r, 1, raw_r, probs[3], stds[1], minimum)
    sources = (left.source, right.source)
    unstable = changed or "taper" in sources or road in (2, 3)
    step = 0
    choices: tuple[int, ...] = ()
    reason = ""
    if unstable or not total or "conflict" in sources or now < self.blue_until_ns:
      self._invalidate()
      if unstable:
        reason = "layout"
      elif "conflict" in sources or now < self.blue_until_ns:
        reason = "conflict" if "conflict" in sources else "bus-boundary"
      else:
        reason = "no-count" if reliable and min(-ego_l[0], ego_r[0]) > NEAR_M else "weak-ego"
    else:
      if math.isfinite(cs.vEgo) and cs.vEgo > 0 and not cs.standstill:
        step = self._motion(md, now, -ego_l[0], ego_r[0], reliable)
      else:
        self.centered_ns = 0
        self.crossing.reset()
      if self.last_known_ns and now - self.last_known_ns > STABLE_NS:
        self.anchor = 0
      if step and self.anchor:
        self.anchor += step
        if not 1 <= self.anchor <= total:
          self.anchor = 0
          reason = "crossing-out-of-range"
      if not reliable or min(-ego_l[0], ego_r[0]) <= NEAR_M or self.crossing.direction is not None:
        reason = "crossing" if self.crossing.direction or step else "weak-ego"
      elif not reason:
        choices = tuple(i for i in range(1, total + 1) if left.fits(i - 1, minimum) and right.fits(total - i, minimum))
        if not choices or self.anchor and self.anchor not in choices:
          reason = "map-conflict" if not choices else "history-conflict"
          self.anchor = 0
          choices = ()
        elif "unknown" in sources or max(stds) >= max(widths):
          reason = "weak-side"
        elif len(choices) != 1 or (total > 3 and not any(s in ("edge", "one") for s in sources)):
          reason = "ambiguous"

    candidate = choices[0] if not reason else 0
    # A short confidence dip is unknown immediately. Resume counting only
    # matching observations, with no time credit for missing evidence.
    if not candidate:
      if reason not in ("weak-side", "ambiguous") or self.pending not in choices:
        self.pending = 0
    elif candidate != self.pending or now - self.last_support_ns > STABLE_NS:
      self.pending, self.support_ns = candidate, 0
    elif self.last_support_ns == previous:
      self.support_ns = min(STABLE_NS, self.support_ns + now - previous)
    if candidate:
      # After an interruption require a continuous observation window before
      # reusing accumulated evidence. Never publish through the interruption.
      if self.last_support_ns != previous:
        self.continuous_since_ns = now
      self.last_support_ns = now
    physical = 0
    if candidate and self.support_ns >= STABLE_NS and now - self.continuous_since_ns >= MAX_FRAME_GAP_NS:
      physical = self.anchor = candidate
      self.last_known_ns = now
    elif candidate:
      reason = "confirming"
    age = (now - self.last_known_ns) * 1e-9 if self.last_known_ns else None
    # Side geometry at low ego confidence is diagnostic only.
    return Estimate(total, physical, choices, left, right, reason, unstable or reason == "map-conflict", step, self.anchor, age)


def projected_gate(estimate: Estimate, helper, nav_fresh: bool) -> str:
  """Diagnostic for just the lane-count stage. 'review' still requires every downstream safety check."""
  side = helper.atc_gate_dropout.side
  if not side:
    return "inactive"
  kind: str
  kind, reason = helper.atc_lane_gate
  if not nav_fresh or helper.atc_gate_dropout.holding:
    return "hold"
  if kind == "block" or (kind and reason != "ego lane unknown"):
    return kind
  lane = estimate.physical
  if not lane or estimate.total <= 1 or helper.lane_context.lanes.mismatch:
    return "hold"
  if helper.lane_context.physical_lane not in (0, lane):
    return "hold"
  if lane == (1 if side == 1 else estimate.total):
    return "block"
  target = estimate.left if side == 1 else estimate.right
  position = helper.lane_context.lane
  target_seen = position.left_lane_exists if side == 1 else position.right_lane_exists
  return "review" if target_seen and target.dashed and target.source in ("one", "neighbor") else "hold"


class LaneShadowObserver:
  """EV6 only. Compare after publication. No writes to the helper, messages or parameters."""
  def __init__(self):
    self.tracker: LaneShadow = LaneShadow()
    self.last_event_ns = 0
    self.last_key: tuple = ()

  def observe(self, md, cs, nav, helper, *, fresh: bool, nav_fresh: bool, emit) -> Estimate:
    result: Estimate = self.tracker.update(md, cs, fresh=fresh)
    now = int(md.timestampEof)
    if now <= 0 or (self.last_event_ns and 0 <= now - self.last_event_ns < LOG_INTERVAL_NS):
      return result

    old = helper.lane_context.physical_lane
    gate = helper.atc_lane_gate
    projected = projected_gate(result, helper, nav_fresh)
    source = "stale" if not nav_fresh else "stock" if nav.vehicleNaviAtcActive else "carrot" if nav.atcType not in ("", "none") else "idle"
    request = nav.atcType if nav_fresh else ""
    left, right = result.left, result.right
    key = (old, result.physical, result.total, result.possible, result.reason, left.source, right.source,
           self.tracker.crossings, result.tracked, source, request, gate, helper.atc_gate_dropout.side,
           helper.atc_lane_gate_drops, helper.atc_gate_dropout.holding, projected)
    if key == self.last_key:
      return result
    self.last_key, self.last_event_ns = key, now

    def rounded(values):
      return [round(v, 2) if math.isfinite(v) else None for v in values]

    # The planned position uses a time grid. Record one x,y pair for
    # alignment, without treating it as a lane stripe on the spatial grid.
    plan = md.position
    path = rounded([plan.x[10], plan.y[10]]) if len(plan.x) > 10 and len(plan.y) > 10 else None
    # Only small scalars are retained. Do not serialize model arrays, route IDs or coordinates.
    emit("ev6LaneShadow", eof=now, old=old, physical=result.physical, total=result.total, possible=result.possible,
         remaining=[result.physical - 1, result.total - result.physical] if result.physical else None,
         outermost=result.outermost, confidence=result.confidence, reason=result.reason,
         supplement=result.physical if not old else 0, conflict=bool(old and result.physical and old != result.physical),
         age=round(result.age_s, 2) if result.age_s is not None else None, sides=[left.source, right.source],
         road=cs.navLinkClass if fresh and cs.navDataValid else None, oem=[cs.leftLaneLine, cs.rightLaneLine],
         width=rounded([left.width, right.width]), margin=rounded([left.margin, right.margin]),
         prob=rounded(md.laneLineProbs), lineStd=rounded(md.laneLineStds), edgeStd=rounded(md.roadEdgeStds),
         path=path, motion=rounded([cs.vEgo, cs.steeringAngleDeg, cs.yawRate]),
         changing=result.layout_changing, widening=[left.widening, right.widening], narrowing=[left.narrowing, right.narrowing],
         lastStep=self.tracker.last_step, crossings=self.tracker.crossings, tracked=result.tracked, nav=source, request=request,
         segment=cs.vehicleNaviSegmentLaneCount if fresh and cs.vehicleNaviSegmentLaneValid else None,
         fork=cs.vehicleNaviForkInfo if fresh else None, mode=helper.atcLaneCountGate, turnM=nav.xDistToTurn if nav_fresh else None,
         side=helper.atc_gate_dropout.side, gate=gate, projected=projected, drops=helper.atc_lane_gate_drops,
         dropout=helper.atc_gate_dropout.holding)
    return result
