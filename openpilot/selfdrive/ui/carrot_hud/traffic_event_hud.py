"""Forward traffic event (돌발정보) HUD (ms-xy traffic_event_hud.h).

The nearest verified accident, construction, event, closure, disaster or other notice on the guidance /
SafeGuiding path, in one box right of the stock-navigation ATC box. Pure logic (layout, hold, distance text,
icon geometry) so it can be tested without a renderer. Display only: never an input to ATC, cruise or control.
"""
import math
from dataclasses import dataclass, field
from enum import Enum

from openpilot.selfdrive.ui.carrot_hud import vehicle_navi_hud

# cereal CarrotNaviState.TrafficEvent.category, set by selfdrive/carrot/navi_traffic_events.py.
NONE = 0
ACCIDENT = 1
CONSTRUCTION = 2
CEREMONY = 3
CONTROL = 4
DISASTER = 5
OTHER = 6


def known(category: int) -> bool:
  return ACCIDENT <= category <= OTHER


_NAMES = {ACCIDENT: ("사고", "Accident"), CONSTRUCTION: ("공사", "Roadwork"), CEREMONY: ("행사", "Event"),
          CONTROL: ("통제", "Closure"), DISASTER: ("재난", "Disaster")}


def name(category: int, korean: bool) -> str:
  ko, en = _NAMES.get(category, ("기타", "Caution"))
  return ko if korean else en


@dataclass(frozen=True)
class Rgb:
  r: int
  g: int
  b: int


def color(category: int) -> Rgb:
  """The carrot HUD palette (red, orange, blue, yellow)."""
  if category in (ACCIDENT, CONTROL):
    return Rgb(255, 59, 59)
  if category in (CONSTRUCTION, DISASTER):
    return Rgb(255, 149, 0)
  if category == CEREMONY:
    return Rgb(0, 122, 255)
  return Rgb(218, 202, 37)


# ---- layout ----------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Rect:
  x: int
  y: int
  w: int
  h: int


GAP = 12  # from the HUD on its left, as between the route bar and the stock box
BOX_W = 270
BOX_H = vehicle_navi_hud.BOX_H  # the same height as the stock-navigation box
MIN_BOX_W = 230
PAD = 14
ICON_SIZE = 84
TEXT_GAP = 12
RIGHT_PAD = 12
NAME_SIZE = 42.0
DISTANCE_SIZE = 46.0
MIN_TEXT_SIZE = 30.0
# The current-speed number is centered at fb_w / 2 (160 px font, 283 px for three digits).
SPEED_HALF_W = 142
SPEED_CLEARANCE = 16

# The stock-navigation ATC box, whose right side is the box's home. It keeps this place whether or not the stock
# box (or the SafeGuiding bar above it) is drawn, so the event box never jumps.
STOCK_BOX = Rect(vehicle_navi_hud.BOX_X, vehicle_navi_hud.BOX_Y, vehicle_navi_hud.BOX_W, vehicle_navi_hud.BOX_H)


def box(anchor: Rect, fb_w: int) -> Rect:
  """anchor: the HUD drawn at the left this frame. The box sits right of it, top-aligned, and narrows rather than
  reach the current-speed number. Returns w == 0 when there is no room (narrow or split screens)."""
  x = anchor.x + anchor.w + GAP
  limit = int(fb_w / 2) - SPEED_HALF_W - SPEED_CLEARANCE
  w = min(BOX_W, limit - x)
  if fb_w < 1200 or w < MIN_BOX_W:
    return Rect(x, anchor.y, 0, BOX_H)
  return Rect(x, anchor.y, w, BOX_H)


def icon_rect(b: Rect) -> Rect:
  return Rect(b.x + PAD, b.y + int((b.h - ICON_SIZE) / 2), ICON_SIZE, ICON_SIZE)


def text_x(b: Rect) -> int:
  return b.x + PAD + ICON_SIZE + TEXT_GAP


def text_width(b: Rect) -> int:
  return b.x + b.w - RIGHT_PAD - text_x(b)


def name_y(b: Rect) -> int:
  return b.y + 48  # vertically centered text


def distance_y(b: Rect) -> int:
  return b.y + 102


def fit(size: float, measured: float, available: float) -> float:
  """A font size at which text measured `measured` px wide at `size` fits `available` px."""
  if not measured > 0.0 or measured <= available:
    return size
  return max(MIN_TEXT_SIZE, math.floor(size * available / measured))


def _lround(x: float) -> int:
  """C lround: half away from zero."""
  return int(math.floor(x + 0.5)) if x >= 0.0 else -int(math.floor(-x + 0.5))


def distance_text(meters: float, metric: bool) -> str:
  """"850 m" under 1 km (10 m steps), "1.5 km" from 1 km; feet / miles like the stock-navigation box."""
  m = max(0.0, meters)
  if metric:
    rounded = _lround(m / 10.0) * 10
    if rounded < 1000:
      return f"{rounded} m"
    return f"{max(1000.0, m) / 1000.0:.1f} km"
  feet = m * 3.28084
  if m < 1609.344:
    return f"{_lround(feet / 10.0) * 10} ft"
  return f"{m / 1609.344:.1f} mi"


# ---- what to show ----------------------------------------------------------------------------------------

FRESH_S = 3.0           # the navigation_status record, as for the other CarrotNavi items
HOLD_S = 2.0            # a transient invalid list keeps the last event this long
MAX_EXTRAPOLATE_S = 3.0
PASSED_MARGIN_M = 20.0  # extrapolated this far past the event: hide until the next list
JITTER_M = 30.0         # a smaller increase is a measurement correction, not a new event
REAPPEAR_M = 300        # an event hidden as passed returns only this far ahead (a second pass)


@dataclass
class Input:
  """The nearest event of this frame's carrotNavi.trafficEvents, already validated by the receiver."""
  live: bool = False       # carrotNavi alive/valid and connected to the phone
  fresh: bool = False      # trafficEvents.meta present and at most FRESH_S old
  valid: bool = False
  transient: bool = False
  has_event: bool = False
  id: int = 0
  category: int = NONE
  distance_m: int = 0
  received_s: float = 0.0  # monotonic time the record arrived


@dataclass(frozen=True)
class Display:
  visible: bool = False
  id: int = 0
  category: int = NONE
  distance_m: float = 0.0


class Change(Enum):
  none = 0
  shown = 1
  switched = 2
  hidden = 3


class Tracker:
  def __init__(self):
    self._shown = Display()
    self._base_m = 0.0
    self._base_s = 0.0
    self._last_good_s = -1.0
    self._passed = False
    self._passed_id = 0
    self._change = Change.none
    self._reason = ""

  def update(self, now_s: float, inp: Input, v_ego: float) -> Display:
    """v_ego (m/s) moves the distance between lists, as the SafeGuiding bar flows between records."""
    self._change = Change.none
    if not math.isfinite(now_s) or not inp.live:
      return self._hide("disconnect")
    if not inp.fresh:
      return self._hide("timeout")
    if inp.valid:
      if not inp.has_event or not known(inp.category):
        return self._hide("cleared")
      # Hidden as passed: a lagging list that still has it close ahead must not bring it back.
      if self._passed and inp.id == self._passed_id and inp.distance_m <= REAPPEAR_M:
        return self._hide("passed")
      self._passed = False
      same = self._shown.visible and inp.id == self._shown.id
      self._base_m = float(inp.distance_m)
      self._base_s = inp.received_s
      self._last_good_s = now_s
      return self._show(now_s, inp.id, inp.category, v_ego, same)
    if inp.transient and self._shown.visible and self._last_good_s >= 0.0 and now_s - self._last_good_s <= HOLD_S:
      return self._show(now_s, self._shown.id, self._shown.category, v_ego, True)
    return self._hide("hold_expired" if inp.transient else "invalid")

  @property
  def change(self) -> Change:
    return self._change

  @property
  def reason(self) -> str:
    return self._reason

  @property
  def display(self) -> Display:
    return self._shown

  def _show(self, now_s: float, event_id: int, category: int, v_ego: float, same: bool) -> Display:
    dt = min(max(now_s - self._base_s, 0.0), MAX_EXTRAPOLATE_S)
    speed = max(0.0, v_ego) if math.isfinite(v_ego) else 0.0
    distance = self._base_m - speed * dt
    if distance < -PASSED_MARGIN_M:
      self._passed = True
      self._passed_id = event_id
      return self._hide("passed")
    distance = max(0.0, distance)
    # Counting down: a small rise from a new list (measurement correction) keeps the shown value.
    if same and distance > self._shown.distance_m and distance - self._shown.distance_m < JITTER_M:
      distance = self._shown.distance_m
    if not self._shown.visible:
      self._change = Change.shown
    elif self._shown.id != event_id:
      self._change = Change.switched
    else:
      self._change = Change.none
    self._reason = "new_event" if self._change == Change.switched else ""
    self._shown = Display(True, event_id, category, distance)
    return self._shown

  def _hide(self, why: str) -> Display:
    if self._shown.visible:
      self._change = Change.hidden
      self._reason = why
    self._shown = Display()
    self._last_good_s = -1.0
    return self._shown


# ---- icons -----------------------------------------------------------------------------------------------

class Shape(Enum):
  """Vector icons in a 100 x 100 box."""
  polygon = 0
  circle = 1
  round_rect = 2
  line = 3


class Paint(Enum):
  category = 0
  white = 1
  dark = 2


@dataclass(frozen=True)
class Primitive:
  shape: Shape
  paint: Paint
  stroke: float  # 0: filled; > 0: stroked with this width (polygons: rounded joins)
  v: tuple[float, ...] = field(default_factory=tuple)
  # polygon: x0,y0,x1,y1,...  circle: cx,cy,r  round_rect: x,y,w,h,r  line: x0,y0,x1,y1


def _p(shape: Shape, paint: Paint, stroke: float, *v: float) -> Primitive:
  return Primitive(shape, paint, stroke, tuple(float(x) for x in v))


def exclamation(cx: float, top: float, bottom: float, paint: Paint, width: float) -> list[Primitive]:
  dot = width * 0.62
  return [_p(Shape.round_rect, paint, 0.0, cx - width / 2, top, width, bottom - top - dot * 2.6, width / 2),
          _p(Shape.circle, paint, 0.0, cx, bottom - dot, dot)]


def _cone_left(y: float) -> float:
  return 40.0 - (y - 14.0) * 18.0 / 66.0


def _cone_right(y: float) -> float:
  return 60.0 + (y - 14.0) * 18.0 / 66.0


def icon(category: int) -> list[Primitive]:
  out: list[Primitive] = []
  if category == ACCIDENT:  # warning triangle
    out.append(_p(Shape.polygon, Paint.category, 0.0, 50, 10, 92, 86, 8, 86))
    out.append(_p(Shape.polygon, Paint.category, 9.0, 50, 10, 92, 86, 8, 86))
    out += exclamation(50, 34, 80, Paint.white, 10)
  elif category == CONSTRUCTION:  # traffic cone: body, two white bands, base
    out.append(_p(Shape.round_rect, Paint.category, 0.0, 38, 9, 24, 8, 3))
    out.append(_p(Shape.polygon, Paint.category, 0.0, 40, 14, 60, 14, 78, 80, 22, 80))
    for y in (31.0, 53.0):
      out.append(_p(Shape.polygon, Paint.white, 0.0, _cone_left(y), y, _cone_right(y), y,
                    _cone_right(y + 11), y + 11, _cone_left(y + 11), y + 11))
    out.append(_p(Shape.round_rect, Paint.category, 0.0, 10, 79, 80, 11, 4))
  elif category == CEREMONY:  # flag on a pole
    out.append(_p(Shape.line, Paint.white, 6.0, 24, 12, 24, 92))
    out.append(_p(Shape.circle, Paint.white, 0.0, 24, 10, 5.5))
    out.append(_p(Shape.polygon, Paint.category, 0.0, 27, 14, 86, 14, 72, 34, 86, 54, 27, 54))
  elif category == CONTROL:  # no entry
    out.append(_p(Shape.circle, Paint.category, 0.0, 50, 50, 44))
    out.append(_p(Shape.round_rect, Paint.white, 0.0, 20, 41, 60, 18, 4))
  elif category == DISASTER:  # disaster warning diamond
    out.append(_p(Shape.polygon, Paint.category, 0.0, 50, 6, 94, 50, 50, 94, 6, 50))
    out.append(_p(Shape.polygon, Paint.category, 8.0, 50, 6, 94, 50, 50, 94, 6, 50))
    out += exclamation(50, 26, 76, Paint.white, 10)
  else:  # general caution
    out.append(_p(Shape.circle, Paint.category, 0.0, 50, 50, 44))
    out += exclamation(50, 20, 82, Paint.dark, 11)
  return out
