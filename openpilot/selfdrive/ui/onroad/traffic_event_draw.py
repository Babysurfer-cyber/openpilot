"""ms-xy TrafficEventDrawer (carrot.cc) and traffic_event_hud_draw.h: the forward traffic event (돌발정보) box.

The nearest verified accident, construction, event, closure or disaster on the guidance / SafeGuiding path, right of
the stock-navigation ATC box (or of the compact navigation panel during destination guidance). Independent of ATC.
update() runs on every UI frame, so the hold and the distance countdown do not depend on the HUD layer being
repainted; draw() paints the last state. Display only: reads nothing back into control.
"""
import pyray as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.carrot_hud import traffic_event_hud as te
from openpilot.system.ui.lib.text_measure import measure_text_cached

BOX_FILL = rl.Color(0, 0, 0, 120)
CIRCLE_SEGMENTS = 36


def read_input(sm, now_s: float) -> tuple[te.Input, str]:
  """The nearest event of carrotNavi.trafficEvents, as ms-xy TrafficEventDrawer reads it."""
  try:
    if not (sm.alive["carrotNavi"] and sm.valid["carrotNavi"]):
      return te.Input(), ""
    nav = sm["carrotNavi"]
    events = nav.trafficEvents
    meta = events.meta
    received_ns = int(meta.receivedMonoTimeNanos)
    received_s = received_ns / 1e9
    age = now_s - received_s
    inp = te.Input(live=bool(nav.connected),
                   fresh=bool(meta.present) and received_ns > 0 and 0.0 <= age <= te.FRESH_S,
                   valid=bool(events.valid), transient=bool(events.transient), received_s=received_s)
    items = events.events
    if len(items) > 0:
      first = items[0]
      inp.has_event = True
      inp.id, inp.category, inp.distance_m = int(first.eventId), int(first.category), int(first.distanceM)
    return inp, str(events.path or "")
  except Exception:
    return te.Input(), ""


def _v_ego(sm) -> float:
  try:
    return float(sm["carState"].vEgo) if sm.alive["carState"] and sm.valid["carState"] else 0.0
  except Exception:
    return 0.0


def _vec(point) -> rl.Vector2:
  return rl.Vector2(float(point[0]), float(point[1]))


def fan_triangles(points):
  """A fan from the first vertex, every triangle counter-clockwise on screen (raylib fills only those). The icon
  polygons are all star-shaped from their first vertex (checked in the tests)."""
  a = points[0]
  out = []
  for b, c in zip(points[1:-1], points[2:], strict=True):
    if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0:
      b, c = c, b
    out.append((a, b, c))
  return out


def _stroke_segment(p0, p1, width: float, color) -> None:
  """A stroked segment with round caps/joins (nanovg NVG_ROUND)."""
  rl.draw_line_ex(_vec(p0), _vec(p1), width, color)
  rl.draw_circle_v(_vec(p0), width / 2.0, color)
  rl.draw_circle_v(_vec(p1), width / 2.0, color)


def paint_color(category: int, paint: te.Paint) -> rl.Color:
  if paint == te.Paint.white:
    return rl.Color(255, 255, 255, 255)
  if paint == te.Paint.dark:
    return rl.Color(25, 25, 25, 255)
  c = te.color(category)
  return rl.Color(c.r, c.g, c.b, 255)


def draw_icon(painter, category: int, r: te.Rect) -> None:
  """traffic_event_hud::draw_icon: the vector icon of a 100 x 100 box scaled into r."""
  k = r.w / 100.0
  for p in te.icon(category):
    color = paint_color(category, p.paint)
    v = p.v
    if p.shape == te.Shape.polygon:
      points = [(r.x + v[i] * k, r.y + v[i + 1] * k) for i in range(0, len(v) - 1, 2)]
      if p.stroke > 0.0:
        for i, point in enumerate(points):
          _stroke_segment(point, points[(i + 1) % len(points)], p.stroke * k, color)
      else:
        for a, b, c in fan_triangles(points):
          rl.draw_triangle(_vec(a), _vec(b), _vec(c), color)
    elif p.shape == te.Shape.circle:
      center, radius = rl.Vector2(r.x + v[0] * k, r.y + v[1] * k), v[2] * k
      if p.stroke > 0.0:
        half = p.stroke * k / 2.0
        rl.draw_ring(center, radius - half, radius + half, 0.0, 360.0, CIRCLE_SEGMENTS, color)
      else:
        rl.draw_circle_v(center, radius, color)
    elif p.shape == te.Shape.round_rect:
      x, y, w, h, radius = r.x + v[0] * k, r.y + v[1] * k, v[2] * k, v[3] * k, v[4] * k
      if p.stroke > 0.0:
        painter._rbox(x, y, w, h, rl.Color(0, 0, 0, 0), radius, p.stroke * k, color)
      else:
        painter._rbox(x, y, w, h, color, radius)
    elif p.shape == te.Shape.line:
      _stroke_segment((r.x + v[0] * k, r.y + v[1] * k), (r.x + v[2] * k, r.y + v[3] * k), p.stroke * k, color)


class TrafficEventHud:
  def __init__(self):
    self._tracker = te.Tracker()
    self.display = te.Display()

  def update(self, sm, now_s: float) -> te.Display:
    inp, path = read_input(sm, now_s)
    self.display = self._tracker.update(now_s, inp, _v_ego(sm))
    # HUD state changes only (shown / switched / hidden), so the log stays small.
    change = self._tracker.change
    if change in (te.Change.shown, te.Change.switched):
      d = self.display
      cloudlog.warning(f"traffic_event_hud {change.name} id={d.id} category={d.category} distance_m={int(d.distance_m)} path={path}")
    elif change == te.Change.hidden:
      cloudlog.warning(f"traffic_event_hud hidden reason={self._tracker.reason} path={path}")
    return self.display

  def key(self):
    d = self.display
    if not d.visible:
      return None
    return d.category, te.distance_text(d.distance_m, True), te.distance_text(d.distance_m, False)

  def draw(self, painter, rect, anchor: te.Rect, korean: bool, metric: bool) -> None:
    """anchor is in ms-xy coordinates, relative to the camera view inside the border (the HUD rect)."""
    d = self.display
    if not d.visible or not te.known(d.category):
      return
    b = te.box(anchor, int(rect.width))
    if b.w <= 0:
      return
    b = te.Rect(b.x + int(rect.x), b.y + int(rect.y), b.w, b.h)
    painter._rbox(b.x, b.y, b.w, b.h, BOX_FILL, 30, 2, rl.WHITE)
    draw_icon(painter, d.category, te.icon_rect(b))

    available = float(te.text_width(b))
    label = te.name(d.category, korean)
    distance = te.distance_text(d.distance_m, metric)
    font = painter._font_display
    name_size = te.fit(te.NAME_SIZE, measure_text_cached(font, label, te.NAME_SIZE).x, available)
    distance_size = te.fit(te.DISTANCE_SIZE, measure_text_cached(font, distance, te.DISTANCE_SIZE).x, available)
    painter._text(label, te.text_x(b), te.name_y(b), name_size, paint_color(d.category, te.Paint.category),
                  align="left_center")
    painter._text(distance, te.text_x(b), te.distance_y(b), distance_size, rl.WHITE, align="left_center")
