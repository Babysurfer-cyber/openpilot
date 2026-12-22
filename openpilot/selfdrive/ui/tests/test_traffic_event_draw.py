"""ms-xy TrafficEventDrawer / traffic_event_hud_draw.h port (selfdrive/ui/onroad/traffic_event_draw.py)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.carrot_hud import traffic_event_hud as te
from openpilot.selfdrive.ui.onroad import traffic_event_draw as ted


def navi(*, connected=True, present=True, received_s=10.0, valid=True, transient=False, events=((7, te.ACCIDENT, 850),),
         path="safe"):
  return SimpleNamespace(connected=connected, trafficEvents=SimpleNamespace(
    meta=SimpleNamespace(present=present, receivedMonoTimeNanos=int(received_s * 1e9)), valid=valid,
    transient=transient, path=path,
    events=[SimpleNamespace(eventId=i, category=c, distanceM=d, latitude=1.0, longitude=2.0) for i, c, d in events]))


class FakeSM:
  def __init__(self, nav=None, v_ego=0.0, car_alive=True):
    self.msgs = {"carrotNavi": nav, "carState": SimpleNamespace(vEgo=v_ego)}
    self.alive = {"carrotNavi": nav is not None, "carState": car_alive}
    self.valid = dict(self.alive)

  def __getitem__(self, key):
    return self.msgs[key]


def test_read_input_takes_the_nearest_event_of_a_fresh_list():
  inp, path = ted.read_input(FakeSM(navi(events=((7, te.ACCIDENT, 850), (9, te.CONTROL, 1500)))), 11.0)
  assert inp == te.Input(live=True, fresh=True, valid=True, transient=False, has_event=True, id=7, category=te.ACCIDENT,
                         distance_m=850, received_s=10.0)
  assert path == "safe"

  assert ted.read_input(FakeSM(navi(received_s=10.0)), 10.0 + te.FRESH_S + 0.01)[0].fresh is False
  assert ted.read_input(FakeSM(navi(received_s=10.0)), 9.99)[0].fresh is False
  assert ted.read_input(FakeSM(navi(present=False)), 11.0)[0].fresh is False
  assert ted.read_input(FakeSM(navi(events=())), 11.0)[0].has_event is False
  assert ted.read_input(FakeSM(None), 11.0) == (te.Input(), "")

  class BrokenSM(FakeSM):
    def __getitem__(self, key):
      raise RuntimeError(key)

  assert ted.read_input(BrokenSM(navi()), 11.0) == (te.Input(), "")


def test_update_tracks_the_event_and_logs_only_changes(monkeypatch):
  logs = []
  monkeypatch.setattr(ted, "cloudlog", SimpleNamespace(warning=logs.append))
  hud = ted.TrafficEventHud()

  shown = hud.update(FakeSM(navi(), v_ego=10.0), 11.0)
  # Moves with vEgo between lists, as ms-xy.
  assert shown == te.Display(True, 7, te.ACCIDENT, 840.0)
  hud.update(FakeSM(navi(), v_ego=10.0), 11.5)
  assert hud.display.distance_m == pytest.approx(835.0)
  hud.update(FakeSM(navi(events=((9, te.CONTROL, 400),)), v_ego=0.0), 11.6)
  hud.update(FakeSM(navi(connected=False)), 11.7)
  hud.update(FakeSM(navi(connected=False)), 11.8)
  assert logs == ["traffic_event_hud shown id=7 category=1 distance_m=840 path=safe",
                  "traffic_event_hud switched id=9 category=4 distance_m=400 path=safe",
                  "traffic_event_hud hidden reason=disconnect path=safe"]
  # The log names the event only: never its position.
  assert not any("lat" in line or "lon" in line for line in logs)

  # carState not alive: no extrapolation.
  assert ted.TrafficEventHud().update(FakeSM(navi(), v_ego=10.0, car_alive=False), 11.0).distance_m == 850.0


def test_key_follows_the_drawn_text():
  hud = ted.TrafficEventHud()
  assert hud.key() is None
  hud.display = te.Display(True, 7, te.ACCIDENT, 851.0)
  key = hud.key()
  hud.display = te.Display(True, 7, te.ACCIDENT, 849.0)
  assert hud.key() == key  # both "850 m"
  hud.display = te.Display(True, 7, te.ACCIDENT, 843.0)
  assert hud.key() != key
  hud.display = te.Display(True, 8, te.CONTROL, 849.0)
  assert hud.key() != key


# ---- paint ------------------------------------------------------------------------------------------------------------

def rgba(color):
  return tuple(color) if isinstance(color, tuple) else (color.r, color.g, color.b, color.a)


def pt(x, y):
  return round(x, 2), round(y, 2)


class Painter:
  _font_display = "font"

  def __init__(self):
    self.calls = []

  def _rbox(self, x, y, w, h, color, radius, stroke=0, stroke_color=None):
    self.calls.append(("rbox", x, y, w, h, rgba(color), radius, stroke))

  def _text(self, text, x, y, size, color, border=3.0, align="center_bottom"):
    self.calls.append(("text", text, x, y, size, rgba(color), align))


@pytest.fixture
def raylib_calls(monkeypatch):
  calls = []
  # raylib vectors hold float32: points are compared at 0.01 px.
  monkeypatch.setattr(ted.rl, "draw_triangle", lambda a, b, c, col: calls.append(
    ("triangle", pt(a.x, a.y), pt(b.x, b.y), pt(c.x, c.y), rgba(col))))
  monkeypatch.setattr(ted.rl, "draw_line_ex", lambda a, b, w, col: calls.append(
    ("line", pt(a.x, a.y), pt(b.x, b.y), w, rgba(col))))
  monkeypatch.setattr(ted.rl, "draw_circle_v", lambda c, r, col: calls.append(("circle", pt(c.x, c.y), r, rgba(col))))
  monkeypatch.setattr(ted.rl, "draw_ring", lambda c, r0, r1, a0, a1, seg, col: calls.append(
    ("ring", pt(c.x, c.y), r0, r1, rgba(col))))
  # 20 px per character at the base size: "사고" fits, longer labels shrink.
  monkeypatch.setattr(ted, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=len(text) * 20 * size / 42.0))
  return calls


def view(x=0, y=0, width=2100):
  return SimpleNamespace(x=x, y=y, width=width, height=1080)


def test_box_right_of_the_stock_navigation_box_with_the_rect_offset(raylib_calls):
  hud = ted.TrafficEventHud()
  hud.display = te.Display(True, 7, te.ACCIDENT, 850.0)
  painter = Painter()
  hud.draw(painter, view(30, 30), te.STOCK_BOX, True, True)

  bx, by = 30 + 20 + 330 + 12, 30 + te.STOCK_BOX.y
  assert painter.calls[0] == ("rbox", bx, by, 270, 150, (0, 0, 0, 120), 30, 2)
  name, distance = painter.calls[-2:]
  assert name == ("text", "사고", bx + 14 + 84 + 12, by + 48, 42.0, (255, 59, 59, 255), "left_center")
  assert distance[:4] == ("text", "850 m", bx + 110, by + 102) and distance[5:] == ((255, 255, 255, 255), "left_center")
  assert distance[4] == te.fit(46.0, len("850 m") * 20 * 46.0 / 42.0, 270 - 12 - 110)
  # The icon sits in the box: every drawn point lies inside the icon square.
  icon = te.icon_rect(te.Rect(bx, by, 270, 150))
  for call in raylib_calls:
    for point in (p for p in call[1:4] if isinstance(p, tuple) and len(p) == 2):
      assert icon.x <= point[0] <= icon.x + icon.w and icon.y <= point[1] <= icon.y + icon.h


def test_box_beside_the_compact_panel_needs_room_before_the_speed_number(raylib_calls):
  hud = ted.TrafficEventHud()
  hud.display = te.Display(True, 7, te.CONSTRUCTION, 2300.0)
  panel_anchor = te.Rect(20, 24, 640, 253)

  painter = Painter()
  hud.draw(painter, view(width=2160), panel_anchor, False, True)
  assert painter.calls[0][:5] == ("rbox", 672, 24, 250, 150)
  assert painter.calls[-2][1] == "Roadwork" and painter.calls[-2][4] < 42.0  # narrowed box: the label shrinks
  # The camera view inside the C3X border (2100 px) leaves no room, as in ms-xy.
  painter = Painter()
  hud.draw(painter, view(width=2100), panel_anchor, False, True)
  assert painter.calls == []


def test_nothing_drawn_for_a_hidden_or_unknown_event(raylib_calls):
  hud = ted.TrafficEventHud()
  painter = Painter()
  hud.draw(painter, view(), te.STOCK_BOX, True, True)
  hud.display = te.Display(True, 7, 9, 850.0)
  hud.draw(painter, view(), te.STOCK_BOX, True, True)
  assert painter.calls == [] and raylib_calls == []


def test_imperial_distance_text(raylib_calls):
  hud = ted.TrafficEventHud()
  hud.display = te.Display(True, 7, te.DISASTER, 2000.0)
  painter = Painter()
  hud.draw(painter, view(), te.STOCK_BOX, False, False)
  assert [c[1] for c in painter.calls if c[0] == "text"] == ["Disaster", "1.2 mi"]


def _area2(points) -> float:
  return sum(points[i][0] * points[(i + 1) % len(points)][1] - points[(i + 1) % len(points)][0] * points[i][1]
             for i in range(len(points)))


@pytest.mark.parametrize("category", range(te.ACCIDENT, te.OTHER + 1))
def test_icon_polygons_fill_exactly_with_counter_clockwise_fans(category):
  for primitive in te.icon(category):
    if primitive.shape != te.Shape.polygon or primitive.stroke > 0.0:
      continue
    v = primitive.v
    points = [(v[i], v[i + 1]) for i in range(0, len(v) - 1, 2)]
    triangles = ted.fan_triangles(points)
    total = 0.0
    for a, b, c in triangles:
      cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
      assert cross < 0  # counter-clockwise on screen: raylib fills it
      total += -cross
    # No overlap and no gap: the fan covers exactly the polygon (all icon polygons are star-shaped from vertex 0).
    assert total == pytest.approx(abs(_area2(points)))


def test_icon_primitives_map_to_raylib_shapes(raylib_calls):
  painter = Painter()
  r = te.Rect(100, 200, 84, 84)
  k = 0.84
  ted.draw_icon(painter, te.CONTROL, r)
  assert raylib_calls == [("circle", pt(100 + 50 * k, 200 + 50 * k), 44 * k, (255, 59, 59, 255))]
  assert painter.calls == [("rbox", 100 + 20 * k, 200 + 41 * k, 60 * k, 18 * k, (255, 255, 255, 255), 4 * k, 0)]

  raylib_calls.clear()
  ted.draw_icon(Painter(), te.ACCIDENT, r)
  # Filled triangle, then its outline with round joins (3 edges, 2 caps each), then the white exclamation dot.
  kinds = [c[0] for c in raylib_calls]
  assert kinds == ["triangle"] + ["line", "circle", "circle"] * 3 + ["circle"]
  assert raylib_calls[1][3] == pytest.approx(9 * k)

  raylib_calls.clear()
  ted.draw_icon(Painter(), te.CEREMONY, r)
  assert raylib_calls[0] == ("line", pt(100 + 24 * k, 200 + 12 * k), pt(100 + 24 * k, 200 + 92 * k), 6 * k,
                             (255, 255, 255, 255))
  assert [c[0] for c in raylib_calls] == ["line", "circle", "circle", "circle", "triangle", "triangle", "triangle"]

  raylib_calls.clear()
  ted.draw_icon(Painter(), te.OTHER, r)
  assert raylib_calls[0][3] == (218, 202, 37, 255) and raylib_calls[-1][3] == (25, 25, 25, 255)
