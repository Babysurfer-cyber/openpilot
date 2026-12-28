"""ShowRadarInfo 0 on the raylib screen: bars under the cars the radar sees."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad import model_renderer as mr
from openpilot.selfdrive.ui.onroad import radar_bar


def car(**kwargs):
  return log.RadarState.LeadData.new_message(**{"status": True, "dRel": 40.0, "yRel": 3.0, "vLeadK": 20.0,
                                                "radar": True, "radarSource": "frontRadar", **kwargs})


def lead(**kwargs):
  return log.RadarState.LeadData.new_message(**kwargs)


def test_light_is_that_of_the_modern_bar():
  assert [radar_bar.bar_light(k) for k in (0.0, 0.56, -0.56, 1.0)] == pytest.approx([1.0, 0.55, 0.55, 0.0])


@pytest.mark.parametrize("changes, expected", [
  ({}, True),
  ({"vLeadK": -20.0}, True),               # oncoming
  ({"vLeadK": 0.5}, False),                # still
  ({"dRel": 2.0}, False),
  ({"dRel": 111.0}, False),
])
def test_only_driving_cars_in_range(changes, expected):
  assert radar_bar.has_bar(car(**changes), lead()) is expected


@pytest.mark.parametrize("v_lead, expected", [
  (25.0, radar_bar.WHITE),
  (17.6, radar_bar.WHITE),
  (17.4, radar_bar.YELLOW),    # more than 9 km/h slower than us
  (-20.0, radar_bar.RED),      # oncoming
])
def test_color_follows_the_speed_against_ours(v_lead, expected):
  assert radar_bar.bar_color(v_lead, 20.0) == expected


def test_the_car_in_the_lead_box_has_no_bar():
  ahead = car(dRel=42.0, yRel=0.5)
  assert not radar_bar.has_bar(ahead, lead(status=True, dRel=40.0, yRel=0.0))
  assert radar_bar.has_bar(ahead, lead(status=False, dRel=40.0, yRel=0.0))
  assert radar_bar.has_bar(ahead, lead(status=True, dRel=50.0, yRel=0.0))


class SM(dict):
  def __init__(self, cars, valid=True):
    line = SimpleNamespace(x=[0.0, 30.0, 60.0], z=[1.2, 1.3, 1.5])
    groups = {"leadsLeft": cars, "leadsRight": [], "leadsCenter": []}
    super().__init__(radarState=SimpleNamespace(leadOne=lead(), **groups), modelV2=SimpleNamespace(laneLines=[line] * 4),
                     carState=SimpleNamespace(vEgo=20.0))
    self.valid = {"radarState": valid, "modelV2": True}


class Renderer:
  _draw_radar_info_carrot = mr.ModelRenderer._draw_radar_info_carrot

  def __init__(self, level):
    self._carrot_show_radar_info = level
    self.asked = []

  def _map_to_screen(self, x, y, z):
    self.asked.append((x, y, pytest.approx(z)))
    # The road camera's focal length times the zoom of the screen.
    return (500.0 + 2648.0 * 1.1 * y / x, 600.0) if y > -10 else None


def test_level_zero_draws_bars_on_the_road(monkeypatch):
  drawn = []
  monkeypatch.setattr(radar_bar, "draw_bar", lambda *args: drawn.append(args))
  cars = [car(), car(radarSource="corner235"), car(radarSource="corner180", yRel=-3.0, vLeadK=15.0), car(yRel=12.0)]
  renderer = Renderer(0)
  renderer._draw_radar_info_carrot(SM(cars))
  y, half = 600.0 + radar_bar.BAR_H, pytest.approx(69.18, abs=0.1)  # a car of 1.9 m at 40 m
  left, right = pytest.approx(281.5, abs=0.1), pytest.approx(718.5, abs=0.1)
  white, yellow = radar_bar.WHITE, radar_bar.YELLOW  # by speed, not by radar
  assert drawn == [(left, y, half, white), (left, y, half, white), (right, y, half, yellow)]
  assert renderer.asked[0] == (40.0, -3.0, 1.3)  # on the lane line, so on the road
  drawn.clear()
  Renderer(0)._draw_radar_info_carrot(SM(cars, valid=False))
  assert drawn == []


def test_a_bar_is_as_wide_as_the_car_on_the_screen(monkeypatch):
  halves = {}
  monkeypatch.setattr(radar_bar, "draw_bar", lambda x, y, half, ink: halves.setdefault(distance, half))
  for distance in (8.0, 20.0, 30.0, 60.0, 110.0):
    Renderer(0)._draw_radar_info_carrot(SM([car(dRel=distance)]))
  assert halves == {8.0: radar_bar.MAX_HALF, 20.0: pytest.approx(138.4, abs=0.1), 30.0: pytest.approx(92.2, abs=0.1),
                    60.0: pytest.approx(46.1, abs=0.1), 110.0: radar_bar.MIN_HALF}


@pytest.mark.parametrize("half, ink", [(30.0, radar_bar.WHITE), (296.0, radar_bar.YELLOW), (296.0, radar_bar.RED)])
def test_draw_bar_has_one_color_and_stays_in_its_place(monkeypatch, half, ink):
  boxes, inks = [], set()

  def draw(box, *colors):
    boxes.append(box)
    inks.update((color.r, color.g, color.b) for color in colors)

  monkeypatch.setattr(radar_bar.rl, "draw_rectangle_gradient_ex", draw)
  radar_bar.draw_bar(500.0, 600.0, half, ink)
  assert inks == {ink}
  assert min(x for x, *_ in boxes) == pytest.approx(500.0 - half, abs=0.01)
  assert max(x + width for x, _, width, _ in boxes) == pytest.approx(500.0 + half, abs=0.01)
  assert all(590.0 < y and y + height < 610.0 and width > 0 for _, y, width, height in boxes)
  assert len(boxes) < 40  # cheap enough for every car in every frame
