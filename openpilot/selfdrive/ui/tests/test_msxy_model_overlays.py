"""ms-xy model overlay rules in the raylib renderer: lead box, path colours and widths, radar points, path end."""
import ast
from pathlib import Path

import pytest

from openpilot.selfdrive.ui.onroad import model_renderer as mr
from openpilot.selfdrive.ui.onroad.model_renderer import MSXY


def rgba(color):
  return (color.r, color.g, color.b, color.a)


@pytest.mark.parametrize("radar, track_id, expected", [
  (True, -1, MSXY.GREY),    # corner radar cut-in
  (True, 0, MSXY.RED),      # SCC
  (False, 0, MSXY.RED),
  (True, 7, MSXY.ORANGE),   # front radar track
  (False, -1, MSXY.BLUE),   # vision only
])
def test_lead_box_stroke(radar, track_id, expected):
  assert rgba(mr.lead_box_stroke(radar, track_id)) == rgba(expected)


@pytest.mark.parametrize("long_active, lead, accel, expected", [
  (False, True, -2.0, 9), (True, False, -2.0, 3), (True, True, -0.5, 0), (True, True, -0.49, 2), (True, True, 1.0, 2),
])
def test_auto_path_color(long_active, lead, accel, expected):
  assert mr.auto_path_color(long_active, lead, accel) == expected


@pytest.mark.parametrize("source, expected", [
  (0, False), (1, False), (2, True), (3, True), (4, False),
  ("corner180", True), ("corner235", True), ("corner430", False), (None, False),
])
def test_corner_radar_source_counts_180_and_235_only(source, expected):
  assert mr.corner_radar_source(source) is expected


def test_corner_radar_source_values_match_cereal():
  from openpilot.cereal import car
  sources = car.RadarData.RadarPoint.RadarSource
  assert mr.CORNER_RADAR_SOURCES == (int(sources.corner235), int(sources.corner180))
  assert mr.corner_radar_source(sources.corner430) is False


@pytest.mark.parametrize("corner, radar, prob, v_sum, expected", [
  (True, False, 0.5, -3.0, MSXY.CORNER),
  (False, False, 0.01, 5.0, MSXY.BLUE),
  (False, True, 0.01, -5.0, MSXY.GREEN),
  (False, True, 0.5, 5.0, MSXY.ORANGE),
  (False, True, 0.5, -5.0, MSXY.RED),
])
def test_radar_point_color(corner, radar, prob, v_sum, expected):
  assert rgba(mr.radar_point_color(corner, radar, prob, v_sum)) == rgba(expected)


@pytest.mark.parametrize("x, y, w, h, expected", [
  (100.0, 50.0, 2100.0, 1020.0, (350.0, 200.0)),
  (3000.0, 2000.0, 2100.0, 1020.0, (1750.0, 940.0)),
  (1000.0, 500.0, 2100.0, 1020.0, (1000.0, 500.0)),
  (1000.0, 500.0, 500.0, 200.0, (350.0, 200.0)),   # narrow view: never inverted
])
def test_clamp_path_end(x, y, w, h, expected):
  assert mr.clamp_path_end(x, y, w, h) == expected


def test_path_palette_and_widths():
  assert len(mr.PATH_COLORS) == 10
  assert all(color.a == 90 for color in mr.PATH_COLORS)
  assert rgba(mr.PATH_COLORS[0])[:3] == rgba(MSXY.RED)[:3]
  assert rgba(mr.PATH_COLORS[3])[:3] == rgba(MSXY.GREEN)[:3]
  assert (mr.SHOW_PATH_WIDTH, mr.LANE_LINE_WIDTH, mr.ROAD_EDGE_WIDTH) == (1.05, 0.06, 0.08)
  assert rgba(MSXY.BSD) == (255, 59, 59, 120)


def test_path_end_draws_no_following_distance_marker():
  """ms-xy disabled the t_follow distance marker; the raylib renderer must not draw or compute it."""
  source = (Path(mr.__file__)).read_text(encoding="utf-8")
  tree = ast.parse(source)
  names = {node.name for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
  assert "_draw_tf_marker_carrot" not in names
  assert "_carrot_tf_distance" not in source
