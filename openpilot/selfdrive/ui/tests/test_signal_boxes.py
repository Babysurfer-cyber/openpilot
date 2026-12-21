"""ms-xy drawSignalBoxes port: traffic-light observation boxes on the road camera image."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.carrot_hud.signal_display import Color, Track
from openpilot.selfdrive.ui.onroad import signal_boxes
from openpilot.selfdrive.ui.onroad.signal_boxes import dash_segments, frame_boxes

CLIP = SimpleNamespace(x=30.0, y=30.0, width=2100.0, height=1020.0)


def rect(x, y, w, h):
  return SimpleNamespace(x=x, y=y, width=w, height=h)


def test_reference_frame_maps_linearly_onto_the_drawn_frame():
  track = Track(id=7, box=(672., 380., 772., 430.), color=Color.red, confirmed=True)
  boxes = frame_boxes([track], 1344, 760, rect(30., 30., 2688., 1520.), CLIP)
  assert len(boxes) == 1
  b = boxes[0]
  assert (b.x0, b.y0, b.x1, b.y1) == pytest.approx((30 + 1344, 30 + 760, 30 + 1544, 30 + 860))
  assert b.color == (255, 75, 75, 255)
  assert b.thickness == 3.0 and not b.dashed
  assert b.label == "S7"


def test_c3x_frame_undoes_the_reference_crop():
  # C3X: 1928 x 1208 frames, reference = source * (1344 / 1928) + (0, -41.05)
  scale = 1344 / 1928
  oy = (760 - 1208 * scale) / 2
  track = Track(id=1, box=(0., 0., 1344., 760.), color=Color.green)
  b = frame_boxes([track], 1928, 1208, rect(0., 0., 1928., 1208.), rect(0., 0., 1928., 1208.))[0]
  assert (b.x0, b.x1) == pytest.approx((0., 1928.))
  assert (b.y0, b.y1) == pytest.approx((-oy / scale, (760 - oy) / scale))
  assert b.color == (60, 255, 120, 255)
  assert b.thickness == 2.0   # not confirmed


def test_held_tracks_are_dashed_translucent_and_marked():
  track = Track(id=12, box=(100., 100., 140., 120.), color=Color.unknown, held=True)
  b = frame_boxes([track], 1344, 760, rect(0., 0., 1344., 760.), rect(0., 0., 1344., 760.))[0]
  assert b.color == (160, 165, 170, 140)
  assert b.dashed
  assert b.label == "S12 ~"


def test_boxes_outside_the_view_are_dropped_and_labels_stay_inside():
  near_top = Track(id=2, box=(0., 0., 20., 10.))
  outside = Track(id=3, box=(1300., 700., 1340., 750.))
  boxes = frame_boxes([near_top, outside], 1344, 760, rect(0., 0., 1344., 760.), rect(0., 0., 1000., 600.))
  assert [b.label for b in boxes] == ["S2"]
  assert (boxes[0].label_x, boxes[0].label_y) == (2.0, 22.0)


def test_invalid_frame_size_draws_nothing():
  assert frame_boxes([Track(id=1, box=(0., 0., 10., 10.))], 0, 760, rect(0., 0., 10., 10.), CLIP) == []


def test_dash_pattern_is_four_on_two_off():
  segments = dash_segments(0., 0., 30., 0., 2.0)
  assert segments == [(0., 0., 8., 0.), (12., 0., 20., 0.), (24., 0., 30., 0.)]
  assert dash_segments(5., 5., 5., 5., 2.0) == []


def test_draw_uses_solid_rect_or_dashes(monkeypatch):
  calls = []
  monkeypatch.setattr(signal_boxes.rl, "draw_rectangle_lines_ex", lambda r, w, c: calls.append(("rect", w)))
  monkeypatch.setattr(signal_boxes.rl, "draw_line_ex", lambda a, b, w, c: calls.append(("dash", w)))
  monkeypatch.setattr(signal_boxes, "draw_text_ui_style", lambda text, *a, **k: calls.append(("text", text)))
  solid = Track(id=1, box=(0., 0., 30., 30.), confirmed=True, color=Color.red)
  held = Track(id=2, box=(100., 100., 130., 130.), held=True)
  boxes = frame_boxes([solid, held], 1344, 760, rect(0., 0., 1344., 760.), rect(0., 0., 1344., 760.))
  signal_boxes.draw_signal_boxes(boxes)
  assert calls[:2] == [("rect", 3.0), ("text", "S1")]
  assert all(kind == "dash" for kind, _ in calls[2:-1]) and len(calls[2:-1]) == 12
  assert calls[-1] == ("text", "S2 ~")


def _method_source(name):
  path = Path(__file__).resolve().parents[1] / "onroad/augmented_road_view.py"
  source = path.read_text(encoding="utf-8")
  cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == "AugmentedRoadView")
  return ast.get_source_segment(source, next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name))


def test_road_view_draws_boxes_only_on_the_drawn_road_frame_between_model_and_hud():
  render = _method_source("_render")
  assert render.index("'model'") < render.index("'signal_boxes'") < render.index("'hud'")
  boxes = _method_source("_draw_signal_boxes")
  assert "self.stream_type != ROAD_CAM" in boxes
  assert 'sm.valid["roadCameraState"] and sm.alive["roadCameraState"]' in boxes
  assert "camera.frameId) != int(frame.frame_id)" in boxes
  assert "self._hud_renderer.signal_display(now)" in boxes


def test_hud_signal_display_state_is_shared_and_off_outside_modes_one_to_three():
  from openpilot.selfdrive.ui.onroad.hud_renderer import HudRenderer
  hud = object.__new__(HudRenderer)
  reads = []
  hud._signal_display_reader = SimpleNamespace(read=lambda enabled, now: reads.append((enabled, now)) or "state")
  for mode, expected in ((0, None), (1, "state"), (3, "state"), (4, None)):
    hud._signal_assist_mode = mode
    assert hud.signal_display(5.0) == expected
  assert reads == [(True, 5.0), (True, 5.0)]
