"""ms-xy AnnotatedCameraWidget::drawSignalBoxes: traffic-light observation boxes on the road camera image.

Observation display only (signal assist modes 1-3); nothing here is a control input. frame_boxes() maps the
display tracks onto the drawn camera frame (pure, testable); draw_signal_boxes() paints them.
"""
import math
from dataclasses import dataclass

import pyray as rl

from openpilot.selfdrive.ui.carrot_hud.signal_display import Color, Track, source_box
from openpilot.system.ui.lib.text_draw import draw_text_ui_style

RED = (255, 75, 75)
GREEN = (60, 255, 120)
GREY = (160, 165, 170)
HELD_ALPHA = 140
LABEL_SIZE = 20


@dataclass(frozen=True)
class SignalBox:
  x0: float
  y0: float
  x1: float
  y1: float
  color: tuple[int, int, int, int]
  thickness: float
  dashed: bool
  label: str
  label_x: float
  label_y: float  # text baseline


def track_color(track: Track) -> tuple[int, int, int, int]:
  rgb = RED if track.color == Color.red else GREEN if track.color == Color.green else GREY
  return (*rgb, HELD_ALPHA if track.held else 255)


def frame_boxes(tracks, frame_w: int, frame_h: int, dst, clip) -> list[SignalBox]:
  """Map reference-space tracks onto dst, the rectangle the frame of frame_w x frame_h is drawn to.

  Boxes outside clip (the camera view) are dropped; labels stay inside its top-left margin, as in ms-xy.
  """
  if frame_w <= 0 or frame_h <= 0:
    return []
  sx, sy = dst.width / frame_w, dst.height / frame_h
  boxes = []
  for track in tracks:
    bx0, by0, bx1, by1 = source_box(track, frame_w, frame_h)
    x0, y0 = dst.x + bx0 * sx, dst.y + by0 * sy
    x1, y1 = dst.x + bx1 * sx, dst.y + by1 * sy
    if not all(math.isfinite(v) for v in (x0, y0, x1, y1)) or x1 <= x0 or y1 <= y0:
      continue
    if x1 < clip.x or y1 < clip.y or x0 > clip.x + clip.width or y0 > clip.y + clip.height:
      continue
    boxes.append(SignalBox(x0, y0, x1, y1, track_color(track), 3.0 if track.confirmed else 2.0, track.held,
                           f"S{track.id}{' ~' if track.held else ''}",
                           max(clip.x + 2.0, x0), max(clip.y + 22.0, y0 - 4.0)))
  return boxes


def dash_segments(x0: float, y0: float, x1: float, y1: float, width: float) -> list[tuple[float, float, float, float]]:
  """Qt DashLine pattern along one edge: 4 x width on, 2 x width off."""
  length = math.hypot(x1 - x0, y1 - y0)
  if length <= 0:
    return []
  dash, gap = 4 * width, 2 * width
  ux, uy = (x1 - x0) / length, (y1 - y0) / length
  segments = []
  pos = 0.0
  while pos < length:
    end = min(pos + dash, length)
    segments.append((x0 + ux * pos, y0 + uy * pos, x0 + ux * end, y0 + uy * end))
    pos = end + gap
  return segments


def draw_signal_boxes(boxes: list[SignalBox]) -> None:
  for box in boxes:
    color = rl.Color(*box.color)
    if box.dashed:
      corners = ((box.x0, box.y0), (box.x1, box.y0), (box.x1, box.y1), (box.x0, box.y1))
      for i in range(4):
        (ax, ay), (bx, by) = corners[i], corners[(i + 1) % 4]
        for sx0, sy0, sx1, sy1 in dash_segments(ax, ay, bx, by, box.thickness):
          rl.draw_line_ex(rl.Vector2(sx0, sy0), rl.Vector2(sx1, sy1), box.thickness, color)
    else:
      rl.draw_rectangle_lines_ex(rl.Rectangle(box.x0, box.y0, box.x1 - box.x0, box.y1 - box.y0), box.thickness, color)
    draw_text_ui_style(box.label, box.label_x, box.label_y, LABEL_SIZE, color, border_width=1.5, shadow_offset=0.0,
                       align="left_bottom", y_offset=0.0)
