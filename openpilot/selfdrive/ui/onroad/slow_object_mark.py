"""Mark for a slow moving object in our lane that only the radars see (radarState.slowObject, SlowObjectAhead setting)."""
import math
from dataclasses import dataclass

import pyray as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.text_draw import draw_text_ui_style

OBJECT_WIDTH_M = 1.0
OBJECT_HEIGHT_M = 1.7
CAMERA_HEIGHT_M = 1.22
MIN_WIDTH_PX = 44.0
MIN_HEIGHT_PX = 70.0
MAX_HEIGHT_PX = 420.0
AMBER = rl.Color(255, 170, 40, 255)
FILL = rl.Color(255, 170, 40, 40)
FILL_BRAKING = rl.Color(255, 59, 59, 60)  # the same red as a second lead that sets the speed
TEXT_SIZE = 40


@dataclass(frozen=True)
class SlowObjectBox:
  x: float
  y: float
  width: float
  height: float


def mark_visible(slow_object) -> bool:
  """An object that is already a lead has its lead box."""
  return bool(slow_object.status) and not slow_object.knownLead


def mark_box(project, slow_object, ground_z: float) -> SlowObjectBox | None:
  """Box around the object. project(x, y, z) maps a car-space point to the screen, or returns None."""
  half = OBJECT_WIDTH_M / 2
  y = -float(slow_object.yRel)
  corners = (project(float(slow_object.dRel), y - half, ground_z), project(float(slow_object.dRel), y + half, ground_z),
             project(float(slow_object.dRel), y, ground_z - OBJECT_HEIGHT_M))
  if any(point is None or not all(math.isfinite(float(v)) for v in point) for point in corners):
    return None
  left, right, top = corners
  width = max(float(right[0] - left[0]), MIN_WIDTH_PX)
  bottom = float(left[1] + right[1]) / 2
  height = min(max(bottom - float(top[1]), MIN_HEIGHT_PX), MAX_HEIGHT_PX)
  return SlowObjectBox(float(left[0] + right[0]) / 2 - width / 2, bottom - height, width, height)


def speed_text(v_lead: float, metric: bool) -> str:
  return f"{max(v_lead, 0.0) * (3.6 if metric else 2.2369363):.0f}"


def draw_slow_object(renderer, sm) -> None:
  if not sm.valid['radarState']:
    return
  slow_object = sm['radarState'].slowObject
  path = renderer._path.raw_points
  if not mark_visible(slow_object) or len(path) == 0:
    return
  index = min(renderer._get_path_length_idx(path[:, 0], slow_object.dRel), len(path) - 1)
  box = mark_box(renderer._map_to_screen, slow_object, float(path[index, 2]) + CAMERA_HEIGHT_M)
  if box is None:
    return
  renderer._draw_rect_fill_outline_carrot(box.x, box.y, box.width, box.height,
                                          FILL_BRAKING if slow_object.applied else FILL, AMBER, 8.0, radius=16.0)
  draw_text_ui_style(speed_text(slow_object.vLead, ui_state.is_metric), box.x + box.width / 2, box.y - TEXT_SIZE * 0.75,
                     TEXT_SIZE, AMBER, align="center", y_offset=0.0)
