"""Solid-line hold for a torque-free ATC lane change (carrot-wip's ATC_SOLID_HOLD_S, re-evaluated for this fork).

The one-frame start triggers (solid -> dashed edge, BSD/side-object release, the next lane appearing) start an ATC
change on the frame they fire. A single misread frame between solid readings (for example a yellow or unknown-color
dashed reading, which the right-side dashed admission does not cover) therefore started a change that went on
after the line read solid again.

- A torque-free ATC lane change (fork/atc left/right, owned by the navigation request) starts only after no solid
  reading has been seen on that side for ATC_SOLID_HOLD_S. Solid means the line on the ego side is solid: type 1
  (solid) or 4 (DLM inner solid) of carState.leftLaneLine/rightLaneLine (color * 10 + type), in any color.
- A start that the hold refused is armed. On the frame the hold ends, it is re-evaluated once through the normal
  start gate (target lane, BSD, side object, lamp, admission), so a real solid -> dashed transition still starts.
  A new solid reading on that side disarms it: the refused trigger came from a flicker or the line is solid again.
- Time counts in model frames. A dropped frame makes the hold longer, never shorter.

Unchanged:
- Torque toward the change keeps the existing driver-confirmed start (also across a solid line with LaneLineCheck=2).
- One-touch, the driver's lever, auto overtake/return and the LANECHANGE command are not affected.
- Cars without OEM lane-type data report 0 (dashed) and never hold.
"""
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT

# carState.*LaneLine % 10: 1 solid, 4 DLM inner solid (the line on the ego side of a double line is solid).
SOLID_LINE_TYPES = (1, 4)
ATC_SOLID_HOLD_S = 1.0
ATC_SOLID_HOLD_FRAMES = int(round(ATC_SOLID_HOLD_S / DT_MDL))


def is_solid(lane_line_raw) -> bool:
  return int(lane_line_raw) % 10 in SOLID_LINE_TYPES


class AtcSolidLineHold:
  def __init__(self):
    # No solid reading seen yet: not held.
    self.frames_since_solid = {BLINKER_LEFT: ATC_SOLID_HOLD_FRAMES, BLINKER_RIGHT: ATC_SOLID_HOLD_FRAMES}
    self.armed = BLINKER_NONE

  def update_lines(self, left_raw, right_raw):
    """Once per model frame, whatever the lane change state."""
    for direction, raw in ((BLINKER_LEFT, left_raw), (BLINKER_RIGHT, right_raw)):
      if is_solid(raw):
        self.frames_since_solid[direction] = 0
      else:
        self.frames_since_solid[direction] = min(self.frames_since_solid[direction] + 1, ATC_SOLID_HOLD_FRAMES)

  def held(self, direction) -> bool:
    return self.frames_since_solid.get(direction, ATC_SOLID_HOLD_FRAMES) < ATC_SOLID_HOLD_FRAMES

  def arm(self, direction):
    self.armed = direction

  def release(self, direction, applies) -> bool:
    """True once, on the first frame after the hold that refused a start has ended.

    applies: the request is still the same torque-free-capable ATC lane change waiting in preLaneChange.
    """
    if self.armed == BLINKER_NONE:
      return False
    if self.armed != direction or not applies or self.frames_since_solid.get(direction, 0) == 0:
      self.armed = BLINKER_NONE
      return False
    if self.held(direction):
      return False
    self.armed = BLINKER_NONE
    return True
