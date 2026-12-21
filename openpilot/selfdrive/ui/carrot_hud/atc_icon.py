"""ATC maneuver icon visibility (ms-xy atc_icon_visibility.h, atc_mode_background.h). Display only."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AtcLaneBlink:
  """Snapshot of the directional icon actually drawn on this UI frame."""
  direction: int = 0
  visible: bool = False


def atc_lane_blink(turn: int, blinking: bool, visible: bool) -> AtcLaneBlink:
  if not blinking or turn < 1 or turn > 4:
    return AtcLaneBlink()
  return AtcLaneBlink(1 if turn in (1, 3) else 2, visible)


def atc_icon_display_distance(ego_speed_mps: float) -> float:
  """The former display window still caps blinking based on actual ego speed (m/s)."""
  if not math.isfinite(ego_speed_mps) or ego_speed_mps < 0.0:
    return 0.0
  min_speed_mps = 30.0 / 3.6
  max_speed_mps = 100.0 / 3.6
  if ego_speed_mps <= min_speed_mps:
    return 50.0
  if ego_speed_mps >= max_speed_mps:
    return 500.0
  return 50.0 + (ego_speed_mps - min_speed_mps) * (450.0 / (max_speed_mps - min_speed_mps))


def atc_guide_icon_in_range(maneuver_distance_m: int, prepare_distance_m: float) -> bool:
  """Shared positive-distance gate. No driving command is changed."""
  return (maneuver_distance_m > 0 and math.isfinite(prepare_distance_m) and prepare_distance_m > 0.0 and
          float(maneuver_distance_m) <= prepare_distance_m)


def atc_guide_icon_blink_active(maneuver: int, distance_m: int, guide_start_m: float,
                                blink_requested: bool, canceled: bool) -> bool:
  return (1 <= maneuver <= 4 and atc_guide_icon_in_range(distance_m, guide_start_m) and
          blink_requested and not canceled)


def atc_display_icon_blink_active(maneuver: int, distance_m: int, display_start_m: float,
                                  guide_start_m: float, blink_requested: bool, canceled: bool) -> bool:
  """Keep the original blink limits even when the steady icon is visible farther away."""
  return (atc_guide_icon_in_range(distance_m, display_start_m) and
          atc_guide_icon_blink_active(maneuver, distance_m, guide_start_m, blink_requested, canceled))


def atc_maneuver_icon_visible(distance_m: int, blink_active: bool, pulse: bool) -> bool:
  return distance_m > 0 and (not blink_active or pulse)


def atc_mode_background_yellow(atc_enabled: bool) -> bool:
  """AUTO and NORM keep the ATC enabled/disabled indication independent of icon visibility, blink or decel."""
  return bool(atc_enabled)


# ms-xy DesireDrawer counts UI frames: 14 frames per period (0.7 s at 20 Hz), the first 6 on. Here it is taken from
# the clock at the same nominal 20 Hz, so the period does not depend on the paint rate. The ATC icons and the cluster
# lane blink (uiDebug.atcIconVisible) share it.
BLINKER_PULSE_FRAMES = 14
BLINKER_PULSE_ON_FRAMES = 6
BLINKER_PULSE_RATE_HZ = 20.0


def blinker_phase(now_s: float) -> int:
  """The ms-xy DesireDrawer frame counter (0..13) at the nominal 20 Hz; -1 for a clock that is not finite."""
  if not math.isfinite(now_s):
    return -1
  return int(math.floor(now_s * BLINKER_PULSE_RATE_HZ)) % BLINKER_PULSE_FRAMES


def blinker_pulse(now_s: float) -> bool:
  return 0 <= blinker_phase(now_s) < BLINKER_PULSE_ON_FRAMES
