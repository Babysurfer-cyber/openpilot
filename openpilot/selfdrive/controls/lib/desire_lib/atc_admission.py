"""Admission for a torque-free right ATC lane change across a known dashed line.

Re-evaluated from carrot-wip's atc_dashed_ready (desire_helper) and atc_gap.right_front_clear for this fork:

- The existing one-frame triggers (solid -> dashed edge, BSD/side-object release, the next lane appearing) start a
  right ATC change on the frame they fire, after checking the target lane on that single frame. When the OEM
  camera reports a white/blue dashed or a DLM dashed right line, such a trigger now only arms the request. The
  change starts once the whole admission below has stayed clear for ADMISSION_CONFIRM_S without a gap. A
  flickering condition never starts it.
- The lane-line type must be a fresh OEM observation (carState.laneLineInfoValid). A stopped lane message keeps
  its last "dashed" value in the CAN parser.
- The target lane ahead must be clear in the whole right-side radar list, including targets at 5 m or closer,
  which radard leaves out of leadRight. A radar error or a stale radarState is not "clear".
- BSD (raw and its 1 s hold, whatever LaneChangeBsd says), the EV6 BSD data validity and the side-object check stay
  part of it. A BSD release alone never starts the change.

Unchanged:
- Torque toward the change keeps the existing driver-confirmed start.
- Left ATC (always torque), one-touch, overtake and the LANECHANGE command are not affected.
- Lines without a known type (raw 0 or 20, cars without OEM lane data) keep their existing admission.

Every torque-free ATC start also waits for the solid-line hold (atc_line_hold.py).
"""
import math

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SIDE_OBJECT_RELEASE_S, side_bsd_data_valid

# white dashed, white DLM inner dashed, blue dashed, blue DLM inner dashed (carState.*LaneLine = color * 10 + type)
ADMITTED_DASHED_LINES = (10, 15, 30, 35)
# The same continuous-clear time the side-object check needs before it releases a radar target.
ADMISSION_CONFIRM_S = SIDE_OBJECT_RELEASE_S
ADMISSION_CONFIRM_FRAMES = int(round(ADMISSION_CONFIRM_S / DT_MDL))
# A model frame gap longer than this breaks the continuous confirmation.
MAX_FRAME_GAP_NS = int(2.5 * DT_MDL * 1e9)
# radard's leadRight only keeps targets beyond 5 m; closer ones are only in leadsRight.
FRONT_GAP_MIN_M = 5.0
# The same prediction horizon as SideState.update_obstacles' side-object check.
FRONT_PREDICT_S = 4.0


def admission_applies(side) -> bool:
  """The OEM reports a white/blue dashed or DLM dashed line on the side the change crosses."""
  return side.lane_line_info_mod == 5 or side.lane_line_info_raw in (10, 30)


def target_front_clear(radar, *, left: bool = False) -> bool:
  """No radar target ahead in the target side's whole radar list is (or will be within FRONT_PREDICT_S) closer than
  FRONT_GAP_MIN_M.

  Symmetric for both sides (carrot-wip atc_gap.target_front_clear). The list includes targets at 5 m or closer that
  the single-lead selection (leadLeft/leadRight) leaves out. The horizon stays this fork's FRONT_PREDICT_S (4 s, the
  side-object check's); carrot-wip's 3 s is not taken over. A radar error, a non-finite value or a missing list is
  not "clear"; whether radarState is current is the caller's check (radar_state_fresh).
  """
  try:
    errors = radar.radarErrors
    if errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary:
      return False
    leads = (*radar.leadsLeft, radar.leadLeft) if left else (*radar.leadsRight, radar.leadRight)
    for lead in leads:
      if not lead.status:
        continue
      distance = lead.dRel
      if not math.isfinite(distance):
        return False
      if distance < 0:
        continue  # behind: the OEM BSD and the corner radar cover it
      relative_speed = lead.vRel
      if not math.isfinite(relative_speed):
        return False
      if distance < FRONT_GAP_MIN_M or distance + relative_speed * FRONT_PREDICT_S < FRONT_GAP_MIN_M:
        return False
    return True
  except (AttributeError, TypeError, ValueError):
    return False


def right_front_clear(radar) -> bool:
  return target_front_clear(radar, left=False)


def left_front_clear(radar) -> bool:
  return target_front_clear(radar, left=True)


def right_admission_clear(carstate, side, radar, *, car_state_fresh: bool, radar_state_fresh: bool) -> bool:
  return bool(
    car_state_fresh and carstate.canValid and carstate.laneLineInfoValid
    and side.lane_line_info_raw in ADMITTED_DASHED_LINES
    and side.lane_change_available and not side.side_object_detected
    and side.bsd_hold_counter == 0 and not carstate.rightBlindspot
    and side_bsd_data_valid(carstate, "right", car_state_fresh=car_state_fresh)
    and not carstate.steeringPressed
    and not carstate.steerFaultTemporary and not carstate.steerFaultPermanent
    and str(carstate.gearShifter) == "drive"
    and radar_state_fresh and right_front_clear(radar)
  )


class AtcRightAdmission:
  def __init__(self):
    self.count = 0
    self.last_timestamp_ns = 0
    self.armed = False

  def update(self, clear: bool, timestamp_ns: int) -> bool:
    gap = timestamp_ns - self.last_timestamp_ns
    if timestamp_ns <= 0 or self.last_timestamp_ns <= 0 or not 0 < gap <= MAX_FRAME_GAP_NS:
      self.count = 0
    self.last_timestamp_ns = timestamp_ns
    self.count = self.count + 1 if clear else 0
    return self.ready

  @property
  def ready(self) -> bool:
    return self.count >= ADMISSION_CONFIRM_FRAMES
