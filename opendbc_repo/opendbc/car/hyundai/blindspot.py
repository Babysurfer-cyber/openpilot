"""Bridge the display-radar blind zone without changing the OEM BSD warning."""

from collections import deque
from dataclasses import dataclass, field

from opendbc.car.hyundai.blindspot_inputs import CORNERS, MAX_SAMPLE_AGE_NS


MAX_DISTANCE_STEP_M = 1.5


@dataclass(slots=True)
class _CornerWarning:
  origin: str | None = None
  start_ns: int = 0
  near_ns: int = 0
  near_distance: float = 0.0
  near_velocity: float | None = None
  deadline_ns: int = 0
  unresolved_deadline_ns: int = 0
  in_zone: bool = False
  may_release: bool = False
  may_handoff: bool = True

  def clear_current(self):
    self.origin = None
    self.start_ns = self.near_ns = self.deadline_ns = 0
    self.near_distance = 0.0
    self.near_velocity = None
    self.in_zone = self.may_release = False
    self.may_handoff = True


@dataclass(slots=True)
class _SideState:
  front: _CornerWarning = field(default_factory=_CornerWarning)
  rear: _CornerWarning = field(default_factory=_CornerWarning)

  @property
  def origin(self):
    if self.front.origin is not None and (self.rear.origin is None or self.front.start_ns < self.rear.start_ns):
      return self.front.origin
    return self.rear.origin

  @property
  def deadline_ns(self):
    return max(self.front.deadline_ns, self.front.unresolved_deadline_ns, self.rear.deadline_ns, self.rear.unresolved_deadline_ns)


class CornerBsdSupplement:
  def __init__(self):
    self.history = {corner: deque(maxlen=10) for corner in CORNERS}
    self.last_sample = {}
    self.velocities = dict.fromkeys(CORNERS, 0.0)
    # The numeric velocity falls back to zero for the front distance limit.
    # Track whether it was actually measured in the most recent observation.
    self.velocity_valid = dict.fromkeys(CORNERS, False)
    self.outward_steps = dict.fromkeys(CORNERS, 0)
    self.sides = {side: _SideState() for side in ("L", "R")}
    self.limits = {"LF_DETECT": 6.0, "RF_DETECT": 6.0}
    self.last_time_ns = 0

  @staticmethod
  def _front_limit(velocity):
    if velocity < -0.5:
      return 6.0 + min(1.0, (-velocity - 0.5) / 4.5) * 9.0
    if velocity > 0.5:
      return 6.0 - min(1.0, (velocity - 0.5) / 4.5) * 4.0
    return 6.0

  def _clear_motion(self, corner):
    self.history[corner].clear()
    self.velocities[corner] = 0.0
    self.velocity_valid[corner] = False
    self.outward_steps[corner] = 0

  def _update_velocity(self, corner, sample):
    history = self.history[corner]
    previous = self.last_sample.get(corner)
    if sample is None:
      self._clear_motion(corner)
      return False
    if previous is not None and sample.timestamp_ns <= previous.timestamp_ns:
      if sample.timestamp_ns != previous.timestamp_ns or sample.source != previous.source:
        # A fallback source can supply a still-usable cached distance, but
        # its earlier timestamp cannot create a new approach or departure.
        self._clear_motion(corner)
      return False
    self.last_sample[corner] = sample
    if not 0.1 < sample.distance < 20.0:
      self._clear_motion(corner)
      return True
    if previous is not None and (
      sample.source != previous.source or sample.timestamp_ns - previous.timestamp_ns > MAX_SAMPLE_AGE_NS
    ):
      self._clear_motion(corner)
    if history:
      change = sample.distance - history[-1][1]
      if abs(change) > MAX_DISTANCE_STEP_M:
        self._clear_motion(corner)
      elif change > 0.0:
        self.outward_steps[corner] = min(self.outward_steps[corner] + 1, 2)
      elif change < 0.0:
        self.outward_steps[corner] = 0
    history.append((sample.timestamp_ns, sample.distance))
    # Preserve the old roughly 0.1 s motion window, using real observations
    # instead of repeated 100 Hz reads of a slower CAN message.
    while len(history) > 2 and sample.timestamp_ns - history[0][0] > 100_000_000:
      history.popleft()
    elapsed = (history[-1][0] - history[0][0]) * 1e-9
    self.velocity_valid[corner] = elapsed >= 0.04
    self.velocities[corner] = (history[-1][1] - history[0][1]) / elapsed if self.velocity_valid[corner] else 0.0
    return True

  @staticmethod
  def _loss_deadline(warning, loss_ns):
    if warning.near_velocity is None:
      return warning.deadline_ns
    hold_s = 6.0 / max(abs(warning.near_velocity), 0.5)
    if warning.origin == "rear":
      hold_s = max(3.0, min(6.0, hold_s))
    return loss_ns + int(hold_s * 1e9)

  def _update_warning(self, warning, corner, kind, now_ns, sample, fresh, near):
    if near:
      if not fresh:
        return False
      timestamp = sample.timestamp_ns
      sample_expiry = warning.near_ns + MAX_SAMPLE_AGE_NS
      if warning.in_zone and timestamp > sample_expiry:
        # The entire gap may have passed between two update calls. Apply its
        # elapsed loss hold before deciding whether this is a new warning.
        warning.in_zone = False
        warning.deadline_ns = self._loss_deadline(warning, sample_expiry)
      if not warning.in_zone and timestamp >= warning.deadline_ns:
        warning.clear_current()
      if warning.origin is not None and abs(sample.distance - warning.near_distance) > MAX_DISTANCE_STEP_M:
        # Both returns can be near despite a discontinuity. Keep the prior
        # hold independently so even a valid departure of the latest target
        # cannot clear it.
        prior_deadline = self._loss_deadline(warning, timestamp) if warning.in_zone else warning.deadline_ns
        warning.unresolved_deadline_ns = max(warning.unresolved_deadline_ns, prior_deadline)
        warning.clear_current()
        warning.may_handoff = False
      new_warning = warning.origin is None
      if new_warning:
        warning.origin = kind
        warning.start_ns = timestamp
      if not warning.in_zone:
        self.outward_steps[corner] = 0
      warning.in_zone = warning.may_release = True
      warning.near_ns = timestamp
      warning.near_distance = sample.distance
      # Update even when the measured speed falls to zero. If continuity was
      # lost, the new observation must also replace the previous estimate.
      velocity = self.velocities[corner]
      warning.near_velocity = velocity if self.velocity_valid[corner] else None
      warning.deadline_ns = timestamp + int(4.5 / max(abs(velocity), 1.0) * 1e9)
      return new_warning

    if warning.origin is None:
      return False
    if warning.in_zone:
      warning.in_zone = False
      # Start the loss hold once, at the first observed loss or the prior
      # sample's expiry. A late scheduler wakeup cannot move it forward.
      loss_ns = min(now_ns, warning.near_ns + MAX_SAMPLE_AGE_NS)
      if fresh:
        loss_ns = min(loss_ns, sample.timestamp_ns)
      warning.deadline_ns = self._loss_deadline(warning, loss_ns)

    if not self.history[corner] or (fresh and len(self.history[corner]) < 2):
      warning.may_release = False
    # A single farther return, including a plausible-size jump to a different
    # target, is insufficient evidence that the near return moved away.
    departure = (warning.may_release and fresh and self.velocity_valid[corner]
                 and self.outward_steps[corner] >= 2 and self.velocities[corner] > 0.5)
    if now_ns >= warning.deadline_ns or (departure and (kind == "front" or warning.origin != "front")):
      warning.clear_current()
    return False

  @staticmethod
  def _handoff(warning, other, other_sample):
    # Sensor loss or overlapping near returns do not establish a handoff.
    if (not warning.may_handoff or other.origin is None or other.in_zone
        or other.near_velocity is None or other.near_velocity >= 0.0
        or other_sample is None or other_sample.timestamp_ns <= other.near_ns):
      return

    empty = other.may_handoff and other_sample.distance <= 0.1
    # During an ego pass, the front display can switch immediately to a far
    # vehicle as the close return moves to the rear. A fresh rear episode can
    # inherit the front-entry release policy once prior independent holds have
    # expired, including when the earlier returns overlapped.
    front_replaced = (warning.origin == "rear" and other.origin == "front" and not other.may_release
                      and max(warning.unresolved_deadline_ns, other.unresolved_deadline_ns) <= warning.near_ns
                      and 0 < warning.near_ns - other.near_ns <= MAX_SAMPLE_AGE_NS
                      and other.near_distance + warning.near_distance <= MAX_DISTANCE_STEP_M
                      and other_sample.distance - other.near_distance > MAX_DISTANCE_STEP_M)
    if not (empty or front_replaced):
      return
    warning.origin = other.origin
    warning.start_ns = other.start_ns
    warning.may_handoff = False
    if empty:
      other.clear_current()
    else:
      # The distant replacement does not prove the identity of the rear
      # return or justify shortening the older warning's existing deadline.
      other.may_handoff = False

  def update(self, now_ns, samples):
    if now_ns < self.last_time_ns:
      self.__init__()
    self.last_time_ns = now_ns
    samples = {corner: sample for corner, sample in samples.items()
               if sample.timestamp_ns > 0 and 0 <= now_ns - sample.timestamp_ns <= MAX_SAMPLE_AGE_NS}
    fresh = {corner: self._update_velocity(corner, samples.get(corner)) for corner in CORNERS}
    warnings = {}
    for side, front, rear in (("L", "LF", "LR"), ("R", "RF", "RR")):
      state = self.sides[side]
      front_limit = self._front_limit(self.velocities[front])
      self.limits[f"{front}_DETECT"] = front_limit
      front_sample, rear_sample = samples.get(front), samples.get(rear)
      seen_front = front_sample is not None and 0.1 < front_sample.distance < front_limit
      seen_rear = rear_sample is not None and 0.1 < rear_sample.distance < 5.0
      new_front = self._update_warning(state.front, front, "front", now_ns, front_sample, fresh[front], seen_front)
      new_rear = self._update_warning(state.rear, rear, "rear", now_ns, rear_sample, fresh[rear], seen_rear)

      if seen_front and seen_rear:
        state.front.may_handoff = state.rear.may_handoff = False
      elif new_front:
        self._handoff(state.front, state.rear, rear_sample)
      elif new_rear:
        self._handoff(state.rear, state.front, front_sample)

      warnings[side] = seen_front or seen_rear or now_ns < state.deadline_ns
    return warnings
