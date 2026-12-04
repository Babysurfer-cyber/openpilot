"""Sequence ATC lamp intents using independent driver and lamp feedback."""

from dataclasses import dataclass
from typing import Literal


Direction = Literal["left", "right"]
FIRST_LAMP_TIMEOUT_NS = 550_000_000
MAX_FEEDBACK_GAP_NS = 100_000_000


@dataclass(frozen=True)
class AtcBlinkerRequest:
  sequence: int
  direction: Direction


@dataclass(frozen=True, kw_only=True)
class BlinkerFeedback:
  output_ready: bool
  valid: bool
  driver_input: bool
  stalk_counts: tuple[int, int]
  left_lamp: bool
  right_lamp: bool
  completed_sequence: int | None = None


@dataclass(frozen=True)
class BlinkerIntent:
  kick: Direction | None = None
  hold: Direction | None = None


IDLE = BlinkerIntent()


class AtcBlinkerSequencer:
  """Use increasing positive request numbers from one producer session.

  Call on each fresh observation with the current ATC request, or None when it
  ends. A rejected or interrupted request number stays consumed. The caller
  provides output readiness and a completion report for the same request.
  Neither a queued request nor a lamp edge alone authorizes hold.
  """

  def __init__(self):
    self._last_sequence = 0
    self._last_update_ns: int | None = None
    self._request: AtcBlinkerRequest | None = None
    self._stalk_counts = (0, 0)
    self._onset_deadline_ns = 0
    self._lamp_confirmed = False

  def update(self, now_ns: int, request: AtcBlinkerRequest | None, feedback: BlinkerFeedback) -> BlinkerIntent:
    new_request = request is not None and request.sequence > self._last_sequence
    if new_request:
      self._last_sequence = request.sequence

    previous = self._last_update_ns
    if previous is not None and now_ns <= previous:
      self._request = None
      return IDLE
    self._last_update_ns = now_ns
    if previous is not None and self._request is not None and now_ns - previous > MAX_FEEDBACK_GAP_NS:
      self._request = None
      return IDLE

    if (request is None or request.direction not in ("left", "right") or
        not feedback.output_ready or not feedback.valid or feedback.driver_input):
      self._request = None
      return IDLE

    matching, opposite = ((feedback.left_lamp, feedback.right_lamp) if request.direction == "left" else
                          (feedback.right_lamp, feedback.left_lamp))

    if self._request is not None:
      if request != self._request or feedback.stalk_counts != self._stalk_counts or opposite:
        self._request = None
        return IDLE
      if not self._lamp_confirmed:
        if now_ns >= self._onset_deadline_ns or (matching and feedback.completed_sequence != request.sequence):
          self._request = None
          return IDLE
        self._lamp_confirmed = matching
      return BlinkerIntent(hold=request.direction) if self._lamp_confirmed else IDLE

    if new_request and not (matching or opposite):
      self._request = request
      self._stalk_counts = feedback.stalk_counts
      self._onset_deadline_ns = now_ns + FIRST_LAMP_TIMEOUT_NS
      self._lamp_confirmed = False
      return BlinkerIntent(kick=request.direction)
    return IDLE
