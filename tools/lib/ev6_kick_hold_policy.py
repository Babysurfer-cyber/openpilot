"""Offline reference policy for one-shot EV6 indicator kick -> lamp hold.

This module has no CAN, Panda, Params, or vehicle controller dependencies.
Its outputs are abstract intents, not permission to send vehicle messages.
No production caller should be connected before transport/topology validation.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Request:
  generation: int
  side: int  # 1 left, 2 right
  park_test: bool = False


@dataclass(frozen=True)
class Observation:
  now: float
  valid: bool
  driver_override: bool
  left_lamp: bool
  right_lamp: bool
  parked: bool
  driving_engaged: bool
  kick_ready: bool
  kick_released: bool
  hold_ready: bool


@dataclass(frozen=True)
class Intent:
  kick: int = 0
  hold: int = 0
  status: str = "idle"
  ended: bool = False  # offline lifecycle evidence, not a transport command


class KickHoldPolicy:
  """Simulated policy: one kick intent per increasing request generation.

  The caller must supply a fresh maneuver generation, not an ATC level.
  Timing defaults are simulation parameters, not validated vehicle timings.
  """
  def __init__(self, ack_timeout=1.0, lamp_timeout=1.5, test_duration=3.0,
               session_timeout=30.0):
    for value in (ack_timeout, lamp_timeout, test_duration, session_timeout):
      if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError("simulation timeouts must be finite and positive")
    self.ack_timeout = ack_timeout
    self.lamp_timeout = lamp_timeout
    self.test_duration = test_duration
    self.session_timeout = session_timeout
    self.last_generation = -1
    self.last_time = None
    self.active = None
    self.started = 0.0
    self.last_edge = 0.0
    self.last_lamp = False
    self.seen_lamp = False
    self.holding = False

  def _stop(self, status):
    ended = self.active is not None
    self.active = None
    self.holding = False
    self.seen_lamp = False
    return Intent(status=status, ended=ended)

  def step(self, request, obs):
    new = False
    if request is not None:
      if (type(request.generation) is not int or request.generation < 0
          or type(request.side) is not int or request.side not in (1, 2)
          or type(request.park_test) is not bool):
        return self._stop("invalid_request")
      if request.generation > self.last_generation:
        self.last_generation = request.generation
        new = True

    if not math.isfinite(obs.now) or (self.last_time is not None and obs.now <= self.last_time):
      return self._stop("invalid_time")
    self.last_time = obs.now
    if request is None:
      return self._stop("released")
    if not obs.valid or obs.driver_override or (obs.left_lamp and obs.right_lamp):
      return self._stop("override_or_invalid")
    if request.park_test:
      allowed = obs.parked and not obs.driving_engaged
    else:
      allowed = not obs.parked and obs.driving_engaged
    if not allowed or not obs.hold_ready:
      return self._stop("not_ready")

    lamp = obs.left_lamp if request.side == 1 else obs.right_lamp
    opposite = obs.right_lamp if request.side == 1 else obs.left_lamp
    if opposite:
      return self._stop("opposite_lamp")

    if self.active is not None and request != self.active:
      return self._stop("request_changed")
    if self.active is None:
      if not new:
        return Intent(status="consumed")
      if lamp or not obs.kick_ready or not obs.kick_released:
        return self._stop("not_ready")
      self.active = request
      self.started = self.last_edge = obs.now
      self.last_lamp = False
      self.seen_lamp = False
      self.holding = False
      return Intent(kick=request.side, status="kick")

    elapsed = obs.now - self.started
    limit = self.test_duration if request.park_test else self.session_timeout
    if elapsed >= limit:
      return self._stop("session_timeout")
    # A late edge cannot restore continuity after the observation budget expired.
    if self.holding and obs.now - self.last_edge >= self.lamp_timeout:
      return self._stop("hold_lost")
    if lamp != self.last_lamp:
      self.last_edge = obs.now
      self.last_lamp = lamp
    self.seen_lamp = self.seen_lamp or lamp

    if not self.holding:
      if elapsed >= self.ack_timeout:
        return self._stop("no_ack")
      if self.seen_lamp and obs.kick_released:
        self.holding = True
      else:
        return Intent(status="wait_lamp_and_release")

    if not obs.kick_released or obs.now - self.last_edge >= self.lamp_timeout:
      return self._stop("hold_lost")
    return Intent(hold=request.side, status="hold")
