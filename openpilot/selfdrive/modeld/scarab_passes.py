"""When Scarab gets the GPU next to another steering model, and the history between its passes (ScarabDecel).

Used by scarabd.py, which connects it to the cameras, modelV2 and scarab_split.SplitScarab.
"""
from collections import deque
from dataclasses import dataclass, field
import time

import numpy as np

from openpilot.cereal import custom
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.parse_model_outputs import sigmoid
from openpilot.selfdrive.modeld.scarab_split import CUTS, DESIRE_STEPS, FEATURE_STEPS, FRAMES_PER_PASS, plan_slots

State = custom.ScarabDecel.State
MIN_HISTORY = 10            # passes (2 s) before the answer counts
MAX_GAP_FRAMES = 20         # 1 s without a picture: start over with an empty history

OBSERVE_FRAMES = 100        # 5 s of the steering model alone before Scarab takes a share
MAX_MODEL_MS = 36.          # its mean execution time that still leaves room for a share of about 9 ms
LATE_MS = 48.               # camera frame to modelV2; SC Model alone: mean 36, 99 % 43.5
SKIP_MS = 45.               # after this a share would run into modeld's next frame (it starts about 55 ms after this one)
WINDOW_FRAMES = 200         # 10 s
MAX_LATE = 10               # of WINDOW_FRAMES
PAUSE_S = 60.
MAX_PAUSES = 3
HOT_C, COOL_C = 88., 82.    # deviceState.maxTempC: overheating disengages above 96, SC Model alone reached 81 in winter


class Guard:
  """Decides from modeld's own timing whether Scarab may use the GPU."""

  def __init__(self):
    self.late = deque(maxlen=WINDOW_FRAMES)
    self.times = deque(maxlen=OBSERVE_FRAMES)
    self.frame_id = None
    self.pauses = 0
    self.resume_at = 0.
    self.running = self.hot = False

  @property
  def model_ms(self):
    return sum(self.times) / len(self.times) if self.times else 0.

  def update(self, now, frame_id, execution_ms, age_ms, temperature):
    """The state for this camera frame: State.running when a share may start now."""
    dropped = self.frame_id is not None and frame_id - self.frame_id != 1
    self.frame_id = frame_id
    self.late.append(dropped or age_ms > LATE_MS)
    self.times.append(execution_ms)
    self.hot = temperature > (COOL_C if self.hot else HOT_C)
    was_running, self.running = self.running, False
    if self.pauses >= MAX_PAUSES:
      return State.stopped
    if now < self.resume_at or self.hot:
      return State.paused
    if len(self.times) < OBSERVE_FRAMES:
      return State.starting
    if self.model_ms > MAX_MODEL_MS or sum(self.late) > MAX_LATE:
      if not was_running:
        return State.noRoom   # slow on its own, e.g. Chronos 1.1 with 41 ms
      self.pauses += 1
      self.resume_at = now + PAUSE_S
      self.late.clear()
      return State.stopped if self.pauses >= MAX_PAUSES else State.paused
    self.running = True
    return State.running


class DesirePulses:
  """Rising edges of the desire, as modeld feeds them to its model, collected between two passes."""

  def __init__(self):
    self.previous = np.zeros(ModelConstants.DESIRE_LEN, np.float32)
    self.pulses = np.zeros(ModelConstants.DESIRE_LEN, np.float32)

  def update(self, desire):
    current = np.zeros(ModelConstants.DESIRE_LEN, np.float32)
    if 0 < desire < ModelConstants.DESIRE_LEN:
      current[desire] = 1.
    self.pulses = np.maximum(self.pulses, current - self.previous)
    self.previous = current

  def take(self):
    pulses, self.pulses = self.pulses, np.zeros(ModelConstants.DESIRE_LEN, np.float32)
    return np.maximum(pulses, 0.)


@dataclass
class Frame:
  frame_id: int
  timestamp_eof: int
  complete: bool = False   # the picture four frames earlier is on the GPU, so a full pass is possible


@dataclass
class Result:
  frame: Frame
  output: np.ndarray
  times: list = field(default_factory=list)
  longest: float = 0.
  load_ms: float = 0.
  history: int = 0


class Passes:
  """Schedules the pieces of one pass over the camera frames and keeps the history. runner: scarab_split.SplitScarab."""

  def __init__(self, runner, clock=time.perf_counter):
    self.runner, self.clock = runner, clock
    self.times = [1.] * len(CUTS)
    self.measured = False
    self.frame = self.last = None
    self.clear()

  def clear(self):
    self.features = np.zeros((FEATURE_STEPS, ModelConstants.FEATURE_LEN), np.float32)
    self.desires = np.zeros((DESIRE_STEPS, ModelConstants.DESIRE_LEN), np.float32)
    self.history = 0

  def abort(self):
    """Give way: the pass that is under way is dropped, its picture stays unused."""
    self.frame = None

  @property
  def next_frame(self):
    """The camera frame the next pass needs, None for any."""
    return self.last.frame_id + FRAMES_PER_PASS if self.last is not None else None

  def load(self, frame_id, timestamp_eof, desire):
    """The camera frame is in runner.views; add the history that belongs to it and hand all of it to the GPU."""
    gap = frame_id - self.last.frame_id if self.last is not None else None
    if gap is None or not 0 < gap <= MAX_GAP_FRAMES:
      self.clear()
      steps = 1
    else:
      steps = max(1, round(gap / FRAMES_PER_PASS))
    complete = gap == FRAMES_PER_PASS
    if not complete:
      # The pair of pictures would not be 200 ms apart, which Scarab would read as another speed. This frame only
      # becomes the older picture of the next pass; the features of the steps without a pass repeat the last one.
      self.features = np.concatenate([self.features[steps:], np.repeat(self.features[-1:], steps, 0)])
    self.desires = np.concatenate([self.desires[steps:], np.zeros((steps, ModelConstants.DESIRE_LEN), np.float32)])
    self.desires[-1] = desire
    self.runner.views['features'][:, 0] = self.features
    self.runner.views['desire_history'][:, 0] = self.desires
    started = self.clock()
    self.runner.load()
    self.load_ms = (self.clock() - started) * 1000
    self.frame = Frame(frame_id, timestamp_eof, complete)
    self.slots, self.slot, self.longest = plan_slots(self.times), 0, 0.

  def step(self):
    """One share of GPU work. Returns the Result with the last share of a complete pass."""
    started = self.clock()
    if not self.frame.complete:
      self.runner.warp()
      self.runner.keep()
      self.last, self.frame = self.frame, None
      return None
    for piece in self.slots[self.slot]:
      before = self.clock()
      if piece == 0:
        self.runner.warp()
      self.runner.run(piece)
      elapsed = (self.clock() - before) * 1000
      self.times[piece] += (elapsed - self.times[piece]) * (.1 if self.measured else 1.)
    self.slot += 1
    if self.slot < len(self.slots):
      self.longest = max(self.longest, (self.clock() - started) * 1000)
      return None
    self.measured = True
    self.runner.keep()
    output = self.runner.output()
    self.longest = max(self.longest, (self.clock() - started) * 1000)
    self.last, self.frame = self.frame, None
    if not np.isfinite(output).all():
      self.clear()
      raise ValueError('Scarab output not finite')
    self.features = np.concatenate([self.features[1:], output[self.runner.output_slices['hidden_state']][np.newaxis]])
    self.history += 1
    return Result(self.last, output, list(self.times), self.longest, self.load_ms, self.history)


def request(output, slices, action_t, stopping_speed):
  """(acceleration, should stop, lead probability, lead distance) from the raw output, as modeld reads it."""
  plan = output[slices['plan']]
  plan = plan[:plan.size // 2].reshape(ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH)
  _, should_stop, _, _ = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0],
                                             ModelConstants.T_IDXS, action_t=action_t, vEgoStopping=stopping_speed)
  lead_prob = float(sigmoid(output[slices['lead_prob']])[0])
  return float(output[slices['action']][1]), bool(should_stop), lead_prob, float(output[slices['lead']][0])


def warm_up(runner, sleep=time.sleep):
  """First use of every piece, spread out so modeld keeps the GPU. Returns the time of each piece in ms."""
  times = []
  runner.load()
  for piece in range(len(CUTS)):
    for _ in range(2):
      started = time.perf_counter()
      if piece == 0:
        runner.warp()
      runner.run(piece)
      elapsed = (time.perf_counter() - started) * 1000
      sleep(DT_MDL)
    times.append(elapsed)
  runner.keep()
  runner.output()
  return times
