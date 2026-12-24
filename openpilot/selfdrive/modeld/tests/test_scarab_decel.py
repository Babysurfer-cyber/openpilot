"""Scarab next to the steering model (ScarabDecel): when it may use the GPU, its history, its message and its build."""
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import custom
from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import scarab_passes as sp, scarabd
from openpilot.selfdrive.modeld.scarab_split import CUTS, FRAMES_PER_PASS, plan_slots

State = custom.ScarabDecel.State
SLICES = {'plan': slice(0, 990), 'action': slice(990, 994), 'lead_prob': slice(994, 997), 'lead': slice(997, 1000),
          'hidden_state': slice(1000, 1512)}


class Runner:
  output_slices = SLICES

  def __init__(self, clock=None, piece_ms=4.5):
    self.views = {'features': np.zeros((32, 1, 512), np.float32), 'desire_history': np.zeros((33, 1, 8), np.float32),
                  'traffic_convention': np.zeros((1, 2), np.float32), 'action_t': np.zeros((1, 2), np.float32),
                  'tfm': np.zeros((3, 3), np.float32), 'big_tfm': np.zeros((3, 3), np.float32),
                  'img': np.zeros(4, np.uint8), 'big_img': np.zeros(4, np.uint8)}
    self.calls, self.clock, self.piece_ms, self.loads, self.value = [], clock, piece_ms, [], 1.

  def load(self):
    self.calls.append('load')
    self.loads.append({name: value.copy() for name, value in self.views.items()})

  def warp(self):
    self.calls.append('warp')

  def keep(self):
    self.calls.append('keep')

  def run(self, piece):
    self.calls.append(piece)
    if self.clock is not None:
      self.clock.now += self.piece_ms / 1000

  def output(self):
    output = np.zeros(1512, np.float32)
    output[SLICES['hidden_state']] = self.value
    output[SLICES['action']] = [0., -1., 0., 0.]
    output[SLICES['plan'].start:SLICES['plan'].start + 495].reshape(33, 15)[:, 3] = 10.   # constant 10 m/s
    self.value += 1
    return output


class Clock:
  now = 100.

  def __call__(self):
    return self.now


def finish(passes):
  while passes.frame is not None:
    result = passes.step()
  return result


def test_slots_are_contiguous_and_even():
  times = [6.8, 4.6, 4.3, 3.9, 3.9, 4.2, 2.6, 5.6]   # shares of a 35 ms pass
  slots = plan_slots(times)
  assert [piece for slot in slots for piece in slot] == list(range(len(CUTS))) and len(slots) == FRAMES_PER_PASS
  assert max(sum(times[piece] for piece in slot) for slot in slots) < 12.
  assert len(plan_slots([100.] + [1.] * 7)) == FRAMES_PER_PASS


def test_first_picture_only_becomes_the_older_one():
  runner = Runner()
  passes = sp.Passes(runner)
  assert passes.next_frame is None
  passes.load(40, 1, np.zeros(8))
  assert passes.step() is None and passes.frame is None
  assert runner.calls == ['load', 'warp', 'keep'] and passes.next_frame == 44
  passes.load(44, 2, np.zeros(8))
  result = finish(passes)
  assert runner.calls[3:] == ['load', 'warp', *range(len(CUTS)), 'keep']
  assert result.frame.frame_id == 44 and result.history == 1 and len(result.times) == len(CUTS)


def test_history_holds_one_feature_per_200_ms():
  runner = Runner()
  passes = sp.Passes(runner)
  for frame in range(0, 20, 4):
    passes.load(frame, frame, np.eye(8)[3] if frame == 8 else np.zeros(8))
    finish(passes)
  # Frame 0 only keeps its picture; the passes of 4, 8, 12 answer 1, 2, 3 and frame 16 looks back at them.
  assert runner.loads[-1]['features'][-4:, 0, 0].tolist() == [0., 1., 2., 3.]
  assert runner.loads[-1]['desire_history'][:, 0, 3].nonzero()[0].tolist() == [30]   # 8 is two steps before 16


def test_a_wrong_gap_never_becomes_an_answer():
  runner = Runner()
  passes = sp.Passes(runner)
  for frame in (0, 4, 8):
    passes.load(frame, frame, np.zeros(8))
    finish(passes)
  passes.load(17, 17, np.zeros(8))      # 9 frames: two steps are missing
  assert finish(passes) is None and passes.next_frame == 21
  passes.load(21, 21, np.zeros(8))
  assert runner.loads[-1]['features'][-4:, 0, 0].tolist() == [1., 2., 2., 2.]
  assert finish(passes).history == 3
  passes.load(42, 42, np.zeros(8))      # more than a second: nothing of the old history is left
  assert finish(passes) is None and passes.history == 0 and not passes.features.any()
  passes.load(3, 3, np.zeros(8))        # camera frame ids started again
  assert finish(passes) is None and passes.next_frame == 7


def test_not_finite_output_is_an_error():
  runner = Runner()
  passes = sp.Passes(runner)
  passes.load(0, 0, np.zeros(8))
  finish(passes)
  runner.value = float('nan')
  passes.load(4, 4, np.zeros(8))
  with pytest.raises(ValueError):
    finish(passes)
  assert not passes.features.any() and passes.frame is None


def test_desire_pulses_are_rising_edges_between_two_passes():
  desires = sp.DesirePulses()
  for desire in (0, 3, 3, 0):
    desires.update(desire)
  assert desires.take().tolist() == np.eye(8)[3].tolist()
  desires.update(0)
  assert not desires.take().any()
  for desire in (4, 4):
    desires.update(desire)
  assert desires.take()[4] == 1. and not desires.take().any()


class Drive:
  """modelV2 timing for the guard."""

  def __init__(self):
    self.guard, self.frame, self.now = sp.Guard(), 0, 100.

  def __call__(self, count, execution=31., age=36., temperature=70., step=1):
    for _ in range(count):
      self.frame += step
      self.now += .05 * step
      state = self.guard.update(self.now, self.frame, execution, age, temperature)
    return state


def test_guard_watches_the_steering_model_first():
  drive = Drive()
  assert drive(sp.OBSERVE_FRAMES - 1) == State.starting and drive(1) == State.running
  assert drive(1000) == State.running and drive.guard.pauses == 0


def test_guard_leaves_slow_models_alone():
  drive = Drive()
  assert drive(400, execution=41.5, age=46.) == State.noRoom and drive.guard.pauses == 0
  assert drive(400) == State.running


def test_guard_gives_way_when_the_steering_model_gets_late():
  drive = Drive()
  drive(200)
  for pause in range(1, sp.MAX_PAUSES + 1):
    assert drive(sp.MAX_LATE, age=52.) == State.running            # single late frames happen without Scarab too
    assert drive(1, age=52.) == (State.paused if pause < sp.MAX_PAUSES else State.stopped)
    assert drive.guard.pauses == pause
    drive(int(sp.PAUSE_S / .05) - 5)
    assert drive.guard.running is False
    drive(20)
  assert drive(5000) == State.stopped


def test_guard_counts_dropped_frames_and_a_slower_model():
  drive = Drive()
  drive(200)
  assert drive(sp.MAX_LATE + 1, step=2) == State.paused
  drive = Drive()
  drive(200)
  assert drive(100, execution=38.) == State.paused and drive.guard.pauses == 1


def test_guard_waits_until_the_device_is_cool():
  drive = Drive()
  drive(200)
  assert drive(1, temperature=89.) == State.paused and drive(1, temperature=84.) == State.paused
  assert drive(1, temperature=81.) == State.running and drive.guard.pauses == 0
  assert drive(1, temperature=87.) == State.running


def test_request_reads_action_stop_and_lead():
  output = Runner().output()
  output[SLICES['lead_prob']] = 0.
  output[SLICES['lead']] = 25.
  accel, stop, lead_prob, lead = sp.request(output, SLICES, .5, .5)
  assert (accel, stop, lead_prob, lead) == (-1., False, .5, 25.)
  output[SLICES['plan']] = 0.
  assert sp.request(output, SLICES, .5, .5)[1] is True


class Sent:
  def __init__(self):
    self.messages = []

  def send(self, name, message):
    assert name == 'scarabDecel'
    self.messages.append(message.as_reader())


def test_only_an_answer_is_valid():
  sent = Sent()
  publisher, guard = scarabd.Publisher(sent), sp.Guard()
  result = sp.Result(sp.Frame(8, 9), None, [1.] * 8, 9.5, .7, 10)
  publisher.send(0., State.starting, guard)
  publisher.send(.5, State.starting, guard)                       # once a second is enough while nothing happens
  publisher.send(1., State.running, guard, None, result, (-1., False, .5, 25.), 2)
  publisher.send(1.2, State.running, guard, None, result, (-2., True, .5, 25.), 2)
  publisher.send(1.4, State.paused, guard)
  publisher.send(1.6, State.running, guard, None, result, (-2., False, .5, 25.), 2)
  assert [message.valid for message in sent.messages] == [False, True, True, False, True]
  data = [message.scarabDecel for message in sent.messages]
  assert data[1].desiredAcceleration == -1. and -2. < data[2].desiredAcceleration < -1. and data[2].shouldStop
  assert data[4].desiredAcceleration == -2.                       # nothing of the time before the pause
  assert (data[1].frameId, data[1].timestampEof, data[1].skippedSlots) == (8, 9, 2) and len(data[1].pieceTimes) == 8
  assert data[1].longestSlot == 9.5 and data[1].loadTime == pytest.approx(.7) and data[3].desiredAcceleration == 0.


class Stop(Exception):
  pass


class Road:
  """The sockets and cameras of a drive: a frame every 50 ms, modelV2 `delay` ms after it."""

  def __init__(self, clock, frames, delay):
    self.clock, self.frames, self.delay, self.frame, self.start = clock, frames, delay, 100, clock.now
    self.seen = dict.fromkeys(('liveCalibration', 'roadCameraState', 'deviceState'), True)
    self.updated, self.logMonoTime, self.size, self.received = {'modelV2': True}, {}, (2, 1), []

  def eof(self, frame):
    return self.start + (frame - 100) * .05

  def update(self, timeout):
    self.frame += 1
    if self.frame - 100 > self.frames:
      raise Stop
    at = self.eof(self.frame) + self.delay(self.frame - 100) / 1000
    assert self.clock.now <= at or self.delay(self.frame - 100) > 40, 'a share ran into the next answer of the steering model'
    self.clock.now = max(self.clock.now, at)
    self.logMonoTime['modelV2'] = int(at * 1e9)

  def __getitem__(self, name):
    if name == 'modelV2':
      return SimpleNamespace(frameId=self.frame, timestampEof=int(self.eof(self.frame) * 1e9), modelExecutionTime=.031,
                             meta=SimpleNamespace(desire=SimpleNamespace(raw=0)))
    return SimpleNamespace(maxTempC=70., lateralDelay=.2)

  def receive(self, frame_id):
    frame = max(self.frame, frame_id or 0)
    while self.clock.now > self.eof(frame + 1) + .004:
      frame += 1
    self.clock.now = max(self.clock.now, self.eof(frame) + .004)
    self.received.append(frame)
    meta = SimpleNamespace(frame_id=frame, timestamp_eof=int(self.eof(frame) * 1e9))
    return None, meta, None, meta

  def transforms(self, sm, yaw_trim_deg):
    return np.eye(3), np.eye(3)


def run_drive(monkeypatch, frames, delay=lambda frame: 36.):
  from openpilot.selfdrive.modeld import cheddar_model
  monkeypatch.setattr(cheddar_model, 'copy_camera_frame', lambda *args: None)
  clock, sent = Clock(), Sent()
  monkeypatch.setattr(scarabd.time, 'monotonic', clock)
  road, runner = Road(clock, frames, delay), Runner(clock)
  passes, guard = sp.Passes(runner, clock), sp.Guard()
  passes.times, passes.measured = [4.5] * len(CUTS), True
  settings = SimpleNamespace(update=lambda now: None, action_t=lambda sm: (.35, .45), stopping_speed=.5, yaw_trim_deg=0.)
  with pytest.raises(Stop):
    scarabd.drive(road, road, runner, passes, guard, settings, scarabd.Publisher(sent))
  return road, runner, guard, [message for message in sent.messages if message.valid]


def test_drive_answers_five_times_a_second(monkeypatch):
  road, runner, guard, answers = run_drive(monkeypatch, 300)
  assert set(np.diff(road.received)) == {FRAMES_PER_PASS}         # every fourth picture, none lost
  frames = [message.scarabDecel.frameId for message in answers]
  assert set(np.diff(frames)) == {FRAMES_PER_PASS} and len(frames) >= (300 - sp.OBSERVE_FRAMES) // 4 - sp.MIN_HISTORY - 2
  assert max(message.scarabDecel.longestSlot for message in answers) <= 10.
  assert guard.pauses == 0 and answers[-1].scarabDecel.skippedSlots == 0


def test_drive_skips_a_share_when_the_answer_is_late(monkeypatch):
  road, _, guard, answers = run_drive(monkeypatch, 400, lambda frame: 46. if frame in (250, 251) else 36.)
  assert guard.pauses == 0 and answers[-1].scarabDecel.skippedSlots == 2
  gaps = np.diff([message.scarabDecel.frameId for message in answers])
  assert (gaps == FRAMES_PER_PASS).sum() >= len(gaps) - 1 and max(gaps) <= 3 * FRAMES_PER_PASS


def test_drive_stops_using_the_gpu_when_it_gets_in_the_way(monkeypatch):
  _, runner, guard, answers = run_drive(monkeypatch, 1000, lambda frame: 55. if frame > 300 else 36.)
  assert guard.pauses == 1 and not guard.running
  assert max(message.scarabDecel.frameId for message in answers) < 100 + 300 + sp.MAX_LATE + 2


@pytest.fixture
def build(monkeypatch, tmp_path):
  import openpilot.common.params as params_module
  from openpilot.selfdrive.modeld import cheddar_runtime, helpers, internal_model, scarab_split
  state = SimpleNamespace(value=1, model='cd210', builds=[], fail=False, artifact=tmp_path / 'scarab-split_tinygrad.pkl')
  state.marker = state.artifact.with_suffix('.stamp')
  monkeypatch.setattr(params_module, 'Params', lambda: SimpleNamespace(get_int=lambda key: state.value if key == 'ScarabDecel' else 0))
  monkeypatch.setattr(scarab_split, 'ARTIFACT', state.artifact)
  monkeypatch.setattr(catalog, 'internal_id', lambda: state.model)
  monkeypatch.setattr(helpers, 'get_tg_input_devices', lambda *args: {'WARP_DEV': 'QCOM'})
  monkeypatch.setattr(cheddar_runtime, 'ensure_runtime', lambda directory: None)

  def run(args, *, env, check, timeout):
    assert args[1:3] == ['-m', 'openpilot.selfdrive.modeld.scarab_split'] and env['DEV'] == 'QCOM' and check and timeout == 600
    assert Path(args[args.index('--onnx') + 1]).name == 'scarab.onnx'
    state.builds.append(1)
    if state.fail:
      raise RuntimeError('compiler')
    Path(args[args.index('--output') + 1]).write_bytes(b'split')
  monkeypatch.setattr(internal_model.subprocess, 'run', run)
  state.prepare = internal_model.prepare_split_scarab
  return state


def test_split_scarab_is_built_once_and_only_when_needed(build):
  build.value = 0
  build.prepare()
  build.value, build.model = 2, 'scarab'
  build.prepare()
  assert not build.builds
  build.model = 'cd210'
  build.prepare()
  build.prepare()
  assert len(build.builds) == 1 and build.artifact.read_bytes() == b'split'
  build.marker.write_text('built by other code')
  build.prepare()
  assert len(build.builds) == 2


def test_a_failed_build_does_not_hold_up_every_boot(build):
  build.artifact.write_bytes(b'old')
  build.fail = True
  with pytest.raises(RuntimeError):
    build.prepare()
  assert not build.artifact.exists()        # scarabd reports it as unavailable
  build.prepare()
  assert len(build.builds) == 1
  build.value = 0                           # one boot with the setting off allows another try
  build.prepare()
  build.value, build.fail = 1, False
  build.prepare()
  assert len(build.builds) == 2 and build.artifact.exists()


def test_process_runs_only_with_the_setting_and_another_model(monkeypatch):
  from openpilot.system.manager import process_config
  params = SimpleNamespace(get_int=lambda key: params.value if key == 'ScarabDecel' else 0, value=0)
  monkeypatch.setattr(catalog, 'internal_id', lambda: 'cd210')
  assert not process_config.scarab_decel(True, params, None)
  params.value = 1
  assert process_config.scarab_decel(True, params, None) and not process_config.scarab_decel(False, params, None)
  monkeypatch.setattr(catalog, 'internal_id', lambda: 'scarab')
  assert not process_config.scarab_decel(True, params, None)
  assert process_config.managed_processes['scarabd'].module == 'openpilot.selfdrive.modeld.scarabd'


def test_losing_scarab_never_blocks_driving():
  source = (Path(scarabd.__file__).parents[1] / 'selfdrived/selfdrived.py').read_text(encoding='utf-8')
  assert "self.ignored_processes = {'scarabd', }" in source and 'not_running - self.ignored_processes' in source


def test_importing_the_process_leaves_tinygrad_alone():
  # The manager imports it before it forks modeld, and the pinned runtime refuses to start after another tinygrad.
  code = 'import sys, openpilot.selfdrive.modeld.scarab_passes, openpilot.selfdrive.modeld.internal_model; assert "tinygrad" not in sys.modules'
  subprocess.run([sys.executable, '-c', code], check=True, cwd=Path(scarabd.__file__).parents[3])
