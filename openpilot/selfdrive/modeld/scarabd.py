#!/usr/bin/env python3
"""Scarab next to another steering model, for its deceleration request only (ScarabDecel).

The steering model needs about 31 ms of the GPU per 50 ms camera frame (SC Model) and Scarab about 35 ms, so they do not
fit in one frame. Scarab only looks back in steps of 200 ms, so this process runs it once per four camera frames, in four
shares, each right after modeld published modelV2 and before the next frame is due.

Nothing steers from here. The result goes out as scarabDecel; carrot_serv uses it only with ScarabDecel 2, as one more
speed limit next to the steering model's own request, and 3, in place of that request (model_decel.py). modeld has priority: this process gives way as
soon as modelV2 comes late, and driving goes on without it when it fails (selfdrived ignores it).
"""
import os
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, config_realtime_process
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
from openpilot.selfdrive.modeld.scarab_passes import DesirePulses, Guard, MIN_HISTORY, Passes, SKIP_MS, request, warm_up
from openpilot.selfdrive.modeld.scarab_split import ARTIFACT, FRAMES_PER_PASS

State = custom.ScarabDecel.State
STATE_NAMES = {value: name for name, value in State.schema.enumerants.items()}
PASS_S = FRAMES_PER_PASS * DT_MDL
ACCEL_SMOOTH_S = 0.3  # modeld LONG_SMOOTH_SECONDS


class Publisher:
  def __init__(self, pm=None):
    self.pm = pm or messaging.PubMaster(['scarabDecel'])
    self.accel, self.sent, self.state = None, 0., None

  def send(self, now, state, guard=None, passes=None, result=None, answer=None, skipped=0):
    """Every pass with an answer, otherwise once a second or when the state changes."""
    if result is None:
      self.accel = None
    if answer is None and state == self.state and now - self.sent < 1.:
      return
    if state != self.state:
      cloudlog.event('scarab_decel', state=STATE_NAMES[state], model_ms=guard.model_ms if guard else 0., pauses=guard.pauses if guard else 0)
    message = messaging.new_message('scarabDecel', valid=answer is not None)
    data = message.scarabDecel
    data.state = state
    if guard is not None:
      data.modelTime, data.lateFrames, data.pauses = guard.model_ms, sum(guard.late), guard.pauses
    data.skippedSlots = skipped
    if result is not None:
      data.frameId, data.timestampEof = result.frame.frame_id, result.frame.timestamp_eof
      data.pieceTimes, data.longestSlot, data.loadTime = result.times, result.longest, result.load_ms
    if answer is not None:
      accel, data.shouldStop, data.leadProb, data.leadDistance = answer
      # Same filter time as modelV2.action, over the 200 ms between two passes; a gap starts it afresh.
      self.accel = accel if self.accel is None else smooth_value(accel, self.accel, ACCEL_SMOOTH_S, dt=PASS_S)
      data.desiredAcceleration = float(self.accel)
    self.pm.send('scarabDecel', message)
    self.sent, self.state = now, state


class Cameras:
  """The same camera pair and transforms as modeld, always the newest frames."""

  def __init__(self, params):
    from msgq.visionipc import VisionIpcClient, VisionStreamType
    from openpilot.selfdrive.modeld.helpers import select_vision_streams
    use_wide = bool(params.get('UseWideCamera', return_default=True))
    while True:
      stream, self.use_extra = select_vision_streams(VisionIpcClient.available_streams('camerad', block=False), VisionStreamType.VISION_STREAM_ROAD,
                                                     VisionStreamType.VISION_STREAM_WIDE_ROAD, use_wide)
      if stream is not None:
        break
      time.sleep(.1)
    self.main_wide = stream == VisionStreamType.VISION_STREAM_WIDE_ROAD
    self.main = VisionIpcClient('camerad', stream, True)
    self.extra = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_WIDE_ROAD, True) if self.use_extra else None
    for client in filter(None, (self.main, self.extra)):
      while not client.connect(False):
        time.sleep(.1)
    self.size = self.main.width, self.main.height

  def receive(self, frame_id):
    """The first pair at or after frame_id (None: the next one), or None if it does not come in time."""
    from openpilot.selfdrive.modeld.camera_sync import receive_camera_pair
    for _ in range(FRAMES_PER_PASS):
      pair = receive_camera_pair(self.main, self.extra)
      if pair is None:
        return None
      if frame_id is None or pair[1].frame_id >= frame_id:
        return pair
    return None

  def transforms(self, sm, yaw_trim_deg):
    from openpilot.common.transformations.camera import DEVICE_CAMERAS
    from openpilot.common.transformations.model import get_warp_matrix
    calibration = sm['liveCalibration']
    euler = np.array(calibration.rpyCalib, dtype=np.float32)
    if calibration.calStatus == log.LiveCalibrationData.Status.calibrated:
      euler[2] -= np.radians(yaw_trim_deg)
    camera = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
    main = camera.ecam.intrinsics if self.main_wide else camera.fcam.intrinsics
    wide = camera.ecam.intrinsics if self.use_extra or self.main_wide else camera.fcam.intrinsics
    return get_warp_matrix(euler, main, False).astype(np.float32), get_warp_matrix(euler, wide, True).astype(np.float32)


def load_runner(size):
  """The split Scarab on the pinned runtime; the environment has to be set before the first tinygrad import."""
  from openpilot.selfdrive.modeld import cheddar_runtime
  from openpilot.selfdrive.modeld.helpers import get_tg_input_devices
  device = get_tg_input_devices('openpilot.selfdrive.modeld.modeld', False)['WARP_DEV']
  os.environ.update({'DEV': 'CPU:LLVM' if device == 'CPU' else device, 'IMAGE': '1', 'FLOAT16': '1', 'NOLOCALS': '1',
                     'JIT_BATCH_SIZE': '0', 'OPENPILOT_HACKS': '1'})
  cheddar_runtime.activate(ARTIFACT.parent / '.cheddar-runtime')
  from openpilot.selfdrive.modeld.scarab_split import SplitScarab
  return SplitScarab(cheddar_runtime.load_bundle(ARTIFACT), *size)


class Settings:
  """The parameters modeld uses for the same values, read again every 5 s."""

  def __init__(self, params):
    self.params, self.next_read = params, 0.

  def update(self, now):
    if now < self.next_read:
      return
    self.next_read = now + 5.
    self.lat_delay = self.params.get_float('SteerActuatorDelay') * .01
    self.lat_smooth = self.params.get_float('LatSmoothSec') * .01
    self.long_delay = self.params.get_float('LongActuatorDelay') * .01
    self.yaw_trim_deg = self.params.get_float('CameraYawTrimDeg') * .01
    self.stopping_speed = get_stopping_speed(self.params)

  def action_t(self, sm):
    lat = self.lat_delay if self.lat_delay > 0. else sm['liveDelay'].lateralDelay
    return lat + self.lat_smooth + DT_MDL * 1.5, self.long_delay + DT_MDL * 1.5


def drive(sm, cameras, runner, passes, guard, settings, publisher):
  from openpilot.selfdrive.modeld.cheddar_model import copy_camera_frame
  desires, skipped, action_t = DesirePulses(), 0, (0., 0.)
  while True:
    sm.update(200)
    if not sm.updated['modelV2']:
      continue
    now, model = time.monotonic(), sm['modelV2']
    settings.update(now)
    desires.update(model.meta.desire.raw)
    state = guard.update(now, model.frameId, model.modelExecutionTime * 1000, (sm.logMonoTime['modelV2'] - model.timestampEof) * 1e-6,
                         sm['deviceState'].maxTempC)
    if state != State.running or not sm.seen['liveCalibration'] or not sm.seen['roadCameraState'] or not sm.seen['deviceState']:
      passes.abort()
      publisher.send(now, state if state != State.running else State.starting, guard)
      continue

    if passes.frame is not None and model.frameId >= passes.frame.frame_id:
      if (now - model.timestampEof * 1e-9) * 1000 > SKIP_MS:
        skipped += 1   # the next camera frame is due: leave the GPU to modeld
      elif (result := passes.step()) is not None:
        ready = result.history >= MIN_HISTORY
        answer = request(result.output, runner.output_slices, action_t[1], settings.stopping_speed) if ready else None
        publisher.send(now, State.running if ready else State.starting, guard, passes, result, answer, skipped)

    if passes.frame is None and (passes.next_frame is None or model.frameId >= passes.next_frame - 1):
      pair = cameras.receive(passes.next_frame)
      if pair is None:
        continue
      main, meta, extra, _ = pair
      copy_camera_frame(runner.views['img'], main, *cameras.size)
      copy_camera_frame(runner.views['big_img'], extra, *cameras.size)
      runner.views['tfm'][:], runner.views['big_tfm'][:] = cameras.transforms(sm, settings.yaw_trim_deg)
      action_t = settings.action_t(sm)
      runner.views['traffic_convention'][:] = [[1., 0.]]   # left-hand drive, as modeld
      runner.views['action_t'][:] = [action_t]
      passes.load(meta.frame_id, meta.timestamp_eof, desires.take())


def main():
  # Same class as the other processes that must never take a core from control (locationd, paramsd, ...).
  config_realtime_process([0, 1, 2, 3], 5)
  publisher = Publisher()
  try:
    params = Params()
    if not ARTIFACT.is_file():
      raise FileNotFoundError('split Scarab was not prepared at boot')
    sm = messaging.SubMaster(['modelV2', 'liveCalibration', 'roadCameraState', 'deviceState', 'liveDelay'], poll='modelV2')
    publisher.send(time.monotonic(), State.starting)
    cameras = Cameras(params)
    try:
      runner = load_runner(cameras.size)
    except Exception:
      ARTIFACT.with_suffix('.stamp').unlink(missing_ok=True)  # built again at the next boot
      raise
    passes = Passes(runner)
    passes.times, passes.measured = warm_up(runner), True
    drive(sm, cameras, runner, passes, Guard(), Settings(params), publisher)
  except Exception:
    cloudlog.exception('scarabd stopped')
    while True:   # stay alive: the log then says why there is no Scarab, and nothing restarts it into the same error
      publisher.send(time.monotonic(), State.unavailable)
      time.sleep(1.)


if __name__ == '__main__':
  main()
