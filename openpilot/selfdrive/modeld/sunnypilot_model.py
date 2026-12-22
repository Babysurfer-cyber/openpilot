"""ModelState for a downloaded sunnypilot model, run in its own process (ms-xy1.0).

The model, the pinned sunnypilot tinygrad and the sunnypilot input adapter live in
openpilot/sunnypilot/modeld_v2/worker.py. This side keeps carrot modeld's main loop, DesireHelper,
get_action_from_model and fill_model_msg, and does what sunnypilot's own ModelState does around the
adapter: desire rising edge, extra host inputs, output parsing and the recurrent host buffers.
"""
import json
import math
import mmap
import os
from pathlib import Path
import selectors
import subprocess
import sys
import tempfile
import time

import numpy as np

from openpilot.selfdrive.modeld.cheddar_model import copy_camera_frame
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

ROOT = Path(__file__).resolve().parents[3]
WORKER = ROOT / 'openpilot/sunnypilot/modeld_v2/worker.py'
LOAD_TIMEOUT = 300  # a first load on the device also writes the model's boot cache
MODEL_TYPES = ('supercombo', 'split', 'multi_policy')
HOST_INPUTS = ('traffic_convention', 'lateral_control_params', 'action_t', 'speed_limit')
# Everything carrot's fill_model_msg, fill_pose_msg and the lateral smoothing read.
REQUIRED_OUTPUTS = ('plan', 'plan_stds', 'lane_lines', 'lane_lines_stds', 'lane_lines_prob', 'road_edges', 'road_edges_stds',
                    'lead', 'lead_stds', 'lead_prob', 'meta', 'desire_state', 'desire_pred', 'pose', 'pose_stds',
                    'road_transform', 'road_transform_stds', 'wide_from_device_euler', 'wide_from_device_euler_stds')


def _slices(value):
  return {name: slice(*bounds) for name, bounds in value.items()}


class SunnypilotModelState:
  usbgpu = False
  isolated_runtime = True
  signal_shadow = None  # the optional observer's CD210 feature contract does not apply
  k_navigation = False

  def __init__(self, cam_w, cam_h, bundle, *, model_dir):
    self.bundle = bundle
    self.generation = bundle['generation']
    self.mlsim = self.generation >= 11
    self.constants = SplitModelConstants() if bundle['is20hz'] else ModelConstants()
    self.camera_size = cam_w, cam_h
    self.process = self.shared = self.file = None
    self.views, self.frames, self.outputs = {}, {}, []
    self.parser = Parser()
    self.prev_desire = np.zeros(self.constants.DESIRE_LEN, np.float32)
    try:
      self.file = tempfile.NamedTemporaryFile(prefix='carrot-sunnypilot-', delete=False)
      device = 'QCOM' if Path('/TICI').is_file() else 'CPU'
      self.inference_timeout = .15 if device == 'QCOM' else 10
      env = os.environ | {'SP_DEVICE': device, 'DEV': device,
                          'PYTHONPATH': os.pathsep.join(filter(None, (str(ROOT), os.environ.get('PYTHONPATH'))))}
      artifact = Path(model_dir) / bundle['file']
      self.process = subprocess.Popen([sys.executable, str(WORKER), str(artifact), self.file.name, str(cam_w), str(cam_h), bundle['sha256']],
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, env=env)
      self.worker_info = info = json.loads(self._receive(LOAD_TIMEOUT))
      self._check_contract(info)
      self.shared = mmap.mmap(self.file.fileno(), info['size'])
      self.views = {name: np.ndarray(spec['shape'], np.dtype(spec['dtype']), buffer=self.shared, offset=spec['offset'])
                    for name, spec in info['layout'].items()}
      self.frame_size = info['frame_size']
      self.frames = {key: np.ndarray((self.frame_size,), np.uint8, buffer=self.shared, offset=offset) for key, offset in info['frames'].items()}
      self.outputs = [np.ndarray((spec['count'],), np.float32, buffer=self.shared, offset=spec['offset']) for spec in info['outputs']]
      self.model_type = info['model_type']
      self.vision_slices = _slices(info['vision_slices'])
      self.policy_slices = [_slices(value) for value in info['policy_slices']]
      self.policy_keys = info['policy_keys']
      self.has_on_policy = info['has_on_policy']
      self.desire_key = info['desire_key']
      self.native = info['native']
      self.vision_input_names = (info['road_key'], info['wide_key'])
      self.input_shapes = {name: [self.frame_size] for name in self.vision_input_names}
      self._check_outputs()
    except BaseException:
      self.close()
      raise

  def _check_contract(self, info):
    stride, y_height, uv_height, buffer_size = get_nv12_info(*self.camera_size)
    # The warp of a native model reads the picture only; the older ones take the whole camera buffer.
    frame_size = stride * (y_height + uv_height) if info['native'] else buffer_size
    if info['frame_size'] != frame_size or set(info['frames']) != {info['road_key'], info['wide_key']}:
      raise ValueError('sunnypilot worker camera contract mismatch')
    if info['model_type'] not in MODEL_TYPES or len(info['outputs']) != 1 + len(info['policy_slices']):
      raise ValueError('sunnypilot worker output contract mismatch')
    if (info['model_type'] == 'supercombo') != (not info['policy_slices']):
      raise ValueError('sunnypilot worker output contract mismatch')
    transforms = {'tfm': [2, 3, 3]} if info['native'] else {'tfm': [3, 3], 'big_tfm': [3, 3]}
    if info['native'] and 'light_tfm' in info['layout']:
      transforms['light_tfm'] = [1, 3, 3]
    for name, shape in transforms.items():
      if info['layout'].get(name, {}).get('shape') != shape:
        raise ValueError('sunnypilot worker input contract mismatch')
    for name in (*transforms, info['desire_key']):
      if info['layout'].get(name, {}).get('dtype') != 'float32':
        raise ValueError('sunnypilot worker input contract mismatch')
    if math.prod(info['layout'][info['desire_key']]['shape']) != self.constants.DESIRE_LEN:
      raise ValueError('sunnypilot worker desire contract mismatch')

  def _check_outputs(self):
    # One zero-input pass before driving: a model without an output carrot publishes falls back at load, not mid-drive.
    self._infer()
    missing = [name for name in REQUIRED_OUTPUTS if name not in self._parse()]
    self.reset()
    if missing:
      raise ValueError(f'sunnypilot model lacks outputs: {", ".join(missing)}')

  def _receive(self, timeout):
    with selectors.DefaultSelector() as selector:
      selector.register(self.process.stdout, selectors.EVENT_READ)
      deadline, response = time.monotonic() + timeout, b''
      while time.monotonic() < deadline:
        if selector.select(max(0, deadline - time.monotonic())):
          chunk = os.read(self.process.stdout.fileno(), 65536)
          if not chunk:
            raise RuntimeError(f'sunnypilot model worker exited ({self.process.poll()})')
          response += chunk
          if len(response) > 1 << 20:
            raise ValueError('oversized sunnypilot worker response')
          if response.endswith(b'\n'):
            return response
    raise TimeoutError('sunnypilot model worker timed out')

  def _infer(self):
    self.process.stdin.write(b'r')
    if self._receive(self.inference_timeout) != b'1\n':
      raise RuntimeError('invalid sunnypilot inference response')
    results = [output.copy() for output in self.outputs]
    if not all(np.all(np.isfinite(result)) for result in results):
      raise RuntimeError('sunnypilot model output not finite')
    return results

  def _parse(self, results=None):
    results = results if results is not None else [output.copy() for output in self.outputs]
    vision = results[0]
    if self.model_type == 'supercombo':
      outputs = self.parser.parse_outputs({name: vision[np.newaxis, section] for name, section in self.vision_slices.items()})
    else:
      outputs = self.parser.parse_vision_outputs({name: vision[np.newaxis, section] for name, section in self.vision_slices.items()})
      for index, slices in enumerate(self.policy_slices):
        parsed = self.parser.parse_policy_outputs({name: results[index + 1][np.newaxis, section] for name, section in slices.items()})
        if 'off' in self.policy_keys[index] and self.has_on_policy:
          for key in ('plan', 'planplus', 'action'):
            if any(key in self.policy_slices[j] for j, name in enumerate(self.policy_keys) if 'on' in name.lower()):
              parsed.pop(key, None)
        outputs.update(parsed)
      if 'planplus' in outputs and 'plan' in outputs:
        outputs['plan'] = outputs['plan'] + outputs['planplus']
    if 'prev_feat' in self.views and 'hidden_state' in self.vision_slices:
      self.views['prev_feat'][:] = vision[self.vision_slices['hidden_state']].reshape(self.views['prev_feat'].shape)
    if 'desired_curvature' in outputs and 'prev_desired_curv' in self.views:
      history = self.views['prev_desired_curv']
      history[0, :-1] = history[0, 1:]
      history[0, -1, :] = outputs['desired_curvature'][0, :] if not self.mlsim else 0
    if self.mlsim:
      # sunnypilot steers mlsim models (generation 11+) from the plan; only older models use desired_curvature directly.
      outputs.pop('desired_curvature', None)
    return outputs

  def reset(self):
    try:
      self.process.stdin.write(b'z')
      if self._receive(1) != b'Z\n':
        raise RuntimeError('invalid sunnypilot reset response')
      self.prev_desire[:] = 0
    except BaseException:
      self.close()
      raise

  def run(self, bufs, transforms, inputs, prepare_only):
    try:
      for name in self.vision_input_names:
        copy_camera_frame(self.frames[name], bufs[name], *self.camera_size)
      desire = np.asarray(inputs['desire_pulse'], np.float32).copy()
      desire[0] = 0
      self.views[self.desire_key].reshape(-1)[:] = np.where(desire - self.prev_desire > .99, desire, 0)
      self.prev_desire[:] = desire
      for name in HOST_INPUTS:
        if name in self.views:
          self.views[name][:] = inputs.get(name, 0)
      road, wide = (transforms[name].reshape(3, 3) for name in self.vision_input_names)
      if self.native:
        self.views['tfm'][:] = road, wide
        if 'light_tfm' in self.views:
          self.views['light_tfm'][:] = transforms['light'].reshape(3, 3)
      else:
        self.views['tfm'][:], self.views['big_tfm'][:] = road, wide
      results = self._infer()
    except BaseException:
      self.close()
      raise
    raw = np.concatenate(results) if os.getenv('SEND_RAW_PRED') else None
    outputs = self._parse(results)
    if raw is not None:
      outputs['raw_pred'] = raw
    return outputs

  def close(self):
    process, self.process = self.process, None
    if process is not None:
      if process.poll() is None:
        process.kill()
      try:
        process.wait(timeout=.2)
      except subprocess.TimeoutExpired:
        pass
      process.stdin.close()
      process.stdout.close()
    self.views, self.frames, self.outputs = {}, {}, []
    if self.shared is not None:
      try:
        self.shared.close()
      except BufferError:
        pass  # a caller still holds a view; the mapping goes with it
      self.shared = None
    if self.file is not None:
      self.file.close()
      Path(self.file.name).unlink(missing_ok=True)
      self.file = None

  def __del__(self):
    if getattr(self, 'process', None) is not None:
      self.close()
