"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# ms-xy1.0: only the comma 3X (QCOM) legacy adapter of sunnypilot's model_adapters.py. Every C3X bundle in the
# sunnypilot model list carries its own camera warps, so the native/chestnut adapters and warp files are left out.
import numpy as np

from openpilot.sunnypilot.modeld_v2.input_queues import (POLICY_INPUTS, derive_frame_skip,
                                                         make_split_input_queues, make_supercombo_input_queues)
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from tinygrad.device import Buffer
from tinygrad.tensor import Tensor


class LegacyModelAdapter:
  frame_copy_size: int
  numpy_inputs: dict[str, np.ndarray]
  _vision_input_names: list[str]

  def __init__(self, jits, cam_w, cam_h, model_device, queue_device, warp_device, host_frames=False):
    self.jits = jits
    self.DEV = model_device
    self.QUEUE_DEV = queue_device
    self.WARP_DEV = warp_device
    self.cam_w = cam_w
    self.cam_h = cam_h
    self._combined_model_type = 'supercombo'
    self._policy_slices_list = []
    self._has_on_policy = False
    self.policy_output_slices = {}
    self._policy_keys = []
    self.full_frames = {}
    self._blob_cache = {}
    self.nv12_info = get_nv12_info(cam_w, cam_h)
    self.is_native = False
    stride, y_height, uv_height, _ = self.nv12_info
    self.frame_copy_size = stride * (y_height + uv_height)
    # ms-xy1.0: the worker gets frames through shared memory. host_frames copies each frame into a device buffer
    # instead of mapping the shared pages, for a device that refuses to map them.
    self.host_frames = host_frames
    self._frame_buffers = {}
    self._host_sources = {}

    metadata = self.jits['metadata']
    if 'model' in metadata:
      model_metadata = metadata.get('model', metadata)
      self.input_shapes = model_metadata['input_shapes']
      self.vision_output_slices = model_metadata['output_slices']
      self._vision_input_names = [key for key in self.input_shapes if 'img' in key]
      self.frame_skip = derive_frame_skip({}, self.input_shapes)
      self.input_queues, self.numpy_inputs = make_supercombo_input_queues(self.input_shapes, self.frame_skip, device=self.QUEUE_DEV)
      self.run_policy = self.jits['run_policy'] if 'run_policy' in self.jits else self.jits[(self.cam_w, self.cam_h)]
    else:
      self.run_policy = self.jits['run_policy']
      vision_metadata = metadata['vision']
      policy_keys = [k for k in metadata if k not in ('vision', 'warp_dev')]
      self._combined_model_type = 'split' if policy_keys == ['policy'] else 'multi_policy'
      self.vision_output_slices = vision_metadata['output_slices']
      self._policy_keys = policy_keys
      self._policy_slices_list = [metadata[k]['output_slices'] for k in policy_keys]
      self.policy_output_slices = self._policy_slices_list[0]
      self._has_on_policy = any('on' in k.lower() for k in policy_keys)
      self._vision_input_names = [key for key in vision_metadata['input_shapes'] if 'img' in key]
      first_policy_meta = metadata[policy_keys[0]]
      self.frame_skip = derive_frame_skip(vision_metadata['input_shapes'], first_policy_meta['input_shapes'])
      self.input_queues, self.numpy_inputs = make_split_input_queues(vision_metadata['input_shapes'], first_policy_meta['input_shapes'],
                                                                     self.frame_skip, device=self.QUEUE_DEV)

    if (self.cam_w, self.cam_h) not in self.jits:
      raise ValueError(f'model has no camera warp for {self.cam_w}x{self.cam_h}')
    self.warp_frame_size = self.nv12_info[3]
    self.run_warp = self.jits[(self.cam_w, self.cam_h)]

    self._desire_key = next((key for key in self.numpy_inputs if key.startswith('desire')), 'desire')
    self._road_key = next((key for key in self._vision_input_names if 'big' not in key), 'img')
    self._wide_key = next((key for key in self._vision_input_names if 'big' in key), 'big_img')
    self.frame_buf_params = dict.fromkeys(self._vision_input_names, self.nv12_info)

    yuv_size = self.frame_buf_params[self._road_key][3]
    frame_tensor = Tensor(np.zeros(yuv_size, dtype=np.uint8), device=self.WARP_DEV).contiguous().realize()
    big_frame_tensor = Tensor(np.zeros(yuv_size, dtype=np.uint8), device=self.WARP_DEV).contiguous().realize()
    self.run_warp(**{k: self.input_queues[k] for k in ('tfm', 'big_tfm')},
                  frame=frame_tensor, big_frame=big_frame_tensor)

  def get_dummy_inputs(self):
    dummy_frames = {k: np.zeros(self.warp_frame_size, dtype=np.uint8) for k in self._vision_input_names}
    transforms = {k: np.eye(3, dtype=np.float32) for k in [self._road_key, self._wide_key] if k}
    dummy_inputs = {k: np.zeros(v.shape, dtype=v.dtype) for k, v in self.numpy_inputs.items() if k not in ['tfm', 'big_tfm', 'prev_feat']}
    return dummy_frames, transforms, dummy_inputs

  def copy_frames(self, bufs):
    for key in bufs.keys():
      data = bufs[key].data if hasattr(bufs[key], 'data') else bufs[key]
      frame = np.frombuffer(data, dtype=np.uint8)
      yuv_size = self.frame_buf_params[key][3]
      if self.host_frames:
        if key not in self._frame_buffers:
          self._frame_buffers[key] = Tensor(np.zeros(yuv_size, dtype=np.uint8), device=self.WARP_DEV).contiguous().realize()
        source_key = (key, frame.ctypes.data)
        if source_key not in self._host_sources:
          self._host_sources[source_key] = Buffer('NPY', yuv_size, opaque=frame[:yuv_size])
        self._frame_buffers[key].uop.buffer.copy_from(self._host_sources[source_key])
        self.full_frames[key] = self._frame_buffers[key]
        continue
      cache_key = (key, frame.ctypes.data)
      if cache_key not in self._blob_cache:
        self._blob_cache[cache_key] = Tensor.from_blob(frame.ctypes.data, (yuv_size,), dtype='uint8', device=self.WARP_DEV)
      self.full_frames[key] = self._blob_cache[cache_key]

  def reset_warmup_buffers(self):
    for v in self.numpy_inputs.values():
      v[:] = 0
    self.full_frames.clear()
    self._blob_cache.clear()
    self._host_sources.clear()

  def run(self):
    warped = self.run_warp(**{k: self.input_queues[k] for k in ('tfm', 'big_tfm')},
                           frame=self.full_frames[self._road_key], big_frame=self.full_frames[self._wide_key])
    return self.run_policy(**{k: self.input_queues[k] for k in POLICY_INPUTS if k in self.input_queues}, warped=warped)


def get_model_adapter(jits, cam_w, cam_h, model_device, queue_device, warp_device, host_frames=False):
  if 'input_specs' in jits:
    raise ValueError('native (chestnut) sunnypilot models are not supported on the comma 3X')
  return LegacyModelAdapter(jits, cam_w, cam_h, model_device, queue_device, warp_device, host_frames=host_frames)
