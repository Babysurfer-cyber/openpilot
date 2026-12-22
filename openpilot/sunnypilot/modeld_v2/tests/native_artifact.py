"""Build a small native sunnypilot artifact and its camera warps on CPU, shaped like Chronos 1.1 (ms-xy1.0).

Run in its own process: it activates the pinned sunnypilot tinygrad before importing tinygrad.
  python -m openpilot.sunnypilot.modeld_v2.tests.native_artifact <output.pkl> <warp directory> <cam_w> <cam_h>
The model has one 'run' part that keeps its own history, reads both cameras plus the narrow light_img view, and
reports every input separately: output = host * h + road * r + wide * w + light * l + history * s + c.
Writes <output.pkl>.npz with those constants, and driving_warp/driving_lightwarp files in the warp directory.
"""
import codecs
import pickle
import sys

import numpy as np

VIEW = (6, 4, 8)             # one camera picture, like (6, 128, 256)
HISTORY = (4, 1, 16)
# Chronos 1.1's own output layout.
OUTPUTS = {'lane_lines': 528, 'lane_lines_prob': 8, 'road_edges': 264, 'meta': 55, 'desire_pred': 32, 'pose': 12,
           'wide_from_device_euler': 6, 'road_transform': 12, 'plan': 990, 'lead': 144, 'lead_prob': 3, 'desire_state': 8,
           'action': 4, 'hidden_state': 512, 'pad': 2}
WEIGHTS = ('host', 'road', 'wide', 'light', 'history', 'constant')


def host_value(desire, traffic_convention, action_t):
  """What the test model makes of its host inputs: every element has its own weight."""
  desire, traffic_convention, action_t = (value.reshape(-1) for value in (desire, traffic_convention, action_t))
  return (sum(desire[i] * (i + 1) for i in range(8)) / 10 + traffic_convention[0] * 2 + traffic_convention[1] * 3
          + action_t[0] * 4 + action_t[1] * 5)


def output_slices():
  slices, start = {}, 0
  for name, size in OUTPUTS.items():
    slices[name] = slice(start, start + size)
    start += size
  return slices, start


def build(path, warp_dir, cam_w, cam_h):
  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  sp_runtime.activate()
  from tinygrad import Tensor, TinyJit
  from openpilot.sunnypilot.modeld_v2.helpers import write_bundle
  from openpilot.sunnypilot.modeld_v2.plain_artifact_compiler import capture_frame, record_kernel_linear, serialize_jit
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  def compile_jit(fn, inputs, output_container=None):
    run = TinyJit(fn, prune=True)
    with record_kernel_linear() as recorded:
      run(**inputs)
      run(**inputs)
      check, _ = capture_frame(run, inputs, output_container)
    assert len(recorded) == 1
    return serialize_jit(run, recorded[0], check)

  def zeros(shape, dtype=np.float32):
    return Tensor(np.zeros(shape, dtype)).realize()

  stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
  frame_size, pixels = stride * (y_height + uv_height), int(np.prod(VIEW))

  def view(frame, transform):  # the warp of the test model only adds the matrix elements to the pixels
    return (frame[:pixels].float() + transform.sum()).cast('uint8').reshape(1, *VIEW)

  def warp(M_inv, frame, big_frame):
    return view(frame, M_inv[0]).cat(view(big_frame, M_inv[1])).contiguous()

  def light_warp(M_inv, frame):
    return view(frame, M_inv[0]).contiguous()

  slices, size = output_slices()
  rng = np.random.default_rng(11)
  weights = {name: rng.uniform(-.01, .01, size).astype(np.float32) for name in WEIGHTS}
  tensors = {name: Tensor(value).realize() for name, value in weights.items()}

  def model(new_img, light_img, desire, traffic_convention, action_t, state_feat_q, output_buffers):
    host = host_value(desire, traffic_convention, action_t)
    values = {'host': host, 'road': new_img[0].float().mean(), 'wide': new_img[1].float().mean(), 'light': light_img.float().mean(),
              'history': state_feat_q.mean()}
    output = sum(value * tensors[name] for name, value in values.items()) + tensors['constant']
    Tensor.realize(output_buffers['outputs'].assign(output.reshape(1, -1)),
                   output_buffers['next_state_feat_q'].assign(state_feat_q[1:].cat(host.reshape(1, 1, 1).expand(1, 1, HISTORY[2]))))

  matrix = {'M_inv': zeros((2, 3, 3)), 'frame': zeros(frame_size, np.uint8), 'big_frame': zeros(frame_size, np.uint8)}
  write_bundle(f'{warp_dir}/driving_warp_{cam_w}x{cam_h}_tinygrad.pkl', {'run': compile_jit(warp, matrix)})
  write_bundle(f'{warp_dir}/driving_lightwarp_{cam_w}x{cam_h}_tinygrad.pkl',
               {'run': compile_jit(light_warp, {'M_inv': zeros((1, 3, 3)), 'frame': zeros(frame_size, np.uint8)})})

  specs = {'new_img': ((2, *VIEW), '|u1', 'CPU'), 'light_img': ((1, *VIEW), '|u1', 'CPU'), 'desire': ((8,), '<f4', 'CPU'),
           'traffic_convention': ((1, 2), '<f4', 'CPU'), 'action_t': ((1, 2), '<f4', 'CPU'), 'state_feat_q': (HISTORY, '<f4', 'CPU')}
  output_specs = {'outputs': ((1, size), 'float32', 'CPU'), 'next_state_feat_q': (HISTORY, 'float32', 'CPU')}
  inputs = {name: zeros(shape, np.dtype(dtype)) for name, (shape, dtype, _) in specs.items()}
  inputs['output_buffers'] = {name: zeros(shape, dtype) for name, (shape, dtype, _) in output_specs.items()}
  metadata = {'metadata': {'output_slices': codecs.encode(pickle.dumps(slices), 'base64').decode()},
              'input_shapes': {name: spec[0] for name, spec in specs.items()}, 'output_shapes': {name: spec[0] for name, spec in output_specs.items()}}
  write_bundle(path, {'run': compile_jit(model, inputs, 'output_buffers')},
               {'metadata': metadata, 'input_specs': specs, 'output_specs': output_specs})
  np.savez(f'{path}.npz', **weights)


if __name__ == '__main__':
  build(sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]))
