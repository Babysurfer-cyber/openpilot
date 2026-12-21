"""Build a small legacy (embedded warp) sunnypilot plain artifact on CPU, for the worker and loader tests.

Run in its own process: it activates the pinned sunnypilot tinygrad before importing tinygrad.
  python legacy_artifact.py <output.pkl> <supercombo|split> <cam_w> <cam_h>
Writes <output.pkl> and <output.pkl>.npz with the constants the tests need to predict the outputs.
"""
import sys

import numpy as np

IMG = (1, 12, 4, 8)          # two frames of 6 x 4 x 8, like (1, 12, 128, 256)
WARPED = (2, 6, 4, 8)
DESIRE = (1, 25, 8)
FEATURES = (1, 24, 512)      # frame_skip 4, like the 20 Hz features buffer
# Output layout of a real driving model, so carrot's Parser and fill_model_msg see the real shapes.
VISION_OUTPUTS = {'lane_lines': 528, 'lane_lines_prob': 8, 'road_edges': 264, 'lead': 102, 'lead_prob': 3,
                  'meta': 55, 'desire_pred': 32, 'pose': 12, 'road_transform': 12, 'wide_from_device_euler': 6,
                  'hidden_state': 512}
POLICY_OUTPUTS = {'plan': 4955, 'desire_state': 8, 'desired_curvature': 2}


def layout(sizes):
  slices, start = {}, 0
  for name, size in sizes.items():
    slices[name] = slice(start, start + size)
    start += size
  return slices, start


def build(path, kind, cam_w, cam_h):
  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  sp_runtime.activate()
  from tinygrad import Tensor, TinyJit
  from openpilot.sunnypilot.modeld_v2.helpers import write_bundle
  from openpilot.sunnypilot.modeld_v2.input_queues import get_policy_npy_shapes
  from openpilot.sunnypilot.modeld_v2.plain_artifact_compiler import capture_frame, record_kernel_linear, serialize_jit
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  def compile_jit(fn, inputs):
    run = TinyJit(fn, prune=True)
    with record_kernel_linear() as recorded:
      run(**inputs)
      run(**inputs)
      check, _ = capture_frame(run, inputs)
    assert len(recorded) == 1
    return serialize_jit(run, recorded[0], check)

  rng = np.random.default_rng(7)
  frame_size = get_nv12_info(cam_w, cam_h)[3]
  if kind == 'supercombo':
    input_shapes = {'img': IMG, 'big_img': IMG, 'desire': DESIRE, 'traffic_convention': (1, 2), 'lateral_control_params': (1, 2),
                    'prev_desired_curv': (1, 25, 1), 'features_buffer': FEATURES}
    outputs = [layout({**POLICY_OUTPUTS, **VISION_OUTPUTS})]
    metadata = {'model': {'input_shapes': input_shapes, 'output_slices': outputs[0][0]}}
    npy_shapes, _ = get_policy_npy_shapes(input_shapes, is_supercombo=True)
    feat_len = 4 * FEATURES[1]
  else:
    vision_shapes, policy_shapes = {'img': IMG, 'big_img': IMG}, {'desire': DESIRE, 'traffic_convention': (1, 2), 'features_buffer': FEATURES}
    outputs = [layout(VISION_OUTPUTS), layout(POLICY_OUTPUTS)]
    metadata = {'vision': {'input_shapes': vision_shapes, 'output_slices': outputs[0][0]},
                'policy': {'input_shapes': policy_shapes, 'output_slices': outputs[1][0]}}
    npy_shapes, _ = get_policy_npy_shapes({**vision_shapes, **policy_shapes})
    feat_len = 4 * (FEATURES[1] - 1) + 1
  packed = sum(int(np.prod(shape)) for shape in npy_shapes.values())
  weights = [(rng.uniform(-.01, .01, size).astype(np.float32), rng.uniform(-.01, .01, size).astype(np.float32),
              rng.uniform(-.5, .5, size).astype(np.float32)) for _, size in outputs]
  tensors = [tuple(Tensor(value).realize() for value in triple) for triple in weights]
  pixels = int(np.prod(WARPED))

  def unused(*tensors):  # every input stays an input of the captured graph, like the real model's queues
    return sum((tensor.float().max() > 1e30).float() for tensor in tensors)

  def warp(tfm, big_tfm, frame, big_frame):
    pixels_out = frame[:pixels].float() + tfm.sum() + big_tfm.sum() + unused(big_frame)
    return pixels_out.cast('uint8').reshape(WARPED).contiguous()

  def policy(img_q, big_img_q, desire_q, feat_q, packed_npy_inputs, warped):
    host, image = packed_npy_inputs.sum() + unused(img_q, big_img_q, desire_q, feat_q), warped.float().mean()
    results = [(host * w + image * b + c).reshape(1, -1).contiguous() for w, b, c in tensors]
    return results[0] if kind == 'supercombo' else tuple(results)

  def zeros(shape, dtype=np.float32):
    return Tensor(np.zeros(shape, dtype)).realize()

  warp_inputs = {'tfm': zeros((3, 3)), 'big_tfm': zeros((3, 3)), 'frame': zeros(frame_size, np.uint8), 'big_frame': zeros(frame_size, np.uint8)}
  img_q = (4 * (IMG[1] // 6 - 1) + 1, 6, IMG[2], IMG[3])
  policy_inputs = {'img_q': zeros(img_q, np.uint8), 'big_img_q': zeros(img_q, np.uint8), 'desire_q': zeros((4 * DESIRE[1], 1, 8)),
                   'feat_q': zeros((feat_len, 1, FEATURES[2])), 'packed_npy_inputs': zeros(packed), 'warped': zeros(WARPED, np.uint8)}
  parts = {'run_policy': compile_jit(policy, policy_inputs), (cam_w, cam_h): compile_jit(warp, warp_inputs)}
  write_bundle(path, parts, {'metadata': metadata})
  np.savez(f'{path}.npz', **{f'{name}{i}': value for i, triple in enumerate(weights) for name, value in zip('wbc', triple, strict=True)})


if __name__ == '__main__':
  build(sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]))
