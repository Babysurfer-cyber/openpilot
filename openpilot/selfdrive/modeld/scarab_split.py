"""Scarab compiled in short pieces, so it fits into the GPU time another driving model leaves free (ScarabDecel).

The same scarab.onnx on the same pinned runtime as the built-in Scarab (cheddar_runtime.py), with two differences:
- it is cut at the points where only the picture features cross (CUTS), so one pass runs as eight pieces;
- it advances 200 ms per pass instead of 50 ms. Scarab only reads every fourth entry of its 20 Hz history, so a pass
  every fourth camera frame gives the same output for that frame (tools/modeld/check_scarab_split.py proves it).
  The history here holds just the entries it reads: the picture four frames ago, 32 features and 33 desires.

Imported only after cheddar_runtime.activate(), apart from the constants and plan_slots().
"""
import hashlib
from itertools import combinations
import os
import pickle
from pathlib import Path

import numpy as np

from openpilot.selfdrive.modeld import cheddar_runtime

ARTIFACT = Path(__file__).resolve().parent / 'models/scarab-split_tinygrad.pkl'
FRAMES_PER_PASS = 4   # 200 ms, the history step Scarab was trained with
# The last tensor of each piece, named in the pinned scarab.onnx; between them 7-19 % of the multiply-adds.
CUTS = ('add', 'add_2', 'add_4', 'add_6', 'add_8', 'add_10', 'mean_1', 'outputs')
FEATURE_STEPS, DESIRE_STEPS = 32, 33
# Host inputs of a pass: our name -> (tensor in the ONNX graph that it replaces or feeds, shape)
HOST_INPUTS = {
  'desire_history': ('amax', (DESIRE_STEPS, 1, 8)),
  'features': ('slice_5', (FEATURE_STEPS, 1, 512)),
  'traffic_convention': ('traffic_convention', (1, 2)),
  'action_t': ('action_t', (1, 2)),
}
IMAGE = (2, 6, 128, 256)  # road and wide camera, YUV planes of the model picture


def plan_slots(times, slots=FRAMES_PER_PASS):
  """Consecutive pieces per camera frame, with the longest frame as short as possible: a tuple of piece ranges."""
  count = len(times)
  bounds = min((tuple(zip((0, *cut), (*cut, count), strict=True)) for cut in combinations(range(1, count), slots - 1)),
               key=lambda parts: (max(sum(times[a:b]) for a, b in parts), parts))
  return tuple(range(a, b) for a, b in bounds)


def identity(device):
  """What the compiled artifact depends on."""
  digest = hashlib.sha256((device + cheddar_runtime.MODEL_SHA256).encode())
  root = Path(__file__).resolve().parent
  for source in (Path(__file__), Path(cheddar_runtime.__file__), root / 'precompiled_artifact.py',
                 root.parents[1] / 'system/camerad/cameras/nv12_info.py'):
    digest.update(source.read_bytes())
  return digest.hexdigest()


def compile_split(onnx, output, cameras):
  """Build the artifact: each piece captured and checked like tinygrad's own compile_onnx.py does for a whole model."""
  import base64
  runtime = cheddar_runtime.activate(Path(output).parent / '.cheddar-runtime')
  with open(onnx, 'rb') as stream:
    if hashlib.file_digest(stream, 'sha256').hexdigest() != cheddar_runtime.MODEL_SHA256:
      raise ValueError('unexpected Scarab ONNX')
  from tinygrad import Tensor, Device, TinyJit
  from tinygrad.dtype import _to_np_dtype
  from tinygrad.nn.onnx import OnnxRunner
  from examples.openpilot.compile_warp import NV12Frame
  from examples.openpilot.helpers import allocate_inputs, benchmark
  from openpilot.selfdrive.modeld.precompiled_artifact import compile_warp
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  runner = OnnxRunner(Path(onnx))
  constants = dict(runner.graph_values)
  device = Device.DEFAULT

  def evaluate(target, given):
    """target from the tensors in given, running only the nodes that need to run."""
    producers = {name: node for node in runner.graph_nodes for name in node.outputs}
    needed, todo = set(), [target]
    while todo:
      name = todo.pop()
      if name in given or name in constants or not name:
        continue
      node = producers[name]   # KeyError: the cut does not cover this input
      if id(node) not in needed:
        needed.add(id(node))
        todo.extend(node.inputs)
    runner.graph_values = constants | given
    for node in runner.graph_nodes:
      if id(node) not in needed:
        continue
      opts = dict(node.opts)
      if node.op == 'Split' and 'num_outputs' not in opts:
        opts['num_outputs'] = len(node.outputs)
      values = [runner._get_python_const(name, node.op, index) for index, name in enumerate(node.inputs)]
      result = runner._select_op(node.op, node.opset_id)(*values, **opts)
      result = result if isinstance(result, tuple) else (result,)
      runner.graph_values.update(zip(node.outputs, result[:len(node.outputs)], strict=True))
    return runner.graph_values[target]

  def initialize(seed):
    rng = np.random.default_rng(seed)

    def fill(arrays):
      for value in arrays.values():
        value[...] = rng.integers(0, 256, value.shape, dtype=np.uint8) if value.dtype == np.uint8 else rng.standard_normal(value.shape)
    return fill

  def capture(fn, specs, output_specs):
    jit = TinyJit(fn, prune=True)

    def arguments(seed):
      return allocate_inputs(specs, initialize(seed)) | {'output_buffers': allocate_inputs(output_specs)}
    expected = benchmark(jit, **(inputs := arguments(42)))
    for _ in range(3):
      np.testing.assert_equal(benchmark(jit, **inputs), expected)
    with np.testing.assert_raises(AssertionError):
      np.testing.assert_equal(benchmark(jit, **arguments(43)), expected)
    return {'run': jit, 'input_specs': specs, 'output_specs': output_specs}

  image = (IMAGE, 'uint8', device)
  pieces, trunk = [], None
  for index, target in enumerate(CUTS):
    if index == 0:
      specs = {'new_img': image, 'prev_img': image}
    else:
      specs = {'trunk': trunk}
      if index == len(CUTS) - 1:
        specs |= {name: (shape, 'float32', device) for name, (_, shape) in HOST_INPUTS.items()}

    def forward(inputs, *, index=index, target=target):
      if index == 0:
        # state_img_q holds the five 20 Hz frames before new_img; the graph reads new_img and the one four frames ago.
        history = inputs['prev_img'].reshape(2, 1, *IMAGE[1:]).expand(2, 5, *IMAGE[1:])
        return evaluate(target, {'state_img_q': history, 'new_img': inputs['new_img']})
      given = {CUTS[index - 1]: inputs['trunk']}
      return evaluate(target, given | {HOST_INPUTS[name][0]: value for name, value in inputs.items() if name in HOST_INPUTS})

    sample = forward(allocate_inputs(specs, initialize(1)))
    trunk = (tuple(sample.shape), np.dtype(_to_np_dtype(sample.dtype)).name, device)

    def run(output_buffers, *, forward=forward, **inputs):
      Tensor.realize(output_buffers['out'].assign(forward(inputs)))
    pieces.append(capture(run, specs, {'out': trunk}))

  def keep(output_buffers, new_img):
    Tensor.realize(output_buffers['out'].assign(new_img))

  metadata = cheddar_metadata(onnx)
  bundle = {
    'model_sha256': cheddar_runtime.MODEL_SHA256, 'runtime_revision': cheddar_runtime.REVISION, 'cuts': CUTS, 'device': device,
    'checkpoint': metadata['model_checkpoint'], 'output_slices': pickle.loads(base64.b64decode(metadata['output_slices'])),
    'pieces': pieces, 'keep': capture(keep, {'new_img': image}, {'out': image}), 'warps': {},
  }
  for width, height in cameras:
    stride, yh, uvh, _ = get_nv12_info(width, height)
    bundle['warps'][(width, height)] = pickle.dumps(
      compile_warp(NV12Frame(width, height, stride, yh, uvh, stride * (yh + uvh)), (512, 256), layout='yuv420', frames=2, benchmark_runs=1))
  temporary = str(output) + '.tmp'
  cheddar_runtime.dump_bundle(bundle, temporary)
  if cheddar_runtime.load_bundle(temporary)['cuts'] != CUTS:
    raise ValueError('split Scarab roundtrip failed')
  os.replace(temporary, output)
  return runtime


def cheddar_metadata(onnx):
  from examples.openpilot.compile_onnx import onnx_metadata
  return onnx_metadata(onnx)[0]


class SplitScarab:
  """One Scarab pass in pieces: load() the camera frames, then warp() and run(piece) for every piece in order."""

  def __init__(self, bundle, width, height):
    from tinygrad import Tensor
    from tinygrad.dtype import dtypes
    from openpilot.selfdrive.modeld.generic_model_runtime import compile_copy, host_input_layout, input_view
    from openpilot.selfdrive.modeld.precompiled_artifact import prepare_jit
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

    if (bundle.get('model_sha256'), bundle.get('runtime_revision'), bundle.get('cuts'), bundle.get('checkpoint')) != \
       (cheddar_runtime.MODEL_SHA256, cheddar_runtime.REVISION, CUTS, cheddar_runtime.CHECKPOINT):
      raise ValueError('split Scarab identity mismatch')
    self.device, self.output_slices = bundle['device'], bundle['output_slices']
    stride, yh, uvh, _ = get_nv12_info(width, height)
    self.frame_size = stride * (yh + uvh)

    def zeros(spec):
      shape, dtype, device = spec
      return Tensor(np.zeros(shape, dtype=dtype), device=device).realize()

    specs = {name: (shape, 'float32', self.device) for name, (_, shape) in HOST_INPUTS.items()}
    self.packed, self.views, frames_offset = host_input_layout(specs, self.frame_size, {})
    host = Tensor(self.packed, device='NPY')
    storage = host.to(self.device)
    self._upload = compile_copy(storage)
    self._upload()  # allocates the storage that the views below share
    self._host = host
    buffer = storage._buffer()
    self._inputs = {name: input_view(buffer, value.shape, dtypes.float32, value.ctypes.data - self.packed.ctypes.data)
                    for name, value in self.views.items() if name in HOST_INPUTS}
    self._transforms = input_view(buffer, (2, 3, 3), dtypes.float32)
    self._frames = input_view(buffer, (2, self.frame_size), dtypes.uint8, frames_offset)
    self._previous = zeros((IMAGE, 'uint8', self.device))
    self._new = None

    self._pieces = [prepare_jit(piece['run']) for piece in bundle['pieces']]
    self._out = [zeros(piece['output_specs']['out']) for piece in bundle['pieces']]
    self._keep = prepare_jit(bundle['keep']['run'])
    self._warp = prepare_jit(pickle.loads(bundle['warps'][(width, height)])['run'])
    self._download = compile_copy(self._out[-1].to('CPU'))
    self._download().numpy()
    self.synchronize()

  def synchronize(self):
    from tinygrad import Device
    Device[self.device].synchronize()

  def load(self):
    """Copy the filled views (camera frames, transforms, history) to the GPU's memory."""
    self._upload()
    self.synchronize()

  def warp(self):
    self._new = self._warp(input_frame=self._frames, M_inv=self._transforms)
    self.synchronize()

  def keep(self):
    """The loaded picture becomes the one 'four frames ago' of the next pass."""
    self._keep(output_buffers={'out': self._previous}, new_img=self._new)
    self.synchronize()

  def run(self, piece):
    inputs = {'new_img': self._new, 'prev_img': self._previous} if piece == 0 else {'trunk': self._out[piece - 1]}
    if piece == len(CUTS) - 1:
      inputs |= self._inputs
    self._pieces[piece](output_buffers={'out': self._out[piece]}, **inputs)
    self.synchronize()

  def output(self):
    return self._download().numpy().reshape(-1).copy()


if __name__ == '__main__':
  import argparse
  parser = argparse.ArgumentParser()
  parser.add_argument('--onnx', required=True)
  parser.add_argument('--output', required=True)
  parser.add_argument('--camera-resolutions', nargs='+', required=True)
  args = parser.parse_args()
  compile_split(args.onnx, args.output, [tuple(map(int, camera.split('x'))) for camera in args.camera_resolutions])
