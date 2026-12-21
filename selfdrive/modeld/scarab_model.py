"""Chronos 1.1 model execution, ported from upstream openpilot's ModelState.

Import this only after scarab_runtime.activate(): it needs the pinned tinygrad.
The single ONNX graph keeps its own image, desire and feature history. Those
recurrent states stay on the GPU in alternating input and output buffers.
"""
from collections.abc import Callable, Mapping
import math
import pickle
from pathlib import Path

import numpy as np
from tinygrad.device import Buffer
from tinygrad.dtype import DType, dtypes
from tinygrad.engine.jit import CapturedJit
from tinygrad.engine.realize import compile_linear, lower_and_compile
from tinygrad.helpers import round_up
from tinygrad.tensor import Tensor
from tinygrad.uop.ops import UOp
from examples.openpilot.helpers import load_pickle

from openpilot.selfdrive.modeld import scarab_runtime as rt
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

VISION_INPUT_NAMES = ('img', 'big_img')
HOST_INPUTS = {'desire': (ModelConstants.DESIRE_LEN,), 'traffic_convention': (1, 2), 'action_t': (1, 2)}
STATE_INPUTS = {'state_img_q': ((2, 5, 6, 128, 256), 'uint8'),
                'state_desire_q': ((132, 1, 8), 'float32'),
                'state_light': ((1, 8), 'float32'),
                'state_curve': ((1, 1), 'float32'),
                'state_calm': ((1, 17), 'float32'),
                'state_turn': ((1, 64), 'float32'),
                'state_feat_q': ((128, 1, 512), 'float32')}


def input_view(buffer: Buffer, shape: tuple[int, ...], dtype: DType, offset: int) -> Tensor:
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


def compile_copy(tensor: Tensor) -> Callable[[], Tensor]:
  jit = CapturedJit(tensor, compile_linear(tensor.schedule_linear()), [], [])
  return lambda: jit([], {})


def check_contract(jits: dict) -> None:
  """Reject an artifact that is not the Chronos 1.1 graph this runner was written for."""
  specs = {name: (tuple(shape), np.dtype(dtype).name) for name, (shape, dtype, _) in jits['input_specs'].items()}
  expected = {'light_img': ((1, 6, 128, 256), 'uint8'), 'new_img': ((2, 6, 128, 256), 'uint8')} | {k: (v, 'float32') for k, v in HOST_INPUTS.items()} | STATE_INPUTS
  if specs != expected:
    raise ValueError(f'unexpected Chronos 1.1 inputs: {specs}')
  if jits['metadata']['metadata'].get('model_checkpoint') != rt.CHECKPOINT:
    raise ValueError('unexpected Chronos 1.1 checkpoint')
  output_shapes = jits['metadata']['output_shapes']
  if tuple(output_shapes.get('outputs', ())) != (1, rt.OUTPUT_COUNT) or any(
      tuple(output_shapes.get(f'next_{k}', ())) != shape for k, (shape, _) in STATE_INPUTS.items()):
    raise ValueError(f'unexpected Chronos 1.1 outputs: {output_shapes}')


class ChronosModelState:
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, model_pkl: Path = rt.MODEL_PKL, warp_pkl: Path | None = None):
    jits = load_pickle(str(model_pkl), out_of_band=True)
    check_contract(jits)
    self.model_device = jits['input_specs']['new_img'][2]
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in jits['input_specs'].items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes if f'next_{name}' in jits['metadata']['output_shapes']}
    self.vision_input_names = VISION_INPUT_NAMES
    self.output_slices = rt.decode_output_slices(jits['metadata']['metadata']['output_slices'])
    self.model_checkpoint = jits['metadata']['metadata'].get('model_checkpoint', '')

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)

    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)
    self.pack_inputs()
    with open(warp_pkl or rt.warp_pkl_path(cam_w, cam_h), 'rb') as f:
      self.run_warp = pickle.load(f)['run']
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    light_pkl = Path(warp_pkl).with_name(rt.light_pkl_path(cam_w, cam_h).name) if warp_pkl else rt.light_pkl_path(cam_w, cam_h)
    with light_pkl.open('rb') as f:
      self.run_light = pickle.load(f)['run']
    self.run_light.captured._linear = lower_and_compile(self.run_light.captured._linear)
    self.run_model = jits['run']
    self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                    for name, (shape, dtype, device) in jits['output_specs'].items()}
    self.copy_outputs = compile_copy(self.outputs['outputs'].to('CPU'))
    self.parser = Parser()

  def pack_inputs(self) -> None:
    # One host upload per frame: transforms, small inputs and both camera frames.
    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    shapes = {'tfm': (2, 3, 3), 'light_tfm': (3, 3)} | {name: shape for name, (shape, _) in self.input_shapes.items()
                                   if name not in self.state_pairs and name not in ('new_img', 'light_img')}
    npy_size = sum(round_up(math.prod(shape) * 4, 128) for shape in shapes.values())
    self.packed_input = np.zeros(npy_size + 2 * self.frame_copy_size, dtype=np.uint8)
    self.input_host = Tensor(self.packed_input, device='NPY')
    self.input_device = self.input_host.to(self.model_device)
    self.copy_inputs = compile_copy(self.input_device)
    self.copy_inputs()
    self.npy = {}
    offset = 0
    for name, shape in shapes.items():
      self.npy[name] = np.ndarray(shape, dtype=np.float32, buffer=self.packed_input, offset=offset)
      self.input_queues[name] = input_view(self.input_device._buffer(), shape, dtypes.float32, offset)
      offset += round_up(self.npy[name].nbytes, 128)
    self.frames = self.packed_input[npy_size:].reshape(2, self.frame_copy_size)
    self.warp_inputs = {'input_frame': input_view(self.input_device._buffer(), self.frames.shape, dtypes.uint8, npy_size),
                        'M_inv': self.input_queues.pop('tfm')}

    # The light crop uses the same road NV12 frame, without a second host upload.
    self.light_inputs = {'input_frame': input_view(self.input_device._buffer(), (self.frame_copy_size,), dtypes.uint8, npy_size),
                         'M_inv': self.input_queues.pop('light_tfm')}

  def slice_outputs(self, model_outputs: np.ndarray) -> dict[str, np.ndarray]:
    return {k: model_outputs[np.newaxis, v] for k, v in self.output_slices.items()}

  def run(self, bufs: Mapping, transforms: Mapping[str, np.ndarray], inputs: dict[str, np.ndarray],
          raw_pred: bool = False) -> dict[str, np.ndarray]:
    for i, key in enumerate(self.vision_input_names):
      np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))
      self.npy['tfm'][i] = transforms[key]

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    self.npy['desire'][:] = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']

    self.npy['light_tfm'][:] = transforms['light']
    self.copy_inputs()
    light = self.run_light(**self.light_inputs)
    self.input_queues['light_img'] = light.reshape(1, 6, 128, 256)
    self.input_queues['new_img'] = self.run_warp(**self.warp_inputs)
    self.run_model(output_buffers=self.outputs, **self.input_queues)
    # Chronos reads state_calm while constructing next_state_calm. Aliasing the buffers
    # corrupts the history. Swap references only after the whole graph has run.
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    model_output = self.copy_outputs().numpy()[0]
    raw = model_output.copy() if raw_pred else None  # the parser rewrites the sliced views in place
    outputs_dict = self.parser.parse_supercombo_outputs(self.slice_outputs(model_output))
    if raw is not None:
      outputs_dict['raw_pred'] = raw
    return outputs_dict

  def reset(self) -> None:
    """Clear host inputs, the recurrent GPU states and the desire edge history."""
    self.packed_input[:] = 0
    for key in self.state_pairs:
      self.input_queues[key].assign(0).realize()
    self.prev_desire[:] = 0

  def warmup(self) -> None:
    dummy_frames = {k: np.zeros(self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    eye = np.eye(3, dtype=np.float32)
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    self.run(_Frames(dummy_frames), dict.fromkeys((*self.vision_input_names, 'light'), eye), {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
    self.reset()


class _Frames(dict):
  """Wrap numpy frames so run() can read `.data` like a VisionBuf."""
  class _Buf:
    def __init__(self, data: np.ndarray):
      self.data = data

  def __getitem__(self, key):
    return _Frames._Buf(super().__getitem__(key))
