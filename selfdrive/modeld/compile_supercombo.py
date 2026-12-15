#!/usr/bin/env python3
"""Compile a single-file comma driving model (driving_supercombo.onnx, e.g. Scarab) into a TinyJit pickle.

The model keeps its own frame/desire/feature history in state inputs and returns the next state as
next_<name> outputs. The compiled jit writes those back into the state tensors it is given, so the
caller only keeps the state tensors alive and passes them on every call.

jit inputs:  img, big_img (the warp image queues, newest frame in the last 6 channels),
             the model's host inputs (desire, traffic_convention, action_t) and its state tensors.
jit output:  the float32 'outputs' vector.
The pickle holds {'run': jit, 'input_specs': {name: (shape, numpy dtype, device)}, 'state_names', 'host_names'}.
"""
import os
import sys
import pickle

if "JIT_BATCH_SIZE" not in os.environ:
  os.environ["JIT_BATCH_SIZE"] = "0"

import numpy as np
from tinygrad import Tensor, TinyJit, Device, dtypes
from tinygrad.dtype import _to_np_dtype
from tinygrad.nn.onnx import OnnxRunner

NEW_IMG = 'new_img'
FRAME_CHANNELS = 6
IMG_QUEUE_CHANNELS = 30  # warp image queue (compile_warp.IMG_BUFFER_SHAPE), newest frame last


def state_names(graph_inputs, graph_outputs) -> list[str]:
  return [name for name in graph_inputs if f'next_{name}' in graph_outputs]


def host_input_names(graph_inputs, states) -> list[str]:
  return [name for name in graph_inputs if name != NEW_IMG and name not in states]


def make_step(runner: OnnxRunner, states: list[str]):
  def step(img, big_img, **kwargs):
    dev = Device.DEFAULT
    new_img = Tensor.stack(img[-FRAME_CHANNELS:], big_img[-FRAME_CHANNELS:])
    feed = {k: (v.to(dev) if v.device != dev else v) for k, v in kwargs.items()}
    feed[NEW_IMG] = new_img
    outs = runner(feed)
    out = outs['outputs'].cast(dtypes.float32).contiguous().realize()
    # realize next states first: the model reads the current state while building the next one
    nxt = [outs[f'next_{name}'].contiguous().realize() for name in states]
    for name, value in zip(states, nxt, strict=True):
      kwargs[name].assign(value.cast(kwargs[name].dtype)).realize()
    return out
  return step


def compile_supercombo(onnx_path: str, output_path: str) -> None:
  runner = OnnxRunner(onnx_path)
  specs = {name: (tuple(spec.shape), spec.dtype) for name, spec in runner.graph_inputs.items()}
  states = state_names(specs, runner.graph_outputs)
  hosts = host_input_names(specs, states)
  print(f"inputs {specs}")
  print(f"outputs {runner.graph_outputs}, states {states}, host inputs {hosts}")

  assert 'outputs' in runner.graph_outputs, "model has no 'outputs' output"
  assert NEW_IMG in specs, f"model has no '{NEW_IMG}' input"
  assert specs[NEW_IMG][1] == dtypes.uint8 and len(specs[NEW_IMG][0]) == 4, f"unexpected {NEW_IMG} spec {specs[NEW_IMG]}"
  n_cams, n_ch, img_h, img_w = specs[NEW_IMG][0]
  assert n_cams == 2 and n_ch == FRAME_CHANNELS, f"unexpected {NEW_IMG} shape {specs[NEW_IMG][0]}"
  assert states, "model has no state inputs"

  rng = np.random.default_rng(100)
  queue_shape = (IMG_QUEUE_CHANNELS, img_h, img_w)

  def random_queue():
    return Tensor(rng.integers(0, 256, queue_shape, dtype=np.uint8), device=Device.DEFAULT).realize()

  # Float inputs to tinyjits for openpilot are always float32
  host_np = {k: rng.standard_normal(specs[k][0]).astype(np.float32) for k in hosts}
  host_inputs = {k: Tensor(v, device='NPY').realize() for k, v in host_np.items()}
  state_tensors = {k: Tensor.zeros(*specs[k][0], dtype=specs[k][1]).contiguous().realize() for k in states}

  def reset_states():
    for t in state_tensors.values():
      t.assign(Tensor.zeros(*t.shape, dtype=t.dtype)).realize()

  jit = TinyJit(make_step(runner, states), prune=True)
  img, big_img = random_queue(), random_queue()
  test_val = None
  for i in range(3):
    reset_states()
    ret = jit(img, big_img, **host_inputs, **state_tensors).numpy()
    if i == 1:
      test_val = np.copy(ret)
  assert jit.captured is not None, "jit was not captured"
  print(f"captured {len(jit.captured.jit_cache)} kernels")
  np.testing.assert_equal(test_val, ret, "JIT run failed")
  assert all(np.any(t.numpy() != 0) for t in state_tensors.values()), "model state was not written back"
  print("jit run validated")

  def spec(t: Tensor) -> tuple[tuple[int, ...], str, str]:
    return tuple(int(x) for x in t.shape), np.dtype(_to_np_dtype(t.dtype)).name, str(t.device)
  input_specs = {'img': spec(img), 'big_img': spec(big_img)} | \
                {k: spec(t) for k, t in host_inputs.items()} | {k: spec(t) for k, t in state_tensors.items()}
  artifact = {'run': jit, 'input_specs': input_specs, 'state_names': states, 'host_names': hosts}
  with open(output_path, "wb") as f:
    pickle.dump(artifact, f)
  print(f"input specs {input_specs}")
  print(f"onnx size {os.path.getsize(onnx_path)/1e6:.2f}M, pkl size {os.path.getsize(output_path)/1e6:.2f}M")

  with open(output_path, "rb") as rf:
    loaded = pickle.load(rf)
  reset_states()
  np.testing.assert_equal(loaded['run'](img, big_img, **host_inputs, **state_tensors).numpy(), test_val, "pickled JIT run failed")
  print("**** compile done ****")


if __name__ == "__main__":
  if len(sys.argv) != 3:
    print(f"usage: {sys.argv[0]} <driving_supercombo.onnx> <output_tinygrad.pkl>")
    sys.exit(1)
  compile_supercombo(sys.argv[1], sys.argv[2])
