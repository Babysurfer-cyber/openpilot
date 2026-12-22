"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# ms-xy1.0: sunnypilot's TestPlainArtifact (modeld_v2/tests/test_plain_artifact.py) as a script, because the pinned
# sunnypilot tinygrad must be the only tinygrad in its process. test_plain_artifact.py runs it. The compile_warp
# case is left out with the code it tested; test_sunnypilot_model.py covers the fused camera warps (frame_fusion.py).
#   python -m openpilot.sunnypilot.modeld_v2.tests.plain_artifact_checks <empty work directory>
import dataclasses
import inspect
import os
import sys

import numpy as np


def main(work):
  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  sp_runtime.activate()
  from tinygrad import Tensor, TinyJit
  import openpilot.sunnypilot.modeld_v2.helpers as helpers
  from openpilot.sunnypilot.modeld_v2.helpers import PlainJit, cache_is_fresh, load_model, read_parts, write_bundle
  from openpilot.sunnypilot.modeld_v2.plain_artifact_compiler import capture_frame, record_kernel_linear, serialize_jit

  rng = np.random.default_rng(0)
  weights = Tensor(rng.standard_normal((16, 32)).astype(np.float32)).realize()
  bias = Tensor(rng.standard_normal((1, 32)).astype(np.float32)).realize()

  def model(x, h):  # a two input, one weight model: the shape of a policy without the size
    return ((x @ weights + bias).relu() + h.mean()).contiguous()

  def tensors(seed):
    values = np.random.default_rng(seed)
    return {'x': Tensor(values.standard_normal((1, 16)).astype(np.float32)).realize(),
            'h': Tensor(values.standard_normal((4, 16)).astype(np.float32)).realize()}

  def compile_jit(fn, inputs):
    run = TinyJit(fn, prune=True)
    with record_kernel_linear() as recorded:
      run(**inputs)
      run(**inputs)
      check, _ = capture_frame(run, inputs)
    assert len(recorded) == 1, f'expected one captured kernel list, got {len(recorded)}'
    return serialize_jit(run, recorded[0], check)

  def artifact(name='model'):
    path = os.path.join(work, f'{name}_tinygrad.pkl')
    if not os.path.exists(path):
      write_bundle(path, {'run': compile_jit(model, tensors(1))}, {'metadata': {'name': name}})
    return path

  class patched:
    def __init__(self, name, value):
      self.name, self.value = name, value

    def __enter__(self):
      self.saved = getattr(helpers, self.name)
      setattr(helpers, self.name, self.value)

    def __exit__(self, *exc):
      setattr(helpers, self.name, self.saved)

  def round_trip_matches_jit():  # compiler -> bundle -> PlainJit, replay verified, then fresh inputs bit exact with eager tinygrad
    bundle = load_model(artifact(), cache=False, verify=True)
    assert bundle['metadata'] == {'name': 'model'} and isinstance(bundle['run'], PlainJit)
    fresh = tensors(2)
    assert np.array_equal(bundle['run'](**fresh).numpy(), model(**fresh).numpy())

  def replay_check_catches_a_changed_kernel():
    parts, _ = read_parts(artifact())
    header, blob = parts['run']
    poisoned = dict(header, check=dict(header['check'], outputs=[header['check']['inputs'][0][1]]))
    try:
      PlainJit(poisoned, blob)
    except helpers.ArtifactMismatch:
      return
    raise AssertionError('a changed kernel passed the replay check')

  def cache_round_trip_holds_no_weights_and_is_rebuilt_when_stale():
    path = artifact('cached')
    expected = load_model(path, cache=False, verify=False)['run'](**tensors(3)).numpy()
    load_model(path)
    assert cache_is_fresh(path)
    with open(f'{path}.cache', 'rb') as file:
      cache = file.read()
    assert weights.numpy().tobytes() not in cache and len(cache) < os.path.getsize(path)

    def rebuild(*args, **kwargs):
      raise AssertionError('a fresh cache must not rebuild')
    with patched('PlainJit', rebuild):
      cached = load_model(path)
    assert np.array_equal(cached['run'](**tensors(3)).numpy(), expected)
    with patched('tinygrad_identity', lambda *args, **kwargs: 'another tinygrad'):
      assert not cache_is_fresh(path)
      assert isinstance(load_model(path)['run'], PlainJit)
      assert cache_is_fresh(path)
    assert not cache_is_fresh(path)  # keyed on the tinygrad that wrote it, so the next boot after a bump rebuilds once
    os.utime(path)
    with patched('tinygrad_identity', lambda *args, **kwargs: 'another tinygrad'):
      assert not cache_is_fresh(path)

  def tinygrad_api_the_loader_reads():
    import tinygrad.engine.jit as jit
    from tinygrad.device import Buffer, TinyELF
    from tinygrad.helpers import Target
    from tinygrad.uop.ops import ParamArg, ProgramInfo, UOp
    fields = {cls: {f.name for f in dataclasses.fields(cls)} for cls in (ProgramInfo, ParamArg, Target)}
    assert fields[ProgramInfo] >= {'global_size', 'local_size', 'globals', 'outs', 'ins', 'target'}, 'ProgramInfo changed: update helpers._program_uop'
    assert fields[ParamArg] >= {'slot', 'dtype', 'name', 'image'}, 'ParamArg changed: update helpers._program_uop'
    assert fields[Target] >= {'device', 'renderer', 'arch'}, "Target changed: update the 'target' key in plain_artifact_compiler.serialize_jit"
    assert 'signature' in getattr(TinyELF, '__annotations__', {}) or hasattr(UOp, 'kernel_params'), \
      'kernel signatures moved: update plain_artifact_compiler.serialize_jit'
    assert callable(getattr(UOp, 'param', None)) and callable(getattr(UOp, 'from_buffer', None)), 'UOp.param/from_buffer: update helpers.PlainJit'
    assert callable(getattr(UOp, 'store_call', None)) and callable(getattr(UOp, 'call', None)), 'UOp.call/store_call: update helpers.PlainJit'
    assert callable(getattr(Buffer, 'view', None)) and callable(getattr(Buffer, 'ensure_allocated', None)), 'Buffer.view: update helpers._upload'
    assert callable(getattr(jit, 'compile_linear', None)) and callable(getattr(jit, '_prepare_jit_inputs', None)), 'engine.jit: update helpers._Jit'
    assert 'expected_names' in inspect.signature(jit.CapturedJit).parameters, \
      'CapturedJit: update helpers.PlainJit and plain_artifact_compiler.serialize_jit'

  checks = (round_trip_matches_jit, replay_check_catches_a_changed_kernel,
            cache_round_trip_holds_no_weights_and_is_rebuilt_when_stale, tinygrad_api_the_loader_reads)
  for check in checks:
    check()
    print(f'passed {check.__name__}', flush=True)


if __name__ == '__main__':
  main(sys.argv[1])
