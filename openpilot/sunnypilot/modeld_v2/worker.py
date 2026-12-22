"""sunnypilot model execution process for carrot modeld (ms-xy1.0).

The downloaded sunnypilot model runs here on the pinned sunnypilot tinygrad (sp_runtime), separate from the
tinygrad that modeld, CD210 and the Scarab worker use. Host inputs, the two camera frames and the raw model
outputs live in one shared file mapping; selfdrive/modeld/sunnypilot_model.py fills the inputs, sends 'r' and
parses the outputs, like the cheddar worker protocol. 'z' clears the inputs.
"""
import hashlib
import json
import mmap
import os
from pathlib import Path
import sys
import threading
import time
import traceback

ALIGN = 64
FRAME_ALIGN = max(mmap.PAGESIZE, 4096)


def align(value, alignment):
  return value + -value % alignment


def watch_parent(parent, shared_path):
  # The inference thread inherits modeld's realtime scheduling; this watcher must not.
  if hasattr(os, 'sched_setscheduler'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  while os.getppid() == parent:
    time.sleep(.1)
  try:
    shared_path.unlink(missing_ok=True)
  finally:
    os._exit(1)


def output_parts(result):
  return tuple(result) if isinstance(result, (tuple, list)) else (result,)


def slices_json(slices):
  return {name: [section.start, section.stop, section.step] for name, section in slices.items()}


def main():
  control = sys.stdout.buffer
  sys.stdout = sys.stderr
  parent = os.getppid()
  if parent == 1:
    return
  artifact, shared_path = Path(sys.argv[1]), Path(sys.argv[2])
  width, height, sha256 = int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
  threading.Thread(target=watch_parent, args=(parent, shared_path), daemon=True).start()

  with artifact.open('rb') as stream:
    if hashlib.file_digest(stream, 'sha256').hexdigest() != sha256:
      raise ValueError('sunnypilot model checksum mismatch')

  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  sp_runtime.activate(os.environ.get('SP_RUNTIME_DIR') or None)
  import numpy as np
  from openpilot.sunnypilot.modeld_v2.frame_fusion import fused_with_warp
  from openpilot.sunnypilot.modeld_v2.helpers import load_model
  from openpilot.sunnypilot.modeld_v2.model_adapters import get_model_adapter

  device = os.environ.get('SP_DEVICE', 'CPU')
  jits = load_model(str(artifact), extend=fused_with_warp(width, height, os.environ.get('SP_WARP_DIR')))
  warp_device = jits['metadata'].get('warp_dev', device) if device == 'QCOM' else device
  adapter = get_model_adapter(jits, width, height, device, device, warp_device, host_frames=True)

  # One warmup pass gives the output sizes and runs every kernel once before the first real frame.
  frames, transforms, inputs = adapter.get_dummy_inputs()
  for name, value in inputs.items():
    adapter.numpy_inputs[name][:] = value
  if adapter.is_native:
    adapter.numpy_inputs['tfm'][:] = [transforms[adapter._road_key], transforms[adapter._wide_key]]
  else:
    adapter.numpy_inputs['tfm'][:] = transforms[adapter._road_key]
    adapter.numpy_inputs['big_tfm'][:] = transforms[adapter._wide_key]
  adapter.copy_frames(frames)
  counts = [int(np.prod(part.shape)) for part in output_parts(adapter.run())]
  adapter.reset_warmup_buffers()

  names = sorted(adapter.numpy_inputs)
  layout, offset = {}, 0
  for name in names:
    value = adapter.numpy_inputs[name]
    layout[name] = {'offset': offset, 'shape': list(value.shape), 'dtype': str(value.dtype)}
    offset = align(offset + value.nbytes, ALIGN)
  frame_keys = (adapter._road_key, adapter._wide_key)
  frame_offsets = {}
  offset = align(offset, FRAME_ALIGN)
  for key in frame_keys:
    frame_offsets[key] = offset
    offset = align(offset + adapter.warp_frame_size, FRAME_ALIGN)
  outputs = []
  for count in counts:
    outputs.append({'offset': offset, 'count': count})
    offset = align(offset + count * 4, ALIGN)
  total = offset

  with shared_path.open('r+b') as file:
    file.truncate(total)
    with mmap.mmap(file.fileno(), total) as shared:
      views = {name: np.ndarray(spec['shape'], np.dtype(spec['dtype']), buffer=shared, offset=spec['offset']) for name, spec in layout.items()}
      frame_views = {key: np.ndarray((adapter.warp_frame_size,), np.uint8, buffer=shared, offset=frame_offsets[key]) for key in frame_keys}
      output_views = [np.ndarray((spec['count'],), np.float32, buffer=shared, offset=spec['offset']) for spec in outputs]
      info = {'size': total, 'layout': layout, 'frames': frame_offsets, 'frame_size': adapter.warp_frame_size,
              'outputs': outputs, 'model_type': adapter._combined_model_type, 'native': adapter.is_native,
              'vision_slices': slices_json(adapter.vision_output_slices),
              'policy_slices': [slices_json(slices) for slices in adapter._policy_slices_list],
              'policy_keys': list(adapter._policy_keys), 'has_on_policy': bool(adapter._has_on_policy),
              'desire_key': adapter._desire_key, 'road_key': adapter._road_key, 'wide_key': adapter._wide_key,
              'runtime': sp_runtime.REVISION}
      control.write(json.dumps(info).encode() + b'\n')
      control.flush()
      while command := sys.stdin.buffer.read(1):
        if command == b'r':
          for name in names:
            np.copyto(adapter.numpy_inputs[name], views[name])
          adapter.copy_frames(frame_views)
          for view, part in zip(output_views, output_parts(adapter.run()), strict=True):
            np.copyto(view, part.numpy().reshape(-1))
          control.write(b'1\n')
        elif command == b'z':
          adapter.reset_warmup_buffers()
          shared[:] = bytes(total)
          control.write(b'Z\n')
        else:
          raise ValueError('invalid sunnypilot model command')
        control.flush()
      # Device buffers may still reference the mapping until process exit; don't close it early.
      os._exit(0)


if __name__ == '__main__':
  try:
    main()
  except BaseException:
    traceback.print_exc(file=sys.stderr)
    sys.stderr.flush()
    os._exit(1)
