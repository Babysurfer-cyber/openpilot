#!/usr/bin/env python3
"""Compile and run the built-in Chronos 1.1 model outside openpilot (preflight check).

Run it from a checkout of this branch. On a comma device run it while the car
is off (offroad), before switching to the branch:

  python3 selfdrive/modeld/scarab_check.py            # QCOM on a comma device, CPU:LLVM elsewhere
  python3 selfdrive/modeld/scarab_check.py --pc       # CPU:LLVM even on a comma device

It assembles the bundled weights in models/ and writes compiled files to --out. It does not read or write openpilot params,
/data/openpilot or /data/models, and it starts no openpilot process.
The compile steps are the ones SCons runs (scarab_runtime.py), and they run the
model on the target device themselves. The runtime steps then drive the same
ChronosModelState that modeld uses with synthetic camera frames.
"""
import argparse
import gc
import os
import platform
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if __name__ == '__main__':
  # use this checkout, not the installed openpilot that PYTHONPATH may point at
  sys.path.insert(0, str(REPO))

FRAME_BUDGET_S = 0.05  # 20 Hz
CAMERAS = {'1928x1208': (1928, 1208), '1344x760': (1344, 760)}  # _ar_ox_fisheye, _os_fisheye


class Report:
  def __init__(self):
    self.failed: list[str] = []
    self.warned: list[str] = []

  def ok(self, msg: str) -> None:
    print(f'[OK]   {msg}', flush=True)

  def info(self, msg: str) -> None:
    print(f'[INFO] {msg}', flush=True)

  def warn(self, msg: str) -> None:
    self.warned.append(msg)
    print(f'[WARN] {msg}', flush=True)

  def fail(self, msg: str) -> None:
    self.failed.append(msg)
    print(f'[FAIL] {msg}', flush=True)

  def check(self, cond: bool, ok_msg: str, fail_msg: str) -> bool:
    (self.ok if cond else self.fail)(ok_msg if cond else fail_msg)
    return cond


def verify_manifest(runtime_dir: Path) -> tuple[int, list[str]]:
  import hashlib
  bad = []
  lines = (runtime_dir / 'SHA256SUMS').read_text().splitlines()
  for line in lines:
    digest, name = line.split(maxsplit=1)
    path = runtime_dir / name.lstrip('*')
    try:
      with open(path, 'rb') as f:
        if hashlib.file_digest(f, 'sha256').hexdigest() != digest:
          bad.append(name)
    except OSError:
      bad.append(name)
  return len(lines), bad


def check_environment(rep: Report, rt, qcom: bool) -> None:
  import openpilot.selfdrive.modeld.scarab_runtime as resolved
  rep.check(Path(resolved.__file__).resolve() == Path(rt.__file__).resolve() and rt.BASEDIR == REPO,
            f'openpilot package resolves to this checkout ({REPO})',
            f'openpilot package resolves to {Path(resolved.__file__).resolve()}, not {REPO}')
  rep.check(sys.version_info >= (3, 11), f'Python {platform.python_version()}', f'Python {platform.python_version()} is older than 3.11')
  rep.info(f'machine {platform.machine()}, comma device: {rt.is_qcom()}, target: {"QCOM" if qcom else "CPU:LLVM"}')
  for f in ('/VERSION', '/etc/agnos_version'):
    if os.path.isfile(f):
      rep.info(f'{f}: {Path(f).read_text().strip()[:40]}')
  if qcom:
    ld_dirs = [d for d in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep) if d]
    qcom_lib = os.environ.get('LLVM_QCOM_PATH') or rt.find_library('llvm-qcom', ld_dirs + list(rt.STANDARD_LIB_DIRS) + list(rt.VENDOR_LIB_DIRS))
    rep.check(qcom_lib is not None, f'Adreno compiler library: {qcom_lib}', 'libllvm-qcom.so not found (set LLVM_QCOM_PATH to its path)')
    rep.info(f'host LLVM library: {rt.find_llvm() or "not found, HCQ queues use CPU:CLANG"}')
  for k, v in sorted(rt.runtime_env(qcom).items()):
    rep.info(f'runtime env {k}={v}')

  count, bad = verify_manifest(rt.RUNTIME_DIR)
  rep.check(not bad, f'tinygrad_scarab matches tinygrad {rt.REVISION[:8]} ({count} files)', f'tinygrad_scarab differs from the manifest: {bad[:5]}')
  try:
    rt.ensure_model()
    rt.check_onnx(rt.ONNX_PATH)
    rep.ok(f'{rt.ONNX_PATH.name} sha256 {rt.ONNX_SHA256[:12]}')
  except (OSError, ValueError) as e:
    rep.fail(str(e))


def compile_all(rep: Report, rt, out: Path, qcom: bool, cameras: list[tuple[int, int]]) -> bool:
  import subprocess
  out.mkdir(parents=True, exist_ok=True)
  steps = [('model', lambda: rt.compile_model(rt.ONNX_PATH, out / rt.MODEL_PKL.name, qcom))]
  steps += [(f'warp {w}x{h}', lambda w=w, h=h: rt.compile_warp(w, h, out / rt.warp_pkl_path(w, h).name, qcom)) for w, h in cameras]
  steps += [(f'light {w}x{h}', lambda w=w, h=h: rt.compile_warp(w, h, out / rt.light_pkl_path(w, h).name, qcom, light=True))
            for w, h in cameras]
  for name, step in steps:
    st = time.monotonic()
    try:
      step()
    except (subprocess.CalledProcessError, OSError, ValueError) as e:
      rep.fail(f'compile {name}: {e}')
      return False
    rep.ok(f'compile {name} ({time.monotonic() - st:.0f} s)')
  return True


def synthetic_inputs(rng, model, cam_w: int, cam_h: int, i: int):
  import numpy as np
  frames = {k: rng.integers(0, 256, model.frame_copy_size, dtype=np.uint8) for k in model.vision_input_names}
  # model pixel -> camera pixel, a little different every frame
  scale = np.diag([cam_w / 512, cam_h / 256, 1.0]).astype(np.float32)
  transforms = {k: (scale + rng.normal(0, 0.01, (3, 3)) * np.array([[1, 1, 8], [1, 1, 8], [0, 0, 0]])).astype(np.float32)
                for k in (*model.vision_input_names, 'light')}
  desire = np.zeros(8, dtype=np.float32)
  if i % 40 in (10, 11, 12):
    desire[3 + (i // 40) % 2] = 1  # lane change left/right pulses
  inputs = {'desire_pulse': desire,
            'traffic_convention': np.array([1, 0], dtype=np.float32),
            'action_t': np.array([0.3 + 0.1 * (i % 3), 0.35], dtype=np.float32)}
  return frames, transforms, inputs


def run_frames(model, cam_w: int, cam_h: int, n: int, seed: int):
  import numpy as np
  from openpilot.selfdrive.modeld.scarab_model import _Frames
  rng = np.random.default_rng(seed)
  outs, times = [], []
  for i in range(n):
    frames, transforms, inputs = synthetic_inputs(rng, model, cam_w, cam_h, i)
    st = time.perf_counter()
    out = model.run(_Frames(frames), transforms, inputs, raw_pred=True)
    times.append(time.perf_counter() - st)
    outs.append(out)
  return outs, times


def check_outputs(rep: Report, outs) -> None:
  import numpy as np
  from openpilot.selfdrive.modeld.constants import ModelConstants
  first = outs[0]
  expected = {'plan': (1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), 'plan_stds': (1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH),
              'lane_lines': (1, 4, ModelConstants.IDX_N, 2), 'lane_lines_prob': (1, 8), 'road_edges': (1, 2, ModelConstants.IDX_N, 2),
              'lead': (1, 3, 6, 4), 'lead_prob': (1, 3), 'meta': (1, 55), 'desire_state': (1, 8), 'desire_pred': (1, 4, 8),
              'pose': (1, 6), 'pose_stds': (1, 6), 'wide_from_device_euler': (1, 3), 'road_transform': (1, 6),
              'action': (1, 4)}  # raw; modeld reads [0, 0] and [0, 1] like upstream
  shapes = {k: tuple(first[k].shape) for k in expected if k in first}
  rep.check(shapes == expected, 'output names and shapes match modeld and fill_model_msg',
            f'output shapes differ: {[(k, shapes.get(k), v) for k, v in expected.items() if shapes.get(k) != v]}')
  finite = all(np.isfinite(v).all() for o in outs for v in o.values() if isinstance(v, np.ndarray))
  rep.check(finite, 'all outputs are finite', 'NaN or inf in the model outputs')
  probs_ok = all(0 <= o['lead_prob'].min() and o['lead_prob'].max() <= 1 and abs(o['desire_state'].sum() - 1) < 1e-3 for o in outs)
  rep.check(probs_ok, 'probabilities are in range (lead_prob, desire_state)', 'probabilities out of range')
  changed = not np.array_equal(outs[0]['raw_pred'], outs[-1]['raw_pred'])
  rep.check(changed, 'outputs change with the input frames', 'outputs did not change between frames')


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument('--pc', action='store_true', help='use the CPU:LLVM backend even on a comma device')
  parser.add_argument('--out', type=Path, default=REPO / '.scarab_check', help='directory for the compiled artifacts')
  parser.add_argument('--skip-compile', action='store_true', help='reuse the artifacts already in --out')
  parser.add_argument('--camera', choices=sorted(CAMERAS), default='1928x1208', help='road camera size to run (both warps are compiled)')
  parser.add_argument('--frames', type=int, default=200, help='synthetic frames for the timing run')
  parser.add_argument('--realtime', action='store_true', help='run on core 7 with SCHED_FIFO 54 like modeld (needs root)')
  args = parser.parse_args()

  from openpilot.selfdrive.modeld import scarab_runtime as rt
  qcom = rt.is_qcom() and not args.pc
  rep = Report()
  print(f'== Chronos 1.1 check ({rt.REVISION[:8]}), artifacts in {args.out}', flush=True)
  check_environment(rep, rt, qcom)
  if rep.failed:
    return finish(rep)

  if not args.skip_compile and not compile_all(rep, rt, args.out, qcom, list(CAMERAS.values())):
    return finish(rep)

  # this process selects the pinned runtime exactly like modeld does
  rt.activate(qcom)
  import tinygrad
  from tinygrad import Device
  from openpilot.selfdrive.modeld.scarab_model import ChronosModelState
  rep.ok(f'tinygrad {Path(tinygrad.__file__).parent} on {Device.DEFAULT}')

  if args.realtime:
    try:
      os.sched_setaffinity(0, {7})
      os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(54))
      rep.info('running on core 7, SCHED_FIFO 54')
    except (OSError, AttributeError) as e:
      rep.warn(f'--realtime not applied: {e}')

  cam_w, cam_h = CAMERAS[args.camera]
  st = time.monotonic()
  model = ChronosModelState(cam_w, cam_h, model_pkl=args.out / rt.MODEL_PKL.name, warp_pkl=args.out / rt.warp_pkl_path(cam_w, cam_h).name)
  model.warmup()
  separate = all(model.input_queues[key]._buffer() is not model.outputs[out]._buffer() for key, out in model.state_pairs.items())
  rep.check(separate and len(model.state_pairs) == 7, 'seven independent recurrent buffer pairs', 'invalid recurrent state buffers')
  rep.ok(f'model {model.model_checkpoint} loaded and warmed up in {time.monotonic() - st:.1f} s ({args.camera})')

  import numpy as np
  outs, times = run_frames(model, cam_w, cam_h, max(args.frames, 2), seed=1)
  check_outputs(rep, outs)
  t = np.array(times[5:] if len(times) > 10 else times) * 1e3
  over = int((t > FRAME_BUDGET_S * 1e3).sum())
  stats = f'mean {t.mean():.1f} ms, p50 {np.percentile(t, 50):.1f}, p95 {np.percentile(t, 95):.1f}, max {t.max():.1f}'
  rep.info(f'run() over {len(t)} frames: {stats}, over {FRAME_BUDGET_S * 1e3:.0f} ms: {over}')
  if qcom:
    if np.percentile(t, 50) > FRAME_BUDGET_S * 1e3:
      rep.fail(f'median frame time {np.percentile(t, 50):.1f} ms exceeds the 20 Hz budget')
    elif np.percentile(t, 95) > FRAME_BUDGET_S * 1e3:
      rep.warn(f'p95 frame time {np.percentile(t, 95):.1f} ms exceeds the 20 Hz budget')
    else:
      rep.ok('frame time within the 20 Hz budget')

  # the recurrent state lives on the device: reset() must bring the model back to the same start
  n = min(30, len(outs))
  model.reset()
  again, _ = run_frames(model, cam_w, cam_h, n, seed=1)
  diff = max(float(np.abs(a['raw_pred'] - b['raw_pred']).max()) for a, b in zip(outs[:n], again, strict=True))
  rep.check(diff < 1e-3, f'reset() then the same {n} frames gives the same outputs (max diff {diff:.2e})',
            f'outputs after reset() differ by {diff:.3e}')

  del model, outs, again
  gc.collect()
  return finish(rep)


def finish(rep: Report) -> int:
  for w in rep.warned:
    print(f'warning: {w}')
  print('CHRONOS CHECK:', 'FAIL' if rep.failed else 'PASS', flush=True)
  return 1 if rep.failed else 0


if __name__ == '__main__':
  sys.exit(main())
