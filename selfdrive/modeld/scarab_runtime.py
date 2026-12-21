#!/usr/bin/env python3
"""Pinned tinygrad runtime for the built-in Chronos 1.1 driving model.

Chronos 1.1 uses the pinned tinygrad from the Scarab branch (tinygrad_scarab/, see README_OPENPILOT.md).
Only modeld and its build step use it. Driver monitoring keeps the legacy
tinygrad_repo runtime in its own process, so both versions never share an
interpreter.

This module must stay importable without tinygrad: SCons, the manager's
preimport and the device preflight load it before the runtime is selected.
"""
import argparse
import base64
import hashlib
import io
import os
import pickle
import re
import subprocess
import sys
import sysconfig
from pathlib import Path

REVISION = 'ec91b74b5b6b0fc924b72d3f27689679ca2438b9'
MODELD_DIR = Path(__file__).resolve().parent
BASEDIR = MODELD_DIR.parents[1]
RUNTIME_DIR = BASEDIR / 'tinygrad_scarab'
COMPILER_DIR = RUNTIME_DIR / 'examples' / 'openpilot'
MODELS_DIR = MODELD_DIR / 'models'

ONNX_PATH = MODELS_DIR / 'chronos_1_1.onnx'
ONNX_SHA256 = 'cb378ef6182cc184bce539bd3868f4e4cf537e90d7520b3be58919e6cf4f3de1'
MODEL_PKL = MODELS_DIR / 'chronos_1_1_tinygrad.pkl'
MODEL_INPUT_SIZE = (512, 256)  # MEDMODEL_INPUT_SIZE
OUTPUT_COUNT = 2580
CHECKPOINT = '01ffae4b-74e3-f516-6336-fdfaccdeadb7/101'
ONNX_SIZE = 89835686
PART_SIZE = 6 * 1024 * 1024
PART_COUNT = (ONNX_SIZE + PART_SIZE - 1) // PART_SIZE

# Upstream openpilot's compiler flags for these weights. JIT_BATCH_SIZE=0 and
# OPENPILOT_HACKS only matter while compiling; the runtime only needs DEV.
QCOM_COMPILE_FLAGS = {'DEV': 'QCOM', 'IMAGE': '1', 'FLOAT16': '1', 'NOLOCALS': '1', 'JIT_BATCH_SIZE': '0', 'OPENPILOT_HACKS': '1'}
PC_COMPILE_FLAGS = {'DEV': 'CPU:LLVM'}

# The directories tinygrad's DLL.findlib searches itself (plus /usr/lib/<multiarch>).
# The vendor directories cover AGNOS releases that keep the Adreno compiler
# outside the standard library path.
_MULTIARCH = sysconfig.get_config_var('MULTIARCH')
STANDARD_LIB_DIRS = ('/usr/lib64', '/usr/lib', '/usr/local/lib', '/lib', '/lib64') + ((f'/lib/{_MULTIARCH}', f'/usr/lib/{_MULTIARCH}') if _MULTIARCH else ())
VENDOR_LIB_DIRS = ('/system/vendor/lib64', '/vendor/lib64', '/system/lib64', '/usr/lib/aarch64-linux-gnu/vendor')
LLVM_NAMES = tuple(f'LLVM-{v}' for v in range(21, 13, -1)) + ('LLVM',)


def warp_pkl_path(cam_w: int, cam_h: int) -> Path:
  return MODELS_DIR / f'chronos_1_1_warp_{cam_w}x{cam_h}_tinygrad.pkl'


def light_pkl_path(cam_w: int, cam_h: int) -> Path:
  return MODELS_DIR / f'chronos_1_1_light_{cam_w}x{cam_h}_tinygrad.pkl'


def is_qcom() -> bool:
  # same check as openpilot.system.hardware.TICI, without importing the hardware layer
  return os.path.isfile('/TICI')


def _elf(path: Path) -> bool:
  try:
    with open(path, 'rb') as f:
      return f.read(4) == b'\x7fELF'
  except OSError:
    return False


def find_library(name: str, dirs) -> str | None:
  """Same file rule as tinygrad's DLL.findlib: lib<name>.so[.N...] that is an ELF file."""
  pattern = re.compile(f'lib{re.escape(name)}\\.so[.0-9]*')
  for d in dirs:
    p = Path(d)
    if not p.is_dir():
      continue
    try:
      entries = sorted(p.iterdir())
    except OSError:
      continue
    for entry in entries:
      if pattern.fullmatch(entry.name) and entry.is_file() and _elf(entry):
        return str(entry)
  return None


def find_llvm(environ=None) -> str | None:
  """The host libLLVM tinygrad's CPU:LLVM backend would load, in tinygrad's order of preference."""
  environ = os.environ if environ is None else environ
  dirs = [d for d in environ.get('LD_LIBRARY_PATH', '').split(os.pathsep) if d] + list(STANDARD_LIB_DIRS)
  return next((lib for n in LLVM_NAMES if (lib := find_library(n, dirs))), None)


def library_env(qcom: bool, environ=None) -> dict[str, str]:
  """Pin the device libraries tinygrad loads, before it is imported."""
  environ = os.environ if environ is None else environ
  env: dict[str, str] = {}
  if not qcom:
    return env
  ld_dirs = [d for d in environ.get('LD_LIBRARY_PATH', '').split(os.pathsep) if d]
  if not environ.get('LLVM_QCOM_PATH'):
    lib = find_library('llvm-qcom', ld_dirs + list(STANDARD_LIB_DIRS) + list(VENDOR_LIB_DIRS))
    if lib is not None:
      env['LLVM_QCOM_PATH'] = lib
  # HCQ builds its command queues with the host CPU backend (CPU:LLVM upstream).
  # Pin the libLLVM found here, or fall back to the clang binary when there is none.
  if not environ.get('HCQ_RUNTIME_DEV') and not environ.get('LLVM_PATH'):
    if (llvm := find_llvm(environ)) is not None:
      env['LLVM_PATH'] = llvm
    else:
      env['HCQ_RUNTIME_DEV'] = 'CPU:CLANG'
  return env


def runtime_env(qcom: bool, environ=None) -> dict[str, str]:
  return {'DEV': 'QCOM' if qcom else PC_COMPILE_FLAGS['DEV']} | library_env(qcom, environ)


def compile_env(qcom: bool, environ=None) -> dict[str, str]:
  environ = dict(os.environ if environ is None else environ)
  flags = QCOM_COMPILE_FLAGS if qcom else PC_COMPILE_FLAGS
  pythonpath = os.pathsep.join([str(RUNTIME_DIR)] + [p for p in environ.get('PYTHONPATH', '').split(os.pathsep) if p])
  return environ | flags | library_env(qcom, environ) | {'PYTHONPATH': pythonpath}


def loaded_tinygrad() -> list[str]:
  return sorted(m for m in sys.modules if m == 'tinygrad' or m.startswith('tinygrad.'))


def activate(qcom: bool | None = None) -> Path:
  """Select the pinned runtime for this interpreter. Call before importing tinygrad."""
  if loaded := loaded_tinygrad():
    raise RuntimeError(f'Chronos 1.1 runtime must be selected before tinygrad is imported (loaded: {loaded[:3]})')
  if not (RUNTIME_DIR / 'tinygrad' / '__init__.py').is_file():
    raise FileNotFoundError(f'missing Chronos 1.1 tinygrad runtime at {RUNTIME_DIR}')
  qcom = is_qcom() if qcom is None else qcom
  os.environ.update(runtime_env(qcom))
  sys.path.insert(0, str(RUNTIME_DIR))
  import tinygrad
  if not Path(tinygrad.__file__).resolve().is_relative_to(RUNTIME_DIR):
    raise RuntimeError(f'wrong tinygrad imported: {tinygrad.__file__}')
  return RUNTIME_DIR


class _SliceUnpickler(pickle.Unpickler):
  def find_class(self, module, name):
    if (module, name) == ('builtins', 'slice'):
      return slice
    raise pickle.UnpicklingError(f'output_slices may only contain slices, found {module}.{name}')


def decode_output_slices(encoded: str) -> dict[str, slice]:
  """Decode the ONNX output_slices metadata, allowing nothing but builtins.slice."""
  slices = _SliceUnpickler(io.BytesIO(base64.b64decode(encoded))).load()
  if not isinstance(slices, dict) or not all(isinstance(k, str) and isinstance(v, slice) and
                                               all(x is None or type(x) is int for x in (v.start, v.stop, v.step))
                                               for k, v in slices.items()):
    raise ValueError('malformed output_slices metadata')
  return slices


def sha256(path: Path) -> str:
  with open(path, 'rb') as f:
    return hashlib.file_digest(f, 'sha256').hexdigest()


def check_onnx(path: Path) -> None:
  if path.stat().st_size != ONNX_SIZE:
    raise ValueError(f'{path} is not the Chronos 1.1 model (size {path.stat().st_size}); is it a git LFS pointer?')
  if (digest := sha256(path)) != ONNX_SHA256:
    raise ValueError(f'{path} sha256 {digest} does not match Chronos 1.1 {ONNX_SHA256}')


def model_parts(path: Path = ONNX_PATH) -> list[Path]:
  return [path.with_name(path.name + '.parts') / f'{i:02d}' for i in range(PART_COUNT)]


def assemble_model(path: Path = ONNX_PATH) -> None:
  """Rebuild the original ONNX from tracked binary parts, checking it before publication."""
  import tempfile

  with tempfile.NamedTemporaryFile(dir=path.parent, prefix=path.name + '.', delete=False) as out:
    tmp = Path(out.name)
  try:
    with tmp.open('wb') as dst:
      for i, part in enumerate(model_parts(path)):
        expected = min(PART_SIZE, ONNX_SIZE - i * PART_SIZE)
        if part.stat().st_size != expected:
          raise ValueError(f'{part}: expected {expected} bytes')
        with part.open('rb') as src:
          while block := src.read(1024 * 1024):
            dst.write(block)
    check_onnx(tmp)
    os.replace(tmp, path)
  finally:
    tmp.unlink(missing_ok=True)


def ensure_model() -> None:
  if not ONNX_PATH.is_file() or ONNX_PATH.stat().st_size != ONNX_SIZE or sha256(ONNX_PATH) != ONNX_SHA256:
    assemble_model()


def _run(cmd: list[str], qcom: bool, cwd: Path) -> None:
  # cwd: compile_onnx.py keeps the weights in a temporary file in the current directory
  env = compile_env(qcom)
  shown = list(QCOM_COMPILE_FLAGS if qcom else PC_COMPILE_FLAGS) + sorted(library_env(qcom))
  print(' '.join(f'{k}={env[k]}' for k in shown), ' '.join(cmd), flush=True)
  if qcom and hasattr(os, 'sched_setaffinity'):
    # build on all cores, like upstream's `taskset -c 0-7`
    preexec = lambda: os.sched_setaffinity(0, range(os.cpu_count() or 8))  # noqa: E731
  else:
    preexec = None
  subprocess.run(cmd, env=env, check=True, preexec_fn=preexec, cwd=cwd)


def compile_model(onnx: Path, output: Path, qcom: bool, benchmark_runs: int = 1) -> None:
  check_onnx(onnx)
  output.parent.mkdir(parents=True, exist_ok=True)
  tmp = output.with_name(output.name + '.tmp')
  tmp.unlink(missing_ok=True)
  # compile_onnx.py checks the captured JIT, a changed input and the saved artifact itself
  _run([sys.executable, str(COMPILER_DIR / 'compile_onnx.py'), str(onnx), str(tmp), '--out-of-band',
        '--benchmark-runs', str(benchmark_runs)], qcom, output.parent)
  os.replace(tmp, output)


def warp_frame_arg(cam_w: int, cam_h: int) -> str:
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
  return f'{cam_w},{cam_h},{stride},{y_height},{uv_height},{stride * (y_height + uv_height)}'


def compile_warp(cam_w: int, cam_h: int, output: Path, qcom: bool, benchmark_runs: int = 1, light: bool = False) -> None:
  output.parent.mkdir(parents=True, exist_ok=True)
  tmp = output.with_name(output.name + '.tmp')
  tmp.unlink(missing_ok=True)
  model_w, model_h = MODEL_INPUT_SIZE
  _run([sys.executable, str(COMPILER_DIR / 'compile_warp.py'), '--frame', warp_frame_arg(cam_w, cam_h),
        '--warp-to', f'{model_w}x{model_h}', '--layout', 'yuv420', '--frames', '1' if light else '2',
        '--benchmark-runs', str(benchmark_runs), '--output', str(tmp)], qcom, output.parent)
  os.replace(tmp, output)


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument('--pc', action='store_true', help='compile for the CPU backend even on a comma device')
  sub = parser.add_subparsers(dest='cmd', required=True)
  m = sub.add_parser('model')
  m.add_argument('--onnx', type=Path, default=ONNX_PATH)
  m.add_argument('--output', type=Path, default=MODEL_PKL)
  w = sub.add_parser('warp')
  w.add_argument('--camera', required=True, help='WIDTHxHEIGHT')
  w.add_argument('--output', type=Path)
  w.add_argument('--light', action='store_true')
  sub.add_parser('assemble')
  sub.add_parser('env')
  args = parser.parse_args()
  qcom = is_qcom() and not args.pc
  if args.cmd == 'assemble':
    assemble_model()
  elif args.cmd == 'model':
    compile_model(args.onnx, args.output, qcom)
  elif args.cmd == 'warp':
    cam_w, cam_h = map(int, args.camera.lower().split('x'))
    path = light_pkl_path if args.light else warp_pkl_path
    compile_warp(cam_w, cam_h, args.output or path(cam_w, cam_h), qcom, light=args.light)
  else:
    for k, v in sorted((runtime_env(qcom)).items()):
      print(f'{k}={v}')


if __name__ == '__main__':
  main()
