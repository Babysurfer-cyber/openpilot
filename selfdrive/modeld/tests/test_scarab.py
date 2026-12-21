"""Tests for the built-in Chronos 1.1 driving model path.

Anything that imports tinygrad runs in a subprocess: the pinned runtime
(tinygrad_scarab/) and the legacy tinygrad_repo must never share an interpreter.
Set CHRONOS_E2E=1 to also compile and run the model on the CPU (a few minutes).
"""
import ast
import base64
import collections
import json
import os
import pickle
import subprocess
import sys
from pathlib import Path
from textwrap import dedent

import numpy as np
import pytest

from openpilot.selfdrive.modeld import scarab_runtime as rt
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.scarab_check import verify_manifest

REPO = rt.BASEDIR
MODELD_DIR = rt.MODELD_DIR


def run_python(code: str, timeout: int = 300) -> subprocess.CompletedProcess:
  env = {k: v for k, v in os.environ.items() if k not in ('DEV', 'LLVM_QCOM_PATH', 'HCQ_RUNTIME_DEV')}
  # the repository root holds a `tinygrad` link to the legacy runtime: put it first, like the device does
  env['PYTHONPATH'] = str(REPO)
  return subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True, timeout=timeout, cwd=REPO)


def encode(obj) -> str:
  return base64.b64encode(pickle.dumps(obj)).decode()


# *** vendored runtime and model file ***

def test_vendored_runtime_matches_manifest():
  count, bad = verify_manifest(rt.RUNTIME_DIR)
  assert count > 200
  assert bad == []


def test_vendored_runtime_revision_documented():
  assert rt.REVISION in (rt.RUNTIME_DIR / 'README_OPENPILOT.md').read_text()


@pytest.fixture(scope='module')
def chronos_weights():
  rt.ensure_model()
  return rt.ONNX_PATH


def test_onnx_is_chronos_1_1(chronos_weights):
  rt.check_onnx(chronos_weights)


def test_split_models_removed():
  for name in ('driving_vision.onnx', 'driving_policy.onnx', 'big_driving_vision.onnx', 'big_driving_policy.onnx'):
    assert not (rt.MODELS_DIR / name).exists()


# *** output_slices metadata ***

def test_decode_output_slices():
  slices = {'plan': slice(0, 4955), 'pad': slice(5000, None, None)}
  assert rt.decode_output_slices(encode(slices)) == slices


def test_decode_output_slices_refuses_other_globals():
  with pytest.raises(pickle.UnpicklingError):
    rt.decode_output_slices(encode({'plan': collections.OrderedDict()}))
  with pytest.raises(pickle.UnpicklingError):
    rt.decode_output_slices(encode({'plan': os.getcwd}))


@pytest.mark.parametrize('bad', [{'plan': 3}, {'plan': slice(0.5, 2)}, {1: slice(0, 2)}, [slice(0, 2)]])
def test_decode_output_slices_refuses_malformed(bad):
  with pytest.raises(ValueError):
    rt.decode_output_slices(encode(bad))


# *** device library discovery ***

def make_lib(path: Path, elf: bool = True) -> Path:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes((b'\x7fELF' if elf else b'INPUT') + b'\0' * 16)
  return path


@pytest.fixture
def lib_dirs(tmp_path, monkeypatch):
  std, vendor = tmp_path / 'usr_lib', tmp_path / 'vendor_lib64'
  monkeypatch.setattr(rt, 'STANDARD_LIB_DIRS', (str(std),))
  monkeypatch.setattr(rt, 'VENDOR_LIB_DIRS', (str(vendor),))
  return std, vendor


def test_library_env_pc_is_empty(lib_dirs):
  assert rt.library_env(False, {}) == {}
  assert rt.runtime_env(False, {}) == {'DEV': 'CPU:LLVM'}


def test_library_env_finds_vendor_compiler(lib_dirs):
  std, vendor = lib_dirs
  lib = make_lib(vendor / 'libllvm-qcom.so')
  make_lib(std / 'libLLVM-18.so.1')
  assert rt.library_env(True, {}) == {'LLVM_QCOM_PATH': str(lib), 'LLVM_PATH': str(std / 'libLLVM-18.so.1')}
  assert rt.runtime_env(True, {})['DEV'] == 'QCOM'


def test_library_env_without_host_llvm_uses_clang(lib_dirs):
  std, vendor = lib_dirs
  make_lib(std / 'libllvm-qcom.so')
  make_lib(std / 'libLLVM.so', elf=False)  # a linker script is not a library
  env = rt.library_env(True, {})
  assert env['HCQ_RUNTIME_DEV'] == 'CPU:CLANG'
  # tinygrad finds a library in the standard directories itself; the path is still pinned
  assert env['LLVM_QCOM_PATH'] == str(std / 'libllvm-qcom.so')


def test_library_env_keeps_user_settings(lib_dirs):
  _, vendor = lib_dirs
  make_lib(vendor / 'libllvm-qcom.so')
  assert rt.library_env(True, {'LLVM_QCOM_PATH': '/x/libllvm-qcom.so', 'HCQ_RUNTIME_DEV': 'CPU:LLVM'}) == {}


def test_library_env_searches_ld_library_path(lib_dirs, tmp_path):
  lib = make_lib(tmp_path / 'ld' / 'libllvm-qcom.so.1')
  make_lib(tmp_path / 'ld' / 'libLLVM-21.so')
  assert rt.library_env(True, {'LD_LIBRARY_PATH': str(tmp_path / 'ld')}) == {'LLVM_QCOM_PATH': str(lib), 'LLVM_PATH': str(tmp_path / 'ld' / 'libLLVM-21.so')}


def test_find_llvm_prefers_newest(lib_dirs):
  std, _ = lib_dirs
  make_lib(std / 'libLLVM-17.so')
  make_lib(std / 'libLLVM-20.so')
  make_lib(std / 'libLLVM.so.18.1')
  assert rt.find_llvm({}) == str(std / 'libLLVM-20.so')


def test_standard_dirs_match_tinygrad():
  import sysconfig
  multiarch = sysconfig.get_config_var('MULTIARCH')
  for d in ('/usr/lib64', '/usr/lib', '/usr/local/lib', '/lib', '/lib64') + ((f'/lib/{multiarch}',) if multiarch else ()):
    assert d in rt.STANDARD_LIB_DIRS


def test_compile_env_puts_pinned_runtime_first():
  env = rt.compile_env(True, {'PYTHONPATH': '/data/openpilot', 'PATH': '/usr/bin'})
  assert env['PYTHONPATH'].split(os.pathsep) == [str(rt.RUNTIME_DIR), '/data/openpilot']
  for k, v in rt.QCOM_COMPILE_FLAGS.items():
    assert env[k] == v
  assert rt.compile_env(False, {})['DEV'] == 'CPU:LLVM'


def test_artifact_paths():
  assert rt.MODEL_PKL.name == 'chronos_1_1_tinygrad.pkl'
  assert rt.light_pkl_path(1928, 1208).name == 'chronos_1_1_light_1928x1208_tinygrad.pkl'
  assert rt.warp_pkl_path(1928, 1208).name == 'chronos_1_1_warp_1928x1208_tinygrad.pkl'


# *** runtime isolation ***

def test_modeld_does_not_import_tinygrad_at_module_level():
  # the manager imports every process module before forking it
  for name in ('modeld.py', 'scarab_runtime.py', 'scarab_check.py'):
    tree = ast.parse((MODELD_DIR / name).read_text())
    for node in tree.body:
      mods = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ''] if isinstance(node, ast.ImportFrom) else []
      assert not any(m.split('.')[0] == 'tinygrad' or m.endswith('scarab_model') for m in mods), (name, mods)


def test_scarab_runtime_import_loads_no_tinygrad():
  r = run_python(dedent("""
    import sys
    from openpilot.selfdrive.modeld import scarab_runtime
    print(sorted(m for m in sys.modules if m.startswith('tinygrad')))
  """))
  assert r.returncode == 0, r.stderr
  assert r.stdout.strip() == '[]'


def test_activate_selects_pinned_runtime():
  r = run_python(dedent("""
    from openpilot.selfdrive.modeld import scarab_runtime as rt
    rt.activate(qcom=False)
    import os, tinygrad
    print(tinygrad.__file__)
    print(os.environ['DEV'])
  """))
  assert r.returncode == 0, r.stderr
  path, dev = r.stdout.split()
  assert Path(path).resolve().is_relative_to(rt.RUNTIME_DIR)
  assert dev == 'CPU:LLVM'


@pytest.mark.skipif(not (REPO / 'tinygrad_repo' / 'tinygrad' / '__init__.py').is_file(), reason='legacy tinygrad_repo not checked out')
def test_activate_refuses_after_legacy_import():
  r = run_python(dedent("""
    import tinygrad
    from openpilot.selfdrive.modeld import scarab_runtime as rt
    rt.activate(qcom=False)
  """))
  assert r.returncode != 0
  assert 'must be selected before tinygrad is imported' in r.stderr


# *** outputs ***

@pytest.fixture(scope='module')
def output_slices(chronos_weights):
  # read the ONNX metadata with the pinned runtime's parser, as compile_onnx.py does
  r = run_python(dedent("""
    import json
    from openpilot.selfdrive.modeld import scarab_runtime as rt
    rt.activate(qcom=False)
    from examples.openpilot.compile_onnx import onnx_metadata
    metadata, shapes = onnx_metadata(str(rt.ONNX_PATH))
    print(json.dumps({'slices': metadata['output_slices'], 'shape': list(shapes['outputs']),
                      'checkpoint': metadata.get('model_checkpoint', '')}))
  """))
  assert r.returncode == 0, r.stderr
  meta = json.loads(r.stdout.strip().splitlines()[-1])
  assert meta['shape'] == [1, rt.OUTPUT_COUNT]
  assert meta['checkpoint'] == rt.CHECKPOINT
  return rt.decode_output_slices(meta['slices'])


def parsed_outputs(output_slices, seed=0):
  raw = np.random.default_rng(seed).normal(0, 1, rt.OUTPUT_COUNT).astype(np.float32)
  return Parser().parse_supercombo_outputs({k: raw[np.newaxis, v] for k, v in output_slices.items()})


def test_output_slices_cover_vector(output_slices):
  covered = np.zeros(rt.OUTPUT_COUNT, dtype=int)
  for s in output_slices.values():
    covered[s] += 1
  assert (covered == 1).all()
  assert {'plan', 'lane_lines', 'lead', 'meta', 'desire_state', 'action', 'pose', 'road_transform', 'wide_from_device_euler'} <= set(output_slices)


def test_parse_supercombo_outputs_shapes(output_slices):
  outs = parsed_outputs(output_slices)
  assert outs['plan'].shape == (1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH)
  assert outs['plan_stds'].shape == outs['plan'].shape
  assert outs['desire_state'].shape == (1, ModelConstants.DESIRE_PRED_WIDTH)
  assert abs(outs['desire_state'].sum() - 1) < 1e-5
  assert outs['action'].shape == (1, 4)  # unparsed; modeld reads [0, 0] (lateral accel) and [0, 1] (accel)
  assert outs['lane_lines'].shape[1:] == (ModelConstants.NUM_LANE_LINES, ModelConstants.IDX_N, ModelConstants.LANE_LINES_WIDTH)
  assert outs['lead'].shape[1] == ModelConstants.LEAD_MHP_SELECTION
  assert all(np.isfinite(v).all() for v in outs.values())


def test_parse_matches_split_parsers(output_slices):
  # every head parses exactly as it did when vision and policy were separate graphs
  raw = np.random.default_rng(1).normal(0, 1, rt.OUTPUT_COUNT).astype(np.float32)
  sliced = lambda keys: {k: raw[np.newaxis, v].copy() for k, v in output_slices.items() if k in keys}  # noqa: E731
  combined = Parser().parse_supercombo_outputs(sliced(output_slices))
  policy_heads = {'plan', 'desire_state'}
  vision = Parser().parse_vision_outputs(sliced(set(output_slices) - policy_heads))
  policy = Parser().parse_policy_outputs(sliced(policy_heads))
  for k, v in (vision | policy).items():
    np.testing.assert_array_equal(combined[k], v, err_msg=k)
  assert {'lane_lines', 'road_edges', 'lead', 'lead_prob', 'pose', 'meta', 'desire_pred', 'plan', 'plan_stds', 'desire_state'} <= set(vision | policy)


def test_fill_model_msg_accepts_outputs(output_slices):
  from cereal import log
  from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg, fill_pose_msg
  outs = parsed_outputs(output_slices, seed=2)
  outs['raw_pred'] = np.zeros(rt.OUTPUT_COUNT, dtype=np.float32)
  base, extended, pose = (log.Event.new_message(), log.Event.new_message(), log.Event.new_message())
  base.init('drivingModelData')
  extended.init('modelV2')
  pose.init('cameraOdometry')
  action = log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0.1, shouldStop=False, desiredVelocity=10.0)
  fill_model_msg(base, extended, outs, action, PublishState(), 1, 1, 1, 0.0, 0, 0.02, True)
  fill_pose_msg(pose, outs, 1, 0, 0, True)
  assert len(extended.modelV2.position.x) == ModelConstants.IDX_N
  assert len(extended.modelV2.laneLines) == 4
  assert len(extended.modelV2.meta.desireState) == ModelConstants.DESIRE_PRED_WIDTH
  assert len(pose.cameraOdometry.trans) == 3


# *** end to end on the CPU ***

@pytest.mark.skipif(os.environ.get('CHRONOS_E2E') != '1', reason='set CHRONOS_E2E=1 to compile and run Chronos 1.1 on the CPU')
def test_scarab_check_cpu(tmp_path):
  r = subprocess.run([sys.executable, str(MODELD_DIR / 'scarab_check.py'), '--pc', '--out', str(tmp_path), '--frames', '20'],
                     capture_output=True, text=True, timeout=1800, cwd=tmp_path)
  assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
  assert 'CHRONOS CHECK: PASS' in r.stdout


def test_bundled_model_roundtrip(tmp_path):
  path = tmp_path / rt.ONNX_PATH.name
  parts = path.with_name(path.name + '.parts')
  parts.symlink_to(rt.model_parts()[0].parent, target_is_directory=True)
  rt.assemble_model(path)
  rt.check_onnx(path)


@pytest.mark.parametrize('problem', ['missing', 'truncated', 'corrupt'])
def test_bad_part_preserves_previous_model(tmp_path, monkeypatch, problem):
  path = tmp_path / 'model.onnx'
  path.write_bytes(b'old')
  monkeypatch.setattr(rt, 'ONNX_SIZE', 5)
  monkeypatch.setattr(rt, 'PART_SIZE', 3)
  monkeypatch.setattr(rt, 'PART_COUNT', 2)
  first, last = rt.model_parts(path)
  first.parent.mkdir()
  first.write_bytes(b'abc')
  if problem != 'missing':
    last.write_bytes(b'x' if problem == 'truncated' else b'xy')
  with pytest.raises(FileNotFoundError if problem == 'missing' else ValueError):
    rt.assemble_model(path)
  assert path.read_bytes() == b'old'
  assert set(tmp_path.iterdir()) == {path, first.parent}
