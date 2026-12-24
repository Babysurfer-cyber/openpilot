import hashlib
from pathlib import Path

import pytest

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import internal_model, cheddar_model, cheddar_runtime


def test_cd210_fallback_bytes():
  path = Path(__file__).parents[1] / 'models/driving_supercombo.onnx'
  with path.open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == 'f73a9e535523d5e9acb9e642c64e33d631825dc8ba74123757d107cedd047bb5'


def test_internal_default_is_scarab(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  assert catalog.INTERNAL_DEFAULT == 'scarab'
  assert catalog.internal_id() == 'scarab' and catalog.internal_id(pending=True) == 'scarab'
  catalog.freeze_boot()
  assert catalog.internal_id() == 'scarab'


def test_internal_selection_is_independent_and_frozen(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  catalog.select_internal('k-model')
  catalog.freeze_boot()
  catalog.select_internal('scarab')
  catalog.freeze_boot()
  assert catalog.internal_id() == 'k-model'    # frozen for this boot
  assert catalog.internal_id(pending=True) == 'scarab'
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  catalog.freeze_boot()
  assert catalog.internal_id() == 'scarab'
  with pytest.raises(ValueError):
    catalog.select_internal('../model')
  monkeypatch.setattr(cheddar_model, 'CheddarModelState', lambda w, h, path, *, model: (w, h, path, model))
  assert internal_model.load(1344, 760, None, enable_shadow=True) == (1344, 760, internal_model.artifact_for('scarab'), 'scarab')
  catalog.select_internal('k-model')
  assert catalog.internal_id() == 'scarab'


def test_cd210_is_the_fallback_but_not_a_choice(monkeypatch, tmp_path):
  from openpilot.selfdrive.carrot.server.features import model_library
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  assert catalog.INTERNAL_FALLBACK == 'cd210' and list(catalog.CHOICES) == ['scarab', 'k-model']
  with pytest.raises(ValueError):
    catalog.select_internal('cd210')
  assert list(model_library.library_status()['internal_models']) == ['scarab', 'k-model']

  # A CD210 choice saved before this change: the running boot keeps it, the next one starts the default.
  catalog.atomic_json(tmp_path / 'internal-selection.json', {'selected': 'cd210'})
  catalog.atomic_json(tmp_path / 'boot-selection.json', {'boot': 'first', 'internal': 'cd210'})
  assert catalog.freeze_boot() == catalog.internal_id() == 'cd210' and catalog.display_name('cd210') == 'CD210'
  assert catalog.internal_id(pending=True) == 'scarab'
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  assert catalog.freeze_boot() == catalog.internal_id() == 'scarab'
  assert catalog.read_json(tmp_path / 'boot-selection.json').get('internal_failed') is None


@pytest.mark.parametrize('key', ['scarab', 'k-model'])
def test_bad_artifact_uses_cd210_for_rest_of_boot(monkeypatch, tmp_path, key):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  catalog.select_internal(key)
  catalog.freeze_boot()
  monkeypatch.setattr(internal_model, 'artifact_for', lambda model: tmp_path / f'{model}.pkl')
  stamp = internal_model.artifact_for(key).with_suffix('.stamp')
  stamp.touch()

  def broken(*args, **kwargs):
    raise ValueError('bad checkpoint')
  monkeypatch.setattr(cheddar_model, 'CheddarModelState', broken)
  assert internal_model.load(1928, 1208, lambda *args, **kw: (args, kw), enable_shadow=False) == (
    (1928, 1208, False), {'enable_shadow': False})
  catalog.freeze_boot()
  assert not stamp.exists()
  assert catalog.internal_id() == 'cd210'
  assert catalog.internal_id(pending=True) == key


def test_k_model_is_an_optional_noo_choice(monkeypatch, tmp_path):
  from openpilot.selfdrive.carrot.server.features import model_library
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  catalog.freeze_boot()
  catalog.select_internal('k-model')
  assert catalog.internal_id() == 'scarab'     # Scarab stays the default until the next boot
  status = model_library.library_status()
  assert status['internal_noo'] == ['k-model'] and status['internal_selected'] == 'k-model'
  assert status['internal_models']['k-model'] == 'K-model Nav'
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  assert catalog.freeze_boot() == 'k-model'
  monkeypatch.setattr(cheddar_model, 'CheddarModelState', lambda w, h, path, *, model: (path.name, model))
  assert internal_model.load(1928, 1208, None, enable_shadow=False) == ('k-model_tinygrad.pkl', 'k-model')
  with (internal_model.ROOT / 'models/k-model.onnx').open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == cheddar_runtime.K_SHA256


def test_prepare_caches_only_the_selected_artifact(tmp_path, monkeypatch):
  from openpilot.selfdrive.modeld import helpers
  builds = []
  monkeypatch.setattr(internal_model, 'artifact_for', lambda model: tmp_path / f'{model}.pkl')
  monkeypatch.setattr(helpers, 'get_tg_input_devices', lambda *args: {'WARP_DEV': 'QCOM'})
  monkeypatch.setattr(cheddar_runtime, 'ensure_runtime', lambda directory: None)

  def compile_model(args, **kwargs):
    key = args[args.index('--model') + 1]
    assert Path(args[args.index('--onnx') + 1]).name == f'{key}.onnx'
    assert kwargs['env']['DEV'] == 'QCOM'
    Path(args[args.index('--output') + 1]).write_bytes(key.encode())
    builds.append(key)

  monkeypatch.setattr(internal_model.subprocess, 'run', compile_model)
  for selected in ('cd210', 'k-model', 'k-model', 'scarab', 'k-model'):
    monkeypatch.setattr(catalog, 'internal_id', lambda key=selected: key)
    internal_model.prepare()
  assert builds == ['k-model', 'scarab']
  assert (tmp_path / 'k-model.pkl').read_bytes() == b'k-model'


def test_scarab_bytes_match_worker():
  with (internal_model.ROOT / 'models/scarab.onnx').open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == cheddar_runtime.MODEL_SHA256


# ms-xy1.0: the downloaded sunnypilot model, selected like the built-in ones and frozen with its bundle for the boot.
def sp_bundle(**changes):
  from openpilot.cereal import custom
  bundle = custom.ModelManagerSP.ModelBundle.new_message(ref='sp-ref', displayName='SP Test', internalName='sp-test', runner='tinygrad',
                                                         generation=5, minimumSelectorVersion=catalog.SUNNYPILOT_SELECTOR_VERSION)
  model = bundle.init('models', 1)[0]
  model.type = 'supercombo'
  model.artifact.fileName = 'sp-test.pkl'
  model.artifact.downloadUri.sha256 = 'AB' * 32
  return bundle.to_dict() | changes


SP_INFO = {'ref': 'sp-ref', 'name': 'SP Test', 'file': 'sp-test.pkl', 'sha256': 'ab' * 32, 'generation': 5, 'is20hz': False}


def test_sunnypilot_info_takes_only_bundles_this_runner_can_load():
  from openpilot.sunnypilot.models.helpers import REQUIRED_JSON_VERSION
  assert catalog.SUNNYPILOT_SELECTOR_VERSION == REQUIRED_JSON_VERSION
  assert catalog.sunnypilot_info(sp_bundle()) == SP_INFO
  assert catalog.sunnypilot_info(sp_bundle(is20hz=True, generation=12))['is20hz'] is True
  assert catalog.sunnypilot_info(None) is None
  assert catalog.sunnypilot_info(sp_bundle(minimumSelectorVersion=20)) is None
  assert catalog.sunnypilot_info(sp_bundle(runner='snpe')) is None
  assert catalog.sunnypilot_info(sp_bundle(models=[])) is None
  for name in ('../sp-test.pkl', '.sp-test.pkl', 'models/sp-test.pkl', ''):
    raw = sp_bundle()
    raw['models'][0]['artifact']['fileName'] = name
    assert catalog.sunnypilot_info(raw) is None, name
  raw = sp_bundle()
  raw['models'][0]['artifact']['downloadUri']['sha256'] = 'xy' * 32
  assert catalog.sunnypilot_info(raw) is None


def test_sunnypilot_selection_freezes_its_bundle_for_the_boot(monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import sunnypilot_model
  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  runtimes = []
  monkeypatch.setattr(sp_runtime, 'ensure_runtime', lambda: runtimes.append(True))
  monkeypatch.setattr(internal_model, 'active_sunnypilot_bundle', lambda: dict(SP_INFO))
  catalog.select_internal(catalog.SUNNYPILOT)
  assert catalog.freeze_boot() == catalog.SUNNYPILOT
  internal_model.prepare()
  assert runtimes == [True] and catalog.sunnypilot_bundle() == SP_INFO
  assert catalog.display_name(catalog.SUNNYPILOT) == 'sunnypilot · SP Test'
  assert [catalog.sunnypilot_name(ref, 'list name') for ref in (*catalog.PINNED_SUNNYPILOT, 'other')] == [
    'SC Model', 'Chronos 1.1', 'sunnypilot · list name']

  # A different download made active during the boot waits for the next one.
  monkeypatch.setattr(internal_model, 'active_sunnypilot_bundle', lambda: SP_INFO | {'file': 'other.pkl'})
  internal_model.prepare()
  monkeypatch.setattr(sunnypilot_model, 'SunnypilotModelState', lambda w, h, bundle, *, model_dir: (w, h, bundle['file'], model_dir))
  assert internal_model.load(1928, 1208, None, enable_shadow=False) == (1928, 1208, 'sp-test.pkl', str(tmp_path / 'sunnypilot'))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  catalog.freeze_boot()
  internal_model.prepare()
  assert catalog.sunnypilot_bundle()['file'] == 'other.pkl'


def test_missing_sunnypilot_download_runs_the_default(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  monkeypatch.setattr(internal_model, 'active_sunnypilot_bundle', lambda: None)
  built = []
  monkeypatch.setattr(internal_model.runtime, 'MODELS', {})
  monkeypatch.setattr(internal_model, 'artifact_for', lambda key: built.append(key) or tmp_path / f'{key}.pkl')
  catalog.select_internal(catalog.SUNNYPILOT)
  catalog.freeze_boot()
  internal_model.prepare()
  assert catalog.internal_id() == catalog.INTERNAL_DEFAULT == 'scarab'
  assert catalog.internal_id(pending=True) == catalog.SUNNYPILOT
  assert catalog.read_json(tmp_path / 'boot-selection.json')['sunnypilot_missing'] is True
  assert catalog.sunnypilot_bundle() is None and catalog.display_name(catalog.internal_id()) == 'Scarab'


def test_failed_sunnypilot_load_uses_cd210_for_rest_of_boot(monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import sunnypilot_model
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  catalog.select_internal(catalog.SUNNYPILOT)
  catalog.freeze_boot()
  assert catalog.freeze_sunnypilot(dict(SP_INFO)) == SP_INFO

  def broken(*args, **kwargs):
    raise RuntimeError('sunnypilot model worker exited (1)')
  monkeypatch.setattr(sunnypilot_model, 'SunnypilotModelState', broken)
  assert internal_model.load(1928, 1208, lambda *args, **kw: (args, kw), enable_shadow=False) == (
    (1928, 1208, False), {'enable_shadow': False})
  catalog.freeze_boot()
  assert catalog.internal_id() == 'cd210' and catalog.internal_id(pending=True) == catalog.SUNNYPILOT


def test_active_sunnypilot_bundle_needs_its_download(monkeypatch, tmp_path):
  from openpilot.common.params import Params
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  params = Params()
  assert internal_model.active_sunnypilot_bundle() is None
  params.put('ModelManager_ActiveBundle', sp_bundle())
  assert internal_model.active_sunnypilot_bundle() is None
  (tmp_path / 'sunnypilot').mkdir()
  (tmp_path / 'sunnypilot/sp-test.pkl').write_bytes(b'model')
  assert internal_model.active_sunnypilot_bundle() == SP_INFO
  params.remove('ModelManager_ActiveBundle')


def test_files_of_the_removed_scarab_deceleration_are_deleted_at_boot(monkeypatch, tmp_path):
  models = tmp_path / 'models'
  models.mkdir()
  for name in ('scarab-split_tinygrad.pkl', 'scarab-split_tinygrad.stamp', 'scarab_tinygrad.pkl', 'scarab.onnx'):
    (models / name).write_bytes(b'x')
  monkeypatch.setattr(internal_model, 'ROOT', tmp_path)
  internal_model.remove_split_scarab()
  internal_model.remove_split_scarab()   # nothing left is fine too
  assert sorted(path.name for path in models.iterdir()) == ['scarab.onnx', 'scarab_tinygrad.pkl']
  # A file that cannot be deleted must not stop the boot: the launcher shows a failure screen when this module fails.
  (models / 'scarab-split_tinygrad.pkl').mkdir()
  internal_model.remove_split_scarab()
