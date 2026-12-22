"""ms-xy1.0: the driving model list shared by the device settings and the Tools page."""
from types import SimpleNamespace

import pytest

from openpilot.common import big_model_catalog as catalog
from openpilot.common.params import Params
from openpilot.sunnypilot.models import fetcher, manager, selection
from openpilot.sunnypilot.models.fetcher import ModelParser
from openpilot.sunnypilot.models.helpers import REQUIRED_JSON_VERSION

SHA = 'cd' * 32


def manifest_bundle(ref, name, *, runner='tinygrad', generation=5, is_20hz=False):
  return {'index': 0, 'short_name': ref, 'display_name': name, 'generation': generation, 'environment': 'release', 'runner': runner,
          'is_20hz': is_20hz, 'minimum_selector_version': str(REQUIRED_JSON_VERSION), 'ref': ref,
          'models': [{'type': 'chunked', 'artifact': {'file_name': f'{ref}.pkl', 'download_uri': {'url': f'https://example.com/{ref}.pkl',
                                                                                                    'sha256': SHA}}}]}


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


@pytest.fixture
def store(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  catalog.freeze_boot()
  manifest = {'bundles': [manifest_bundle('a1', 'Model A'), manifest_bundle('b2', 'Model B', generation=12, is_20hz=True),
                          manifest_bundle('old', 'SNPE model', runner='snpe')]}
  return tmp_path, FakeParams(ModelManager_ModelsCache=manifest)


def activate(params, root, ref):
  bundle = next(b for b in ModelParser.parse_models(params.get('ModelManager_ModelsCache')) if b.ref == ref)
  params.put('ModelManager_ActiveBundle', bundle.to_dict())
  (root / 'sunnypilot').mkdir(exist_ok=True)
  (root / 'sunnypilot' / f'{ref}.pkl').write_bytes(b'model')


def test_list_has_the_built_ins_then_runnable_sunnypilot_models(store):
  root, params = store
  status = selection.status(params)
  assert [c['id'] for c in status['choices']] == ['cd210', 'scarab', 'k-model', 'sunnypilot:a1', 'sunnypilot:b2']
  assert [c['name'] for c in status['choices'][3:]] == ['sunnypilot · Model A', 'sunnypilot · Model B']
  assert [c['downloaded'] for c in status['choices']] == [True, True, True, False, False]
  assert status['selected'] == status['pending'] == status['effective'] == 'scarab'
  assert status['effective_name'] == status['pending_name'] == 'Scarab'
  assert status['acknowledgment'] == selection.ACKNOWLEDGMENT and 'SUNNYPILOT LLC' in selection.ACKNOWLEDGMENT
  assert selection.status(FakeParams())['choices'][3:] == []


def test_choosing_a_sunnypilot_model_downloads_it_for_the_next_boot(store):
  root, params = store
  selection.select(params, 'sunnypilot:b2')
  assert params.get('ModelManager_DownloadRef') == 'b2'
  status = selection.status(params)
  assert status['pending'] == catalog.SUNNYPILOT and status['effective'] == 'scarab'
  assert status['selected'] == status['downloading'] == 'sunnypilot:b2'
  assert status['pending_name'] == 'sunnypilot · Model B' and status['downloading_name'] == 'Model B'

  # models_manager finished the download and made it active.
  params.remove('ModelManager_DownloadRef')
  activate(params, root, 'b2')
  status = selection.status(params)
  assert status['selected'] == 'sunnypilot:b2' and status['active_sunnypilot'] == 'Model B'
  assert [c['downloaded'] for c in status['choices'][3:]] == [False, True]

  # The active model needs no download; picking it again cancels another one in progress.
  params.put('ModelManager_DownloadRef', 'a1')
  selection.select(params, 'sunnypilot:b2')
  assert params.get('ModelManager_DownloadRef') is None


def test_choosing_a_built_in_cancels_a_download(store):
  _, params = store
  selection.select(params, 'sunnypilot:a1')
  selection.select(params, 'k-model')
  assert params.get('ModelManager_DownloadRef') is None
  assert catalog.internal_id(pending=True) == 'k-model'
  assert selection.status(params)['pending_name'] == 'K-model Nav'


def test_unknown_or_unrunnable_choices_are_refused(store):
  _, params = store
  for choice in ('sunnypilot:old', 'sunnypilot:missing', 'sunnypilot:', '../model', None, 5):
    with pytest.raises(ValueError):
      selection.select(params, choice)
  assert catalog.internal_id(pending=True) == 'scarab' and params.get('ModelManager_DownloadRef') is None


def test_sunnypilot_boot_without_its_download(store, monkeypatch):
  _, params = store
  selection.select(params, catalog.SUNNYPILOT)
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  catalog.freeze_boot()
  assert catalog.freeze_sunnypilot(None) is None
  status = selection.status(params)
  assert status['selected'] == catalog.SUNNYPILOT and status['pending_name'] == 'sunnypilot'
  assert status['sunnypilot_missing'] is True and status['effective_name'] == 'Scarab'


def test_effective_name_of_a_sunnypilot_boot(store, monkeypatch):
  root, params = store
  activate(params, root, 'a1')
  selection.select(params, 'sunnypilot:a1')
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  catalog.freeze_boot()
  catalog.freeze_sunnypilot(catalog.sunnypilot_info(params.get('ModelManager_ActiveBundle')))
  status = selection.status(params)
  assert status['effective'] == catalog.SUNNYPILOT and status['effective_name'] == 'sunnypilot · Model A'
  assert status['pending_name'] == 'sunnypilot · Model A' and not status['sunnypilot_missing']


def test_manager_fills_the_list_and_activates_a_download_through_params(store, monkeypatch):
  # Params, not a stand-in: a call its binding does not accept stops the manager and leaves the list at the built-ins.
  root, stand_in = store
  manifest = stand_in.get('ModelManager_ModelsCache')
  params = Params()
  for key in ('ModelManager_ModelsCache', 'ModelManager_LastSyncTime', 'ModelManager_ActiveBundle', 'ModelManager_DownloadRef'):
    params.remove(key)
  monkeypatch.setattr(manager.messaging, 'PubMaster', lambda services: SimpleNamespace(send=lambda *args: None))
  monkeypatch.setattr(fetcher.requests, 'get', lambda *args, **kwargs: SimpleNamespace(
    status_code=200, raise_for_status=lambda: None, json=lambda: manifest))
  assert len(selection.status(params)['choices']) == 3

  models = manager.ModelManagerSP()
  models.source_models = {source: models.model_fetcher.get_bundles_for_source(source) for source in models.model_fetcher.MODEL_SOURCES}
  assert [c['id'] for c in selection.status(params)['choices'][3:]] == ['sunnypilot:a1', 'sunnypilot:b2']

  async def saved(artifact, destination_path):
    (root / 'sunnypilot' / artifact.fileName).write_bytes(b'model')

  monkeypatch.setattr(models, '_process_artifact', saved)
  selection.select(params, 'sunnypilot:b2')
  assert selection.status(params)['downloading'] == 'sunnypilot:b2'
  models._process_download_requests()
  status = selection.status(params)
  assert status['downloading'] == '' and status['active_sunnypilot'] == 'Model B'
  assert [c['id'] for c in status['choices'] if c['downloaded']] == ['cd210', 'scarab', 'k-model', 'sunnypilot:b2']
