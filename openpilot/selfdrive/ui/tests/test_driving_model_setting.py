"""ms-xy1.0: the device's driving model setting (layouts/settings/driving_model.py)."""
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.layouts.settings.driving_model import download_progress, option_labels, summary


def test_labels_map_back_to_one_choice_each():
  choices = [{'id': 'scarab', 'name': 'Scarab', 'downloaded': True}, {'id': 'k-model', 'name': 'K-model Nav', 'noo': True, 'downloaded': True},
             {'id': 'sunnypilot:a', 'name': 'sunnypilot · Same', 'downloaded': True},
             {'id': 'sunnypilot:b', 'name': 'sunnypilot · Same', 'downloaded': True},
             {'id': 'sunnypilot:c', 'name': 'sunnypilot · C', 'downloaded': False},
             {'id': 'sunnypilot:d', 'name': 'sunnypilot · D', 'downloaded': False}]
  labels = option_labels(choices, downloading='sunnypilot:d')
  assert list(labels.values()) == [c['id'] for c in choices]
  assert list(labels)[1] == 'K-model Nav · NOO'
  assert list(labels)[4] == 'sunnypilot · C · download' and list(labels)[5] == 'sunnypilot · D'
  assert len(set(labels)) == len(choices)


def test_summary_shows_the_next_boot_model():
  assert summary({'effective_name': 'Scarab', 'pending_name': 'Scarab'}) == 'Scarab'
  assert summary({'effective_name': 'Scarab', 'pending_name': 'sunnypilot · B'}) == 'Scarab → sunnypilot · B'


def test_download_progress_from_models_manager():
  msg = messaging.new_message('modelManagerSP').modelManagerSP
  assert download_progress(msg) == ''
  bundle = msg.selectedBundle
  bundle.ref, bundle.displayName = 'b2', 'Model B'
  progress = bundle.init('models', 1)[0].artifact.downloadProgress
  progress.status, progress.progress = 'downloading', 42.7
  assert download_progress(msg) == 'Model B 42%'
  progress.status = 'downloaded'
  assert download_progress(msg) == ''
