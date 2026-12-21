"""Driving model choices shared by the device settings and the carrot Tools page (ms-xy1.0).

Built-in models (Scarab, K-model Nav, CD210) and the downloadable sunnypilot models are one list. Choosing a
sunnypilot model asks models_manager to download it (ModelManager_DownloadRef) and selects 'sunnypilot';
models_manager makes it the active bundle once its file is verified. Choosing anything else cancels a download
still in progress. Like the built-ins, a choice applies from the next boot; the running model never changes.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from openpilot.common import big_model_catalog as catalog
from openpilot.sunnypilot.models.fetcher import ModelFetcher, get_cached_bundles
from openpilot.sunnypilot.models.helpers import model_root

PREFIX = 'sunnypilot:'
# Required by sunnypilot's license (openpilot/sunnypilot/LICENSE.md); shown with the sunnypilot models.
ACKNOWLEDGMENT = 'This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.'


def _runnable(params) -> list[tuple[str, dict]]:
  bundles = []
  for bundle in get_cached_bundles(params, ModelFetcher.active_source()):
    info = catalog.sunnypilot_info(bundle.to_dict())
    if info is not None and info['ref']:
      bundles.append((info['ref'], info))
  return bundles


def active_bundle(params) -> dict | None:
  """The downloaded, active sunnypilot bundle (what a boot with 'sunnypilot' selected runs)."""
  info = catalog.sunnypilot_info(params.get('ModelManager_ActiveBundle'))
  return info if info is not None and (Path(model_root()) / info['file']).is_file() else None


def status(params) -> dict[str, Any]:
  effective, pending = catalog.internal_id(), catalog.internal_id(pending=True)
  boot = catalog.read_json(catalog.storage() / 'boot-selection.json')
  this_boot = boot.get('boot') == catalog.boot_id()
  bundles = _runnable(params)
  names = {ref: info['name'] for ref, info in bundles}
  active = active_bundle(params)
  downloading = params.get('ModelManager_DownloadRef') or ''
  choices = [{'id': key, 'name': name, 'noo': key in catalog.INTERNAL_NOO, 'downloaded': True} for key, name in catalog.INTERNAL.items()]
  choices += [{'id': PREFIX + ref, 'name': f'sunnypilot · {info["name"]}', 'noo': False, 'generation': info['generation'],
               'downloaded': active is not None and active['ref'] == ref} for ref, info in bundles]
  if pending == catalog.SUNNYPILOT:
    ref = downloading or (active['ref'] if active else '')
    selected = PREFIX + ref if ref else catalog.SUNNYPILOT
    label = names.get(ref) or (active['name'] if active else '')
    pending_name = f'sunnypilot · {label}' if label else 'sunnypilot'
  else:
    selected, pending_name = pending, catalog.INTERNAL[pending]
  return {
    'effective': effective,
    'effective_name': catalog.display_name(effective),
    'pending': pending,
    'pending_name': pending_name,
    'selected': selected,
    'choices': choices,
    'downloading': PREFIX + downloading if downloading else '',
    'downloading_name': names.get(downloading, downloading),
    'active_sunnypilot': active['name'] if active else '',
    'failed': this_boot and boot.get('internal_failed') is True,
    'sunnypilot_missing': this_boot and boot.get('sunnypilot_missing') is True,
    'acknowledgment': ACKNOWLEDGMENT,
  }


def select(params, choice: str) -> None:
  if not isinstance(choice, str):
    raise ValueError('unknown driving model')
  if choice == catalog.SUNNYPILOT:  # keep whichever sunnypilot model is active or downloading
    catalog.select_internal(choice)
    return
  if choice in catalog.INTERNAL:
    catalog.select_internal(choice)
    params.remove('ModelManager_DownloadRef')  # the next boot will not use a download still in progress
    return
  ref = choice[len(PREFIX):] if choice.startswith(PREFIX) else None
  if not ref or ref not in dict(_runnable(params)):
    raise ValueError('unknown driving model')
  active = active_bundle(params)
  if active is None or active['ref'] != ref:
    params.put('ModelManager_DownloadRef', ref)
  else:
    params.remove('ModelManager_DownloadRef')
  catalog.select_internal(catalog.SUNNYPILOT)
