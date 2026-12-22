"""Driving model choices shared by the device settings and the carrot Tools page (ms-xy1.0).

The built-in models (Scarab, K-model Nav), the driver's two sunnypilot models (catalog.PINNED_SUNNYPILOT) and the
rest of the sunnypilot model list are one list, in that order. The two are offered before the model list has
arrived as well: their download then starts once it does. CD210 is only the fallback of a failed start. Choosing a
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


def _offered(params, active: dict | None) -> list[tuple[str, dict | None]]:
  """The sunnypilot choices in display order; a pinned model has no info until the model list has arrived."""
  bundles = dict(_runnable(params))
  pinned = [ref for ref in catalog.PINNED_SUNNYPILOT if ref in bundles or not bundles or (active is not None and active['ref'] == ref)]
  return [(ref, bundles.get(ref)) for ref in pinned] + [(ref, info) for ref, info in bundles.items() if ref not in pinned]


def status(params) -> dict[str, Any]:
  effective, pending = catalog.internal_id(), catalog.internal_id(pending=True)
  boot = catalog.read_json(catalog.storage() / 'boot-selection.json')
  this_boot = boot.get('boot') == catalog.boot_id()
  active = active_bundle(params)
  offered = _offered(params, active)
  names = {ref: catalog.sunnypilot_name(ref, info['name'] if info else '') for ref, info in offered}
  if active is not None:
    names.setdefault(active['ref'], catalog.sunnypilot_name(active['ref'], active['name']))
  downloading = params.get('ModelManager_DownloadRef') or ''
  choices = [{'id': key, 'name': name, 'noo': key in catalog.INTERNAL_NOO, 'downloaded': True} for key, name in catalog.CHOICES.items()]
  choices += [{'id': PREFIX + ref, 'name': names[ref], 'noo': False, 'downloaded': active is not None and active['ref'] == ref}
              for ref, _ in offered]
  if pending == catalog.SUNNYPILOT:
    ref = downloading or (active['ref'] if active else '')
    selected = PREFIX + ref if ref else catalog.SUNNYPILOT
    pending_name = names.get(ref) or catalog.sunnypilot_name(ref)
  else:
    selected, pending_name = pending, catalog.CHOICES[pending]
  return {
    'effective': effective,
    'effective_name': catalog.display_name(effective),
    'pending': pending,
    'pending_name': pending_name,
    'selected': selected,
    'choices': choices,
    'downloading': PREFIX + downloading if downloading else '',
    'downloading_name': names.get(downloading, downloading),
    'active_sunnypilot': names[active['ref']] if active else '',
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
  if choice in catalog.CHOICES:
    catalog.select_internal(choice)
    params.remove('ModelManager_DownloadRef')  # the next boot will not use a download still in progress
    return
  ref = choice[len(PREFIX):] if choice.startswith(PREFIX) else None
  active = active_bundle(params)
  if not ref or ref not in dict(_offered(params, active)):
    raise ValueError('unknown driving model')
  if active is None or active['ref'] != ref:
    params.put('ModelManager_DownloadRef', ref)
  else:
    params.remove('ModelManager_DownloadRef')
  catalog.select_internal(catalog.SUNNYPILOT)
