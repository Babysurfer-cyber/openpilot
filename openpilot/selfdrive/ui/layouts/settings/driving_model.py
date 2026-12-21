"""Driving model choice in the device's Software settings (ms-xy1.0).

ms-xy chose the driving model on the device; carrot-wip only on the Tools web page. Both now use
openpilot/sunnypilot/models/selection.py: Scarab / K-model Nav / CD210 or a downloadable sunnypilot model,
applied from the next boot. Download progress comes from models_manager's modelManagerSP messages.
"""
import time

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.models import selection
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.list_view import button_item
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog

REFRESH_SECONDS = 1.


def option_labels(choices, downloading=''):
  """Dialog labels for the choices, unique so a label maps back to one choice."""
  labels, seen = {}, set()
  for choice in choices:
    label = choice['name']
    if choice.get('noo'):
      label += ' · NOO'
    if not choice.get('downloaded') and choice['id'] != downloading:
      label += ' · ' + tr('download')
    while label in seen:
      label += ' '
    seen.add(label)
    labels[label] = choice['id']
  return labels


def download_progress(message) -> str:
  """'Model B 42%' while models_manager downloads, else ''."""
  try:
    bundle = message.selectedBundle
    if not bundle.ref or not len(bundle.models):
      return ''
    progress = bundle.models[0].artifact.downloadProgress
    if str(progress.status) not in ('downloading', 'verifying'):
      return ''
    return f'{bundle.displayName or bundle.ref} {int(progress.progress)}%'
  except (AttributeError, IndexError, ValueError):
    return ''


def summary(status) -> str:
  current, next_name = status['effective_name'], status['pending_name']
  return current if next_name == current else f'{current} → {next_name}'


class DrivingModelItem:
  def __init__(self):
    self.item = button_item(lambda: tr('Driving Model'), lambda: tr('SELECT'), callback=self._open)
    self._status: dict | None = None
    self._refreshed = 0.
    self._dialog: MultiOptionDialog | None = None
    self._labels: dict[str, str] = {}

  def _refresh(self, force=False):
    now = time.monotonic()
    if force or self._status is None or now - self._refreshed > REFRESH_SECONDS:
      self._refreshed = now
      try:
        self._status = selection.status(ui_state.params)
      except Exception:
        self._status = None
    return self._status

  def update(self):
    status = self._refresh()
    if status is None:
      return
    self.item.action_item.set_value(summary(status))
    lines = [tr('Applies after the next reboot. Scarab and K-model Nav compile on first use.')]
    if status['failed']:
      lines.append(tr('The selected model failed to start. Using CD210.'))
    elif status['sunnypilot_missing']:
      lines.append(tr('The sunnypilot model is not downloaded. Using Scarab.'))
    progress = download_progress(ui_state.sm['modelManagerSP']) if ui_state.sm.recv_frame['modelManagerSP'] else ''
    if progress or status['downloading']:
      lines.append(tr('Downloading') + ' ' + (progress or status['downloading_name']))
    lines.append(tr('sunnypilot models download while the car is off and online.'))
    lines.append(status['acknowledgment'])
    self.item.set_description('\n'.join(lines))

  def _open(self):
    status = self._refresh(force=True)
    if status is None:
      return
    self._labels = option_labels(status['choices'], status['downloading'])
    current = next((label for label, choice in self._labels.items() if choice == status['selected']), '')

    def handle(result: DialogResult):
      dialog, self._dialog = self._dialog, None
      if result != DialogResult.CONFIRM or dialog is None or dialog.selection not in self._labels:
        return
      try:
        selection.select(ui_state.params, self._labels[dialog.selection])
      except (ValueError, OSError):
        pass
      self._refresh(force=True)
      self.update()

    self._dialog = MultiOptionDialog(tr('Select a driving model'), list(self._labels), current, callback=handle)
    gui_app.push_widget(self._dialog)
