"""ms-xy driver-camera preview: a tap on the steering icon shows the driver camera for a while.

Camera only: driver monitoring stays off. The preview never sets IsDriverViewEnabled, closes
on a tap, after PREVIEW_SECONDS, when the car goes offroad, or as soon as a takeover alert
(user prompt or critical) needs the onroad screen.
"""
import time
from collections.abc import Callable

import pyray as rl
from msgq.visionipc import VisionStreamType
from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad.cameraview import CameraView
from openpilot.selfdrive.ui.onroad.driver_camera_dialog import DriverCameraDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

AlertStatus = log.SelfdriveState.AlertStatus

PREVIEW_SECONDS = 15.0  # ms-xy driver_camera_preview_timer->start(15000)
BLOCKING_ALERT_STATUSES = (AlertStatus.userPrompt, AlertStatus.critical)


def preview_allowed(started: bool, alert) -> bool:
  if not started:
    return False
  return alert is None or alert.status not in BLOCKING_ALERT_STATUSES


class DriverCameraPreview(CameraView):
  def __init__(self, alert_source: Callable[[], object], now: float | None = None):
    super().__init__("camerad", VisionStreamType.VISION_STREAM_DRIVER)
    self._set_placeholder_color(rl.BLACK)
    self._alert_source = alert_source
    self._close_time = (time.monotonic() if now is None else now) + PREVIEW_SECONDS
    self._dismissed = False
    self._closed = False

  # same framing as the settings driver-camera dialog
  _calc_frame_matrix = DriverCameraDialog._calc_frame_matrix

  def should_close(self, now: float) -> bool:
    return now >= self._close_time or not preview_allowed(ui_state.started, self._alert_source())

  def _render(self, rect: rl.Rectangle):
    if self._dismissed or self.should_close(time.monotonic()):
      self.dismiss()
      return -1
    super()._render(rect)
    return -1

  def _handle_mouse_release(self, mouse_pos):
    super()._handle_mouse_release(mouse_pos)
    self.dismiss()

  def dismiss(self) -> None:
    # Pops once the preview is the top widget; until then _render keeps calling this.
    self._dismissed = True
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def hide_event(self):
    super().hide_event()
    self.close()

  def close(self) -> None:
    if self._closed:
      return
    self._closed = True
    super().close()
