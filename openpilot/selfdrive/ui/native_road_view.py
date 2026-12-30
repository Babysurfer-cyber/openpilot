"""네이티브 모드에서 기존 AugmentedRoadView 자리를 채운다. 도로는 네이티브가 그리므로 카메라도 구독도 없다."""
import time
from collections.abc import Callable

import pyray as rl

from openpilot.selfdrive.ui.onroad.alert_renderer import AlertRenderer
from openpilot.selfdrive.ui.onroad.onroad_touch import RapidTapCounter, next_device_state
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget


class NativeRoadView(Widget):
  current: 'NativeRoadView | None' = None

  def __init__(self, bookmark_callback=None):
    super().__init__()
    NativeRoadView.current = self
    self.bookmark_callback = bookmark_callback
    self.driver_camera_callback: Callable[[], None] | None = None
    self.record_callback: Callable[[], None] | None = None
    self._shown = False
    self._alerts = AlertRenderer()
    self._rapid_taps = RapidTapCounter()

  def showing(self) -> bool:
    return self._shown

  def show_event(self) -> None:
    super().show_event()
    self._shown = True

  def hide_event(self) -> None:
    super().hide_event()
    self._shown = False

  def set_cluster_hud_connected(self, connected: bool, show_camera: bool = False) -> None:
    pass  # 네이티브가 ClusterHudConnected 를 직접 읽는다

  def set_driver_camera_callback(self, callback: Callable[[], None]) -> None:
    self.driver_camera_callback = callback

  def set_record_callback(self, callback: Callable[[], None]) -> None:
    self.record_callback = callback

  def current_alert(self):
    return self._alerts.get_alert(ui_state.sm)

  def tap(self) -> None:
    """네이티브가 쓰지 않은 탭. 빠르게 네 번 누르면 기존 화면처럼 주행 프로세스를 다시 띄운다. 사이드바는 네이티브가 여닫는다."""
    if self._rapid_taps.tap(time.monotonic()):
      ui_state.params.put_bool_nonblocking("OnroadCycleRequested", True)

  def toggle_device_info(self) -> None:
    params = ui_state.params
    params.put_int_nonblocking("ShowDeviceState", next_device_state(params.get_int("ShowDeviceState")))

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, rl.BLACK)
