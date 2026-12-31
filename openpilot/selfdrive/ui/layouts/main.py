import time
import pyray as rl
from enum import IntEnum
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.sidebar import Sidebar, SIDEBAR_WIDTH
from openpilot.selfdrive.ui.layouts.home import HomeLayout
from openpilot.selfdrive.ui.layouts.settings.settings import SettingsLayout, PanelType
from openpilot.selfdrive.ui.renderer_select import native_active
if native_active():
  from openpilot.selfdrive.ui.native_road_view import NativeRoadView as AugmentedRoadView
else:
  from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.onroad.driver_camera_preview import DriverCameraPreview, preview_allowed
from openpilot.selfdrive.ui.carrot_param_cache import TimedSnapshotCache, read_screen_record
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.b1_badge import draw as draw_b1_badge
from openpilot.selfdrive.ui.widgets.carrot_web_dialog import CarrotWebDialog
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.layouts.onboarding import OnboardingWindow


# ms-xy display mode 1 (sidebar shown) falls back to mode 2 (road only) after _display_time_count = 100 UI frames.
SIDEBAR_ONROAD_SHOW_TIME = 5.0
# A second tap on the car icon within this time is the same tap, so a bump does not leave a one-second video.
RECORD_TAP_PAUSE = 1.0


class MainState(IntEnum):
  HOME = 0
  SETTINGS = 1
  ONROAD = 2


class MainLayout(Widget):
  def __init__(self):
    super().__init__()

    self._sidebar = Sidebar()
    self._current_mode = MainState.HOME
    self._prev_onroad = False
    self._sidebar_hide_time: float | None = None

    # Initialize layouts
    self._layouts = {MainState.HOME: HomeLayout(), MainState.SETTINGS: SettingsLayout(), MainState.ONROAD: AugmentedRoadView()}

    self._sidebar_rect = rl.Rectangle(0, 0, 0, 0)
    self._content_rect = rl.Rectangle(0, 0, 0, 0)

    # Set callbacks
    self._setup_callbacks()

    gui_app.push_widget(self)

    # Start onboarding if terms or training not completed, make sure to push after self
    self._onboarding_window = OnboardingWindow()
    if not self._onboarding_window.completed:
      gui_app.push_widget(self._onboarding_window)
    # carrot_man
    self._last_carrot_cmd_idx = -1
    self._screen_record_param = TimedSnapshotCache(
      gui_app.is_recording(),
      lambda: read_screen_record(ui_state.params),
    )
    self._record_tap_time = -RECORD_TAP_PAUSE

  def _toggle_screen_record(self):
    # The lower right car icon of the driving screen. Like the web's Record button it sets ScreenRecord;
    # _handle_carrot_record_cmd starts or stops the recorder in the same frame.
    now = time.monotonic()
    if now - self._record_tap_time < RECORD_TAP_PAUSE:
      return
    self._record_tap_time = now
    requested = not gui_app.is_recording()
    ui_state.params.put_bool_nonblocking("ScreenRecord", requested)
    self._screen_record_param.store_pending(requested, now)

  def _sync_screen_record_state(self, requested: bool) -> bool:
    recording = gui_app.is_recording()
    if requested != recording:
      ui_state.params.put_bool_nonblocking("ScreenRecord", recording)
      self._screen_record_param.store_pending(recording, time.monotonic())
    return recording

  def _handle_carrot_record_cmd(self, sm) -> bool:
    screen_record = self._screen_record_param.refresh(time.monotonic())
    if screen_record and ui_state.started:
      gui_app.start_recording()
    else:
      gui_app.stop_recording()
    recording = self._sync_screen_record_state(screen_record)

    try:
      cm = sm['carrotMan']
      cmd_idx = int(cm.carrotCmdIndex)
      cmd = str(cm.carrotCmd)
      arg = str(cm.carrotArg)
    except Exception as e:
      print(f"Error reading carrotMan message: {e}")
      return recording

    if cmd_idx == self._last_carrot_cmd_idx or self._last_carrot_cmd_idx == -1:
      self._last_carrot_cmd_idx = cmd_idx
      return recording
    print(f"CarrotMan command received: {cmd} {arg} (index {cmd_idx})")
    self._last_carrot_cmd_idx = cmd_idx

    if not ui_state.started:
      return recording


    if cmd != "RECORD":
      return recording

    arg = arg.upper()
    if arg == "START":
      gui_app.start_recording()
    elif arg == "STOP":
      gui_app.stop_recording()
    elif arg == "TOGGLE":
      gui_app.toggle_recording()

    return self._sync_screen_record_state(screen_record)

  def _render(self, _):
    self._handle_onroad_transition()
    if ui_state.started:
      cluster_hud_connected = ui_state.params.get_bool("ClusterHudConnected")
      self._layouts[MainState.ONROAD].set_cluster_hud_connected(
        cluster_hud_connected,
        ui_state.show_camera_with_cluster,
      )
    self._expire_onroad_sidebar(time.monotonic())
    self._render_main_content()
    if self._current_mode in (MainState.HOME, MainState.ONROAD):
      draw_b1_badge(self._content_rect if self._sidebar.is_visible else self._rect)
    self._handle_carrot_record_cmd(ui_state.sm)

  def update_without_render(self):
    # Runs instead of _render while the native renderer draws the road.
    self._handle_onroad_transition()
    self._expire_onroad_sidebar(time.monotonic())
    self._handle_carrot_record_cmd(ui_state.sm)

  def open_settings_from_road(self, page: int):
    # The native renderer's sidebar buttons: 0 device, 1 toggles, 2 network.
    self.open_settings((PanelType.DEVICE, PanelType.TOGGLES, PanelType.NETWORK)[page])

  def _setup_callbacks(self):
    self._sidebar.set_callbacks(on_settings=self._on_settings_clicked,
                                on_carrot_web=lambda: gui_app.push_widget(CarrotWebDialog()),
                                on_connect=lambda: self.open_settings(PanelType.NETWORK),
                                open_settings=lambda: self.open_settings(PanelType.TOGGLES))
    self._layouts[MainState.HOME]._setup_widget.set_open_settings_callback(lambda: self.open_settings(PanelType.FIREHOSE))
    self._layouts[MainState.HOME].set_settings_callback(lambda: self.open_settings(PanelType.TOGGLES))
    self._layouts[MainState.SETTINGS].set_callbacks(on_close=self._set_mode_for_state)
    self._layouts[MainState.ONROAD].set_click_callback(self._on_onroad_clicked)
    self._layouts[MainState.ONROAD].set_driver_camera_callback(self._on_driver_camera_requested)
    self._layouts[MainState.ONROAD].set_record_callback(self._toggle_screen_record)
    device.add_interactive_timeout_callback(self._set_mode_for_state)

  def _update_layout_rects(self):
    self._sidebar_rect = rl.Rectangle(self._rect.x, self._rect.y, SIDEBAR_WIDTH, self._rect.height)

    x_offset = SIDEBAR_WIDTH if self._sidebar.is_visible else 0
    self._content_rect = rl.Rectangle(self._rect.y + x_offset, self._rect.y, self._rect.width - x_offset, self._rect.height)

  def _handle_onroad_transition(self):
    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started

      self._set_mode_for_state()

  def _set_mode_for_state(self):
    if ui_state.started:
      # Don't hide sidebar from interactive timeout
      if self._current_mode == MainState.HOME:
        # ms-xy: going onroad starts in display mode 1, the sidebar shows briefly.
        self._show_onroad_sidebar()
      elif self._current_mode != MainState.ONROAD:
        self._hide_sidebar()
      self._set_current_layout(MainState.ONROAD)
    else:
      self._set_current_layout(MainState.HOME)
      self._sidebar_hide_time = None
      self._sidebar.set_visible(True)

  def _show_onroad_sidebar(self):
    self._sidebar.set_visible(True)
    self._sidebar_hide_time = time.monotonic() + SIDEBAR_ONROAD_SHOW_TIME

  def _hide_sidebar(self):
    self._sidebar.set_visible(False)
    self._sidebar_hide_time = None

  def _expire_onroad_sidebar(self, now: float):
    if self._sidebar_hide_time is None:
      return
    if self._current_mode != MainState.ONROAD or not self._sidebar.is_visible:
      self._sidebar_hide_time = None
    elif now >= self._sidebar_hide_time:
      self._hide_sidebar()

  def _set_current_layout(self, layout: MainState):
    if layout != self._current_mode:
      self._layouts[self._current_mode].hide_event()
      self._current_mode = layout
      self._layouts[self._current_mode].show_event()

  def open_settings(self, panel_type: PanelType):
    self._layouts[MainState.SETTINGS].set_current_panel(panel_type)
    self._set_current_layout(MainState.SETTINGS)
    self._hide_sidebar()

  def _on_settings_clicked(self):
    self.open_settings(PanelType.DEVICE)

  def _on_onroad_clicked(self):
    # ms-xy cycles display mode 1 -> 2 (hide) and 2 -> 1 (show, then hide after the hold time).
    if self._sidebar.is_visible:
      self._hide_sidebar()
    else:
      self._show_onroad_sidebar()

  def _on_driver_camera_requested(self):
    # ms-xy HomeWindow::showDriverCameraPreview: onroad only, never over a takeover alert.
    road_view = self._layouts[MainState.ONROAD]
    if self._current_mode != MainState.ONROAD or not preview_allowed(ui_state.started, road_view.current_alert()):
      return
    gui_app.push_widget(DriverCameraPreview(road_view.current_alert))

  def _render_main_content(self):
    # Render sidebar
    if self._sidebar.is_visible:
      self._sidebar.render(self._sidebar_rect)

    content_rect = self._content_rect if self._sidebar.is_visible else self._rect
    self._layouts[self._current_mode].render(content_rect)
