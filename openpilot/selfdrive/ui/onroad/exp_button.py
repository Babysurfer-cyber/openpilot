import pyray as rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

CARROT_EXPERIMENTAL_X_STATE = 4  # ms-xy scene.carrot_experimental_mode: longitudinalPlan.xState == 4
DIM_ALPHA = 153                  # ms-xy drawIcon opacity 0.6 while pressed or not engageable


def experimental_icon_shown(selfdrive_experimental: bool, x_state: int) -> bool:
  return bool(selfdrive_experimental) or int(x_state) == CARROT_EXPERIMENTAL_X_STATE


class ExpButton(Widget):
  """Experimental-mode indicator (ms-xy ExperimentalButton).

  ms-xy no longer toggles ExperimentalMode from this icon; its click callback opens the
  driver-camera preview instead (MainLayout).
  """

  def __init__(self, button_size: int, icon_size: int):
    super().__init__()
    self._experimental_mode: bool = False
    self._engageable: bool = False

    self._white_color: rl.Color = rl.Color(255, 255, 255, 255)
    self._bg: rl.Color = rl.Color(0, 0, 0, 1)  # ms-xy QColor(0, 0, 0, 1): no visible disc
    self._txt_wheel: rl.Texture = gui_app.texture('img_chffr_wheel.png', icon_size, icon_size)
    self._txt_exp: rl.Texture = gui_app.texture('icons/experimental.png', icon_size, icon_size)
    self._rect = rl.Rectangle(0, 0, button_size, button_size)

  def set_rect(self, rect: rl.Rectangle) -> None:
    self._rect.x, self._rect.y = rect.x, rect.y

  def _update_state(self) -> None:
    selfdrive_state = ui_state.sm["selfdriveState"]
    x_state = ui_state.sm["longitudinalPlan"].xState
    self._experimental_mode = experimental_icon_shown(selfdrive_state.experimentalMode, x_state)
    self._engageable = selfdrive_state.engageable or selfdrive_state.enabled

  def _render(self, rect: rl.Rectangle) -> None:
    center_x = int(self._rect.x + self._rect.width // 2)
    center_y = int(self._rect.y + self._rect.height // 2)

    self._white_color.a = DIM_ALPHA if self.is_pressed or not self._engageable else 255

    texture = self._txt_exp if self._experimental_mode else self._txt_wheel
    rl.draw_circle(center_x, center_y, self._rect.width / 2, self._bg)
    rl.draw_texture_ex(texture, rl.Vector2(center_x - texture.width / 2, center_y - texture.height / 2), 0.0, 1.0, self._white_color)
