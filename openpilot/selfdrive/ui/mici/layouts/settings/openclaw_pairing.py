import threading
import time

import raylib_nb as rl

from openpilot.common.qrcode import make_texture
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.openclaw.local_setup import Setup
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.nav_widget import NavWidget


class ElementPairing(NavWidget):
  def __init__(self):
    super().__init__()
    self.setup = Setup(ui_state.params, ui_state.is_offroad)
    self.texture = None
    self.pressed = None
    self.cancel_rect = self.confirm_rect = None
    self.font = gui_app.font(FontWeight.MEDIUM)
    self.bold = gui_app.font(FontWeight.BOLD)

  def show_event(self):
    super().show_event()
    threading.Thread(target=self.setup.run, name="element-setup", daemon=True).start()

  def hide_event(self):
    self.setup.cancel()
    self._release_qr()
    super().hide_event()

  def _release_qr(self):
    if self.texture is not None:
      rl.unload_texture(self.texture)
      self.texture = None

  def _update_state(self):
    super()._update_state()
    if self.is_dismissing or not ui_state.is_offroad():
      self.setup.cancel()
      if not self.is_dismissing:
        self.dismiss()

  def _action(self, pos):
    if not self.is_dismissing and ui_state.is_offroad():
      point = rl.Vector2(pos.x, pos.y)
      if self.cancel_rect and rl.check_collision_point_rec(point, self.cancel_rect):
        return "cancel"
      if self.confirm_rect and rl.check_collision_point_rec(point, self.confirm_rect) and self.setup.display[0] == "pending":
        return "confirm"
    return None

  def _handle_mouse_press(self, pos):
    self.pressed = self._action(pos)

  def _handle_mouse_release(self, pos):
    action, self.pressed = self.pressed, None
    if not action or action != self._action(pos):
      return
    if action == "cancel":
      self.setup.cancel()
      self.dismiss()
    elif action == "confirm":
      self.setup.approve.set()

  def _text(self, text, x, y, width, size, bold=False):
    font = self.bold if bold else self.font
    measured = measure_text_cached(font, text, size)
    size = min(size, size * width / max(1, measured.x))
    bounds = measure_text_cached(font, text, size)
    rl.draw_text_ex(font, text, rl.Vector2(round(x + (width - bounds.x) / 2), round(y - bounds.y / 2)), size, 0, rl.WHITE)

  def _button(self, text, x, y, width, primary=False):
    rect = rl.Rectangle(x, y, width, 54)
    rl.draw_rectangle_rounded(rect, 0.6, 8, rl.Color(16, 105, 155, 255) if primary else rl.Color(48, 48, 48, 255))
    self._text(text, x + 10, y + 27, width - 20, 26, True)
    return rect

  def _render(self, rect):
    state, code = self.setup.display
    self.cancel_rect = self.confirm_rect = None
    seconds = max(0, int(self.setup.deadline - time.monotonic() + 0.999))
    x, y, width = rect.x + 12, rect.y, rect.width - 24
    if state in ("waiting", "started") and self.setup.qr:
      if self.texture is None:
        self.texture = make_texture(self.setup.qr)
      scale = max(1, int(2080 / self.texture.width)) / 10
      pad = (216 - self.texture.width * scale) / 2
      rl.draw_texture_ex(self.texture, rl.Vector2(round(x + pad), round(y + 12 + pad)), 0, scale, rl.WHITE)
      x, width = x + 222, width - 222
      self._text(tr("Scan with Element"), x, y + 48, width, 30, True)
      self._text(tr("Or enter this address"), x, y + 89, width, 22)
      self._text(self.setup.address, x, y + 125, width, 25, True)
    else:
      self._release_qr()
      if state == "pending":
        self._text(tr("Check the code in Element"), x, y + 48, width, 30)
        self._text(code, x, y + 108, width, 68, True)
        self.confirm_rect = self._button(tr("Codes match"), x + width / 2 + 5, y + 173, width / 2 - 5, True)
        width = width / 2 - 5
      else:
        title, detail = {
          "preparing": (tr("Preparing setup"), tr("Use the same Wi-Fi or hotspot")),
          "accepted": (tr("Setup received"), tr("Checking gateway")),
          "connecting": (tr("Connecting"), tr("Checking gateway")),
          "paired": (tr("Paired"), tr("Enable the node to connect")),
          "cancelled": (tr("Setup ended"), tr("Start a new attempt")),
          "failed": (tr("Setup failed"), tr("Check Wi-Fi and start again")),
        }.get(state, (tr("Confirmed"), tr("Waiting for Element")))
        self._text(title, x, y + 78, width, 36, True)
        self._text(detail, x, y + 123, width, 24)
    label = tr("Done") if state in ("paired", "cancelled", "failed") else f"{tr('Cancel')} · {seconds}s"
    self.cancel_rect = self._button(label, x, y + 173, width)
