import time

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.openclaw.voice import SIGNAL, STATUS, current
from openpilot.system.ui.lib.application import gui_app


class VoiceButton:
  """Nonblocking local control. Never draw a stale, unpaired or unavailable microphone."""
  def __init__(self):
    self.mem = None
    self.icon = None
    self.state = ""
    self.armed = ""
    self.next_refresh = 0
    self.x = self.y = 0
    self.visible = False
    ui_state.add_offroad_transition_callback(self.reset)

  def reset(self):
    self.mem = None
    self.state = self.armed = ""
    self.visible = False
    self.next_refresh = 0

  def draw(self, rect, blocked):
    now = time.monotonic_ns()
    if not self.next_refresh and ui_state.params.get_bool("ICOpenClawAssistant"):
      self.mem = Params("/dev/shm/params")
    if now >= self.next_refresh:
      if self.mem is not None:
        self.state = current(self.mem.get(STATUS), now, 1_500_000_000)
      self.next_refresh = now + 150_000_000
    self.visible = not blocked and self.state in ("idle", "wake", "recording", "active")
    if not self.visible:
      self.armed = ""
      return

    # Keep clear of the left status column and the right edge confidence indicator.
    self.x, self.y = int(rect.x + 82), int(rect.y + rect.height - 32)
    if self.state == "active":
      rl.draw_circle(self.x, self.y, 22, rl.Color(16, 105, 155, 240))
      rl.draw_rectangle(self.x - 8, self.y - 8, 16, 16, rl.WHITE)
    else:
      if self.icon is None:
        self.icon = gui_app.texture("icons_mici/microphone.png", 26, 26)
      background = rl.Color(16, 105, 155, 240) if self.state == "recording" else rl.Color(0, 0, 0, 180)
      rl.draw_circle(self.x, self.y, 22, background)
      tint = rl.Color(110, 220, 255, 255) if self.state == "wake" else rl.WHITE
      rl.draw_texture_ex(self.icon, rl.Vector2(self.x - 13, self.y - 13), 0.0, 1.0, tint)

  def hit(self, pos):
    return self.visible and (pos.x - self.x)**2 + (pos.y - self.y)**2 <= 25**2

  def press(self, pos):
    self.armed = self.state if self.hit(pos) else ""

  def release(self, pos, blocked):
    initial, self.armed = self.armed, ""
    if not initial:
      return False
    if not blocked and self.hit(pos) and initial == self.state and self.mem is not None:
      now = time.monotonic_ns()
      if current(self.mem.get(STATUS), now, 1_500_000_000) == initial:
        command = {"recording": "finish", "active": "stop"}.get(initial, "start")
        self.mem.put(SIGNAL, f"{now}:{command}")
    return True
