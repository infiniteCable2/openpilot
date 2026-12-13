import time

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class OpenClawLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self._next_refresh = 0.0
    self._status = BigButton(tr("Node status"))
    self._status.set_enabled(False)
    self._pair = BigButton(tr("Pair with Element"))
    self._pair.set_enabled(lambda: ui_state.is_offroad() and not ui_state.params.get_bool("ICOpenClawNode"))
    self._pair.set_click_callback(self._pairing_dialog)
    self._toggles = [BigParamControl(tr(label), key) for label, key in (
      ("Enable OpenClaw Node", "ICOpenClawNode"), ("GNSS location", "ICOpenClawLocation"),
      ("Road cameras", "ICOpenClawCamera"), ("Include cabin camera", "ICOpenClawCabin"),
      ("Vehicle status", "ICOpenClawVehicle"), ("Last vehicle status while parked", "ICOpenClawParked"),
      ("Driving assistance", "ICOpenClawDriving"), ("Vehicle energy", "ICOpenClawEnergy"),
      ("Driver monitoring status", "ICOpenClawDriver"),
      ("Driving context", "ICOpenClawContext"), ("Vehicle diagnostics", "ICOpenClawDiagnostics"),
      ("Surroundings", "ICOpenClawSurroundings"), ("Recent AEB and FCW events", "ICOpenClawEvents"),
      ("Voice assistant (requires setup)", "ICOpenClawAssistant"), ("Local wake word", "ICOpenClawWakeWord"))]
    for toggle in self._toggles:
      toggle.set_enabled(lambda: ui_state.is_offroad())
    self._scroller.add_widgets([self._status, self._pair, *self._toggles])

  def _pairing_dialog(self):
    if ui_state.is_offroad() and not ui_state.params.get_bool("ICOpenClawNode"):
      from openpilot.selfdrive.ui.mici.layouts.settings.openclaw_pairing import ElementPairing
      gui_app.push_widget(ElementPairing())

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now >= self._next_refresh:
      self._next_refresh = now + 1
      enabled = ui_state.params.get_bool("ICOpenClawNode")
      status = (ui_state.params.get("ICOpenClawStatus") or "Starting") if enabled else "Off"
      self._status.set_value(tr(status))
