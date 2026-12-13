import time

from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigInputDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.openclaw.pairing import decode_setup, private_directory, save_profile
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class OpenClawLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self._next_refresh = 0.0
    self._status = BigButton(tr("Node status"))
    self._status.set_enabled(False)
    self._pair = BigButton(tr("Enter pairing code"))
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
    def apply(code):
      if not ui_state.is_offroad() or ui_state.params.get_bool("ICOpenClawNode"):
        return
      try:
        save_profile(private_directory(), decode_setup(code))
      except (ValueError, OSError):
        self._pair.set_value(tr("Pairing code could not be saved"))
      else:
        self._pair.set_value(tr("Saved"))
    gui_app.push_widget(BigInputDialog(tr("OpenClaw setup code"), confirm_callback=apply))

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now >= self._next_refresh:
      self._next_refresh = now + 1
      enabled = ui_state.params.get_bool("ICOpenClawNode")
      status = (ui_state.params.get("ICOpenClawStatus") or "Starting") if enabled else "Off"
      self._status.set_value(tr(status))
