from openpilot.common.params import Params, UnknownKeyName
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import button_item, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.selfdrive.ui.steering_observer import open_observer
from openpilot.selfdrive.ui.ui_state import ui_state

if gui_app.sunnypilot_ui():
  from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp as button_item, toggle_item_sp as toggle_item

# Description constants
DESCRIPTIONS = {
  "EnableCurvatureController": tr_noop(
    "Enables curvature PID post-processing additionally to QFK curvature offset"
  ),
  "EnableCurvatureD": tr_noop(
    "Learns speed- and curvature-dependent steering corrections around center for dynamic steering behavior. " +
    "Experimental and only used on curvature-based steering paths."
  ),
  "ShowDynamicSteeringLearnerGraph": tr_noop(
    "Display the current dynamic steering learner fit, marker, and status information in the onroad UI."
  ),
  "EnableLongComfortMode": tr_noop(
    "Enables longitudinal jerk and accel deviation limit control for safe and comfortable driving"
  ),
  "EnableSpeedLimitControl": tr_noop(
    "Enables setting maximum speed by speed limit detection"
  ),
  "EnableSpeedLimitPredicative": tr_noop(
    "Enables setting predicative speed limit"
  ),
  "EnableSLPredReactToSL": tr_noop(
    "Enables reaction to speed limits as predicative speed limit"
  ),
  "EnableSLPredReactToCurves": tr_noop(
    "Enables reaction to curves as predicative speed limit (Max Speed as per lateral ISO limits)"
  ),
  "BatteryDetails": tr_noop(
    "Display battery detail panel"
  ),
  "ICBatteryShutdown": tr_noop(
    "Shut down on low voltage or an empty energy budget. With this and the offroad timer off, the device may drain the vehicle battery."
  ),
  "ForceRHDForBSM": tr_noop(
    "Switch BSM detection side to RHD. Driver is on the right side."
  ),
  "EnableSmoothSteer": tr_noop(
    "Enables S-curving on lateral control for smoother steering"
  ),
  "DisableCarSteerAlerts": tr_noop(
    "Disables audible steering alerts from car"
  ),
}


class ICTogglesLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()

    # param, title, desc, icon, needs_restart
    self._toggle_defs = {
      "EnableCurvatureController": (
        lambda: tr("VW: Lateral Correction (Recommended)"),
        DESCRIPTIONS["EnableCurvatureController"],
        "chffr_wheel.png",
        False,
      ),
      "EnableLongComfortMode": (
        lambda: tr("VW: Longitudinal Comfort Mode"),
        DESCRIPTIONS["EnableLongComfortMode"],
        "chffr_wheel.png",
        False,
      ),
      "EnableSpeedLimitControl": (
        lambda: tr("VW: Speed Limit Control"),
        DESCRIPTIONS["EnableSpeedLimitControl"],
        "speed_limit.png",
        False,
      ),
      "EnableSpeedLimitPredicative": (
        lambda: tr("VW: Predicative Speed Limit (pACC)"),
        DESCRIPTIONS["EnableSpeedLimitPredicative"],
        "speed_limit.png",
        False,
      ),
      "EnableSLPredReactToSL": (
        lambda: tr("VW: Predicative - Reaction to Speed Limits"),
        DESCRIPTIONS["EnableSLPredReactToSL"],
        "speed_limit.png",
        False,
      ),
      "EnableSLPredReactToCurves": (
        lambda: tr("VW: Predicative - Reaction to Curves"),
        DESCRIPTIONS["EnableSLPredReactToCurves"],
        "speed_limit.png",
        False,
      ),
      "ForceRHDForBSM": (
        lambda: tr("VW: Force RHD for BSM"),
        DESCRIPTIONS["ForceRHDForBSM"],
        "chffr_wheel.png",
        False,
      ),
      "DisableCarSteerAlerts": (
        lambda: tr("VW: Disable Car Steer Alert Chime"),
        DESCRIPTIONS["DisableCarSteerAlerts"],
        "chffr_wheel.png",
        False,
      ),
      "EnableSmoothSteer": (
        lambda: tr("Steer Smoothing"),
        DESCRIPTIONS["EnableSmoothSteer"],
        "chffr_wheel.png",
        False,
      ),
      "BatteryDetails": (
        lambda: tr("VW MEB: Display Battery Details"),
        DESCRIPTIONS["BatteryDetails"],
        "capslock-fill.png",
        False,
      ),
      "EnableCurvatureD": (
        lambda: tr("Enable Dynamic Steering Learner"),
        DESCRIPTIONS["EnableCurvatureD"],
        "chffr_wheel.png",
        False,
      ),
      "ShowDynamicSteeringLearnerGraph": (
        lambda: tr("Show Dynamic Steering Learner Graph"),
        DESCRIPTIONS["ShowDynamicSteeringLearnerGraph"],
        "chffr_wheel.png",
        False,
      ),
      "ICBatteryShutdown": (
        lambda: tr("Battery Shutdown"),
        DESCRIPTIONS["ICBatteryShutdown"],
        "settings.png",
        False,
      ),
    }

    self._toggles = {}
    self._locked_toggles = set()
    self._offroad_only_toggles = {"EnableCurvatureD", "ICBatteryShutdown"}
    for param, (title, desc, icon, needs_restart) in self._toggle_defs.items():
      toggle = toggle_item(
        title,
        desc,
        self._get_toggle_state(self._params, param),
        callback=lambda state, p=param: self._toggle_callback(state, p),
        icon=icon,
      )

      try:
        locked = self._params.get_bool(param + "Lock")
      except UnknownKeyName:
        locked = False
      toggle.action_item.set_enabled(not locked and (param not in self._offroad_only_toggles or ui_state.is_offroad()))

      # Make description callable for live translation
      additional_desc = ""
      if needs_restart and not locked:
        additional_desc = tr("Changing this setting will restart openpilot if the car is powered on.")
      toggle.set_description(lambda og_desc=toggle.description, add_desc=additional_desc: tr(og_desc) + (" " + tr(add_desc) if add_desc else ""))

      # track for engaged state updates
      if locked:
        self._locked_toggles.add(param)

      self._toggles[param] = toggle

    observer = button_item("Steering Observer", lambda: tr("OPEN"), callback=open_observer, enabled=ui_state.is_offroad)
    self._scroller = Scroller([observer, *self._toggles.values()], line_separator=True, spacing=0)

    ui_state.add_engaged_transition_callback(self._update_toggles)
    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _update_state(self):
    return

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()

  def _update_toggles(self):
    # Use ui_state's params cache (refreshed in own thread at 5Hz) to avoid extra IPC roundtrips
    ui_state.update_params()

    # refresh toggles from params to mirror external changes
    for param in self._toggle_defs:
      self._toggles[param].action_item.set_state(self._get_toggle_state(ui_state.params, param))

    # these toggles need restart, block while engaged
    for toggle_def in self._toggle_defs:
      if self._toggle_defs[toggle_def][3] and toggle_def not in self._locked_toggles:
        self._toggles[toggle_def].action_item.set_enabled(not ui_state.engaged)

    for toggle_def in self._offroad_only_toggles:
      if toggle_def not in self._locked_toggles:
        self._toggles[toggle_def].action_item.set_enabled(ui_state.is_offroad())

    if "EnableCurvatureD" not in self._locked_toggles:
      self._toggles["EnableCurvatureD"].action_item.set_enabled(ui_state.is_offroad())

  @staticmethod
  def _get_toggle_state(params: Params, param: str) -> bool:
    if param == "ICBatteryShutdown":
      return params.get(param, return_default=True)
    return params.get_bool(param)

  def _render(self, rect):
    self._scroller.render(rect)

  def _toggle_callback(self, state: bool, param: str):
    if param == "ICBatteryShutdown" and not ui_state.is_offroad():
      self._toggles[param].action_item.set_state(self._get_toggle_state(self._params, param))
      return
    self._params.put_bool(param, state, block=param == "ICBatteryShutdown")
    if self._toggle_defs[param][3]:
      self._params.put_bool("OnroadCycleRequested", True)
