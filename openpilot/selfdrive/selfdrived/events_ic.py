from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import (
  ET, Alert, AlertCallbackType, EventsBase, ImmediateDisableAlert, NoEntryAlert, NormalPermanentAlert, Priority,
)


EventNameIC = custom.OnroadEventIC.EventName
EVENT_NAME_IC = {value: name for name, value in EventNameIC.schema.enumerants.items()}
AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
AudibleAlert = log.SelfdriveState.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert


class EventsIC(EventsBase):
  def __init__(self):
    super().__init__()
    self.event_counters = dict.fromkeys(EVENTS_IC, 0)

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return EVENTS_IC

  def get_event_name(self, event: int) -> str:
    return EVENT_NAME_IC[event]

  def get_event_msg_type(self):
    return custom.OnroadEventIC.Event


EVENTS_IC: dict[int, dict[str, Alert | AlertCallbackType]] = {
  EventNameIC.steerFaultWarning: {
    ET.WARNING: Alert(
      "Steering Fault May Be Imminent",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.prompt, 1.8),
  },
  EventNameIC.dashcamModeRadDisEngOn: {
    ET.PERMANENT: NormalPermanentAlert("Dashcam Mode - Radar Deactivation Failed",
                                       "Engine is running. Retry during ignition.",
                                       priority=Priority.LOWEST),
  },
  EventNameIC.radarDisableFailed: {
    ET.NO_ENTRY: NoEntryAlert("Radar Deactivation Failed"),
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Radar Deactivation Failed"),
    ET.PERMANENT: Alert(
      "Radar Deactivation Failed",
      "Retry during ignition",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.warningImmediateSystem, .1),
  },
}
