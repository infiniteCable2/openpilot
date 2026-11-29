import unittest
from types import SimpleNamespace

from openpilot.cereal import custom, log, messaging
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.events_ic import EventNameIC, EventsIC
from openpilot.selfdrive.selfdrived.state import State, StateMachine
from openpilot.sunnypilot.mads.state import State as MadsState, StateMachine as MadsStateMachine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class TestEventsIC(unittest.TestCase):
  def setUp(self):
    self.events_ic = EventsIC()
    self.events = Events(self.events_ic)

  def test_radar_failure_blocks_engagement_in_same_cycle(self):
    state_machine = StateMachine()
    self.events.add(log.OnroadEvent.EventName.pcmEnable)
    self.events_ic.add(EventNameIC.radarDisableFailed)

    self.assertEqual(state_machine.update(self.events), (False, False))
    self.assertIn(ET.NO_ENTRY, state_machine.current_alert_types)
    self.assertEqual(len(self.events.to_msg()), 1)
    self.assertEqual(self.events.to_msg()[0].name, log.OnroadEvent.EventName.pcmEnable)

    self.events_ic.clear()
    self.assertEqual(state_machine.update(self.events), (True, True))

  def test_radar_failure_immediately_disables_control_and_mads(self):
    state_machine = StateMachine()
    state_machine.state = State.enabled
    selfdrive = SimpleNamespace(events=self.events, events_sp=EventsSP(), state_machine=state_machine, enabled=False)
    mads_state_machine = MadsStateMachine(SimpleNamespace(selfdrive=selfdrive))
    mads_state_machine.state = MadsState.enabled
    self.events_ic.add(EventNameIC.radarDisableFailed)

    self.assertEqual(state_machine.update(self.events), (False, False))
    self.assertEqual(state_machine.state, State.disabled)
    self.assertEqual(mads_state_machine.update(), (False, False))
    self.assertEqual(mads_state_machine.state, MadsState.disabled)
    alerts = self.events_ic.create_alerts([ET.IMMEDIATE_DISABLE])
    self.assertEqual([alert.alert_type for alert in alerts], ["radarDisableFailed/immediateDisable"])
    self.assertEqual(alerts[0].audible_alert, log.SelfdriveState.AudibleAlert.warningImmediateSystem)

  def test_serialization_and_static_event(self):
    self.assertEqual(log.Event.schema.fields["onroadEventsIC"].proto.ordinal.explicit, 139)
    self.assertEqual(custom.OnroadEventIC.schema.node.id, 0xcd96dafb67a082d0)
    self.assertEqual(log.Event.schema.fields["controlsStateIC"].proto.ordinal.explicit, 140)
    self.assertEqual(log.OnroadEvent.EventName.startupCruiseCanceled, 105)

    radar = EventNameIC.radarDisableFailed
    dashcam = EventNameIC.dashcamModeRadDisEngOn
    steer = EventNameIC.steerFaultWarning
    self.events_ic.add(dashcam, static=True)
    self.events_ic.add(steer)
    self.events_ic.add(radar)
    self.assertEqual(self.events.to_msg(), [])

    msg = messaging.new_message("onroadEventsIC")
    msg.onroadEventsIC.events = self.events_ic.to_msg()
    decoded = messaging.log_from_bytes(msg.to_bytes())
    self.assertEqual(decoded.which(), "onroadEventsIC")
    events = {event.name.raw: event for event in decoded.onroadEventsIC.events}
    self.assertTrue(events[radar].noEntry and events[radar].immediateDisable and events[radar].permanent)
    self.assertTrue(events[dashcam].permanent)
    self.assertTrue(events[steer].warning)

    self.events_ic.clear()
    self.assertEqual(self.events_ic.names, [dashcam])
    self.assertFalse(self.events.contains(ET.NO_ENTRY))
