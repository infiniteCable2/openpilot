import json
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.sunnypilot.openclaw import node, vehicle
from openpilot.sunnypilot.openclaw.events import Observations
from openpilot.sunnypilot.openclaw.sensors import ReadingError
from openpilot.sunnypilot.openclaw.surroundings import surroundings
from openpilot.sunnypilot.openclaw.test_node import Parameters


class Messages(dict):
  def __init__(self, **messages):
    super().__init__(messages)
    self.seen = dict.fromkeys(messages, True)
    self.valid = self.seen.copy()
    self.logMonoTime = dict.fromkeys(messages, 1000000000)


class VehicleTests(unittest.TestCase):
  def test_commands_are_independent_and_rechecked(self):
    p = Parameters(ICOpenClawNode=True)
    self.assertEqual(node.commands(p), [])
    for command, name in vehicle.COMMANDS.items():
      key = vehicle.READS[name][0]
      p[key] = True
      if name == "vehicle_parked":
        self.assertNotIn(command, node.commands(p))
        p["ICOpenClawVehicle"] = True
      self.assertIn(command, node.commands(p))
      request = {"nodeId": "unit", "command": command, "id": "a", "paramsJSON": '{"raw":true}'}
      self.assertEqual(node.invoke(request, "unit", [command], p)["error"]["code"], "INVALID_REQUEST")
      p.clear()
      p["ICOpenClawNode"] = True
      self.assertFalse(node.invoke(request, "unit", [command], p)["ok"])
    p["ICOpenClawEnergy"] = True
    cmd = "comma.vehicle_energy.v1"
    def revoke(*args):
      p["ICOpenClawEnergy"] = False
      return {"secret": 1}
    with patch.object(vehicle, "snapshot", side_effect=revoke):
      result = node.invoke({"id": "a", "nodeId": "unit", "command": cmd}, "unit", [cmd], p)
    self.assertNotIn("payloadJSON", result)

  def test_offroad_does_not_invent_live_status(self):
    sm = Messages(deviceState=NS(started=False), pandaStates=[NS(pandaType="unknown")], carState=NS(canValid=True, canTimeout=False))
    result = vehicle.collect("vehicle_status", sm, {}, 1000000000)
    self.assertFalse(result["onroad"])
    self.assertEqual(result["data"], {"ignition": None})
    self.assertEqual(result["unavailable"]["carState"], "offroad")
    sm["pandaStates"] = [NS(pandaType="tres", ignitionLine=False, ignitionCan=True)]
    self.assertTrue(vehicle.collect("vehicle_status", sm, {}, 1000000000)["data"]["ignition"])
    with self.assertRaises(ReadingError):
      vehicle.collect("vehicle_status", sm, {}, 4000000000)

  def test_energy_units_and_missing_data(self):
    battery = NS(charge=56800, capacity=71000, voltage=400, soc=80, power=16, heaterActive=False, temperature=41)
    self.assertEqual(vehicle.energy(battery, {}), {})
    self.assertEqual(vehicle.energy(battery, {"meb": True}), {"remainingKwh": 56.8})
    caps = {"meb": True, "gateway": True}
    data = vehicle.energy(battery, caps)
    self.assertEqual(data["dcDcTempC"], 41)
    self.assertEqual(data["estimatedSocPct"], 80)
    battery.charge = 102375
    self.assertIsNone(vehicle.energy(battery, caps)["estimatedSocPct"])

  def test_surroundings_links_and_rejects_bad_radar(self):
    errors = NS(canError=False, wrongConfig=False, radarFault=False, radarUnavailableTemporary=False)
    point = {"dRel": 25., "yRel": 0., "vRel": -5.}
    track = NS(trackId=9, **point)
    lead = NS(present=True, radar=True, radarTrackId=9, vLeadK=20., aLeadK=1., modelProb=0.93, **point)
    radar = NS(leadOne=lead, leadTwo=lead, radarErrors=errors)
    tracks = NS(points=[track], errors=errors)
    messages = {"radarState": radar, "radarTracks": tracks}
    times = dict.fromkeys(messages, 10)
    result = surroundings(messages, {}, times)
    self.assertEqual(len(result["objects"]), 1)
    self.assertEqual(result["objects"][0]["leads"], ["leadOne", "leadTwo"])
    self.assertEqual(result["objects"][0]["relativeKph"], -18)
    radar.leadTwo = NS(**(vars(lead) | {"radar": False, "radarTrackId": -1}))
    errors.radarUnavailableTemporary = True
    result = surroundings(messages, {}, times)
    self.assertEqual(result["tracks"], "unavailable")
    self.assertEqual([o["source"] for o in result["objects"]], ["vision"])
    tracks.points = []
    errors.radarUnavailableTemporary = False
    self.assertEqual(surroundings(messages, {"radar": False}, times)["tracks"], "unavailable")
    self.assertEqual(surroundings(messages, {}, times)["tracks"], "noneReported")

  def test_driver_status_is_not_identity_or_a_wheeltouch_attention_claim(self):
    vision = NS(faceDetected=True, isDistracted=True, awarenessPercent=40)
    dm = NS(activePolicy="vision", alertLevel="one", visionPolicyState=vision,
            wheeltouchPolicyState=NS(awarenessPercent=85))
    self.assertTrue(vehicle.driver_status(dm)["distracted"])
    self.assertEqual(vehicle.driver_status(dm)["visionAwarenessPct"], 40)
    vision.faceDetected = False
    self.assertIsNone(vehicle.driver_status(dm)["distracted"])
    dm.activePolicy = "wheeltouch"
    vision.faceDetected = True
    self.assertIsNone(vehicle.driver_status(dm)["faceDetected"])
    self.assertIsNone(vehicle.driver_status(dm)["visionAwarenessPct"])
    self.assertEqual(vehicle.driver_status(dm)["wheelAwarenessPct"], 85)
    events = [NS(name="driverDistracted2"), NS(name="stockAeb")]
    self.assertEqual(vehicle.diagnostics({"onroadEvents": events}, {})["onroadEvents"], ["stockAeb"])

  def test_short_events_deduplication_expiry_and_revocation(self):
    obs = Observations()
    now = time.monotonic()
    obs.observe(["stockFcw"], now - 1)
    obs.observe(["stockFcw", "stockAeb", "other"], now - .9)
    obs.observe(["stockFcw", "stockAeb"], now - .89)
    obs.observe([], now - .88)
    obs.observe(["fcw"], now - .8)
    p = Parameters(ICOpenClawNode=True, ICOpenClawEvents=True)
    cmd = "comma.vehicle_events.v1"
    result = node.invoke({"id": "a", "nodeId": "unit", "command": cmd}, "unit", [cmd], p, obs)
    events = json.loads(result["payloadJSON"])["data"]["events"]
    self.assertEqual([e["name"] for e in events], ["stockFcw", "stockAeb", "fcw"])
    self.assertTrue(events[0]["alreadyActive"])
    self.assertFalse(events[1]["alreadyActive"])
    with patch("time.monotonic", return_value=now + 61):
      self.assertEqual(obs.read("vehicle_events")["data"]["events"], [])
      obs.clear(True, True)
      self.assertEqual(len(obs.recent), 0)
    obs.observe(["stockAeb"], now)
    obs.clear(False, False)
    self.assertEqual(len(obs.recent), 0)

  def test_last_status_is_historical_only(self):
    obs = Observations()
    sm = Messages(deviceState=NS(started=True), carState=NS(canValid=True, canTimeout=False, doorOpen=True,
                                                          parkingBrake=True, gearShifter="park", standstill=True))
    with patch("time.monotonic", return_value=1.5):
      obs.sample_vehicle(sm, 1)
      with self.assertRaises(ReadingError):
        obs.read("vehicle_parked")
      sm["deviceState"].started = False
      obs.sample_vehicle(sm, 1.5)
      data = obs.read("vehicle_parked")["data"]
      self.assertTrue(data["historical"])
      self.assertEqual(data["sampleAgeMs"], 500)
      sm["deviceState"].started = True
      obs.sample_vehicle(sm, 1.5)
      with self.assertRaises(ReadingError):
        obs.read("vehicle_parked")
