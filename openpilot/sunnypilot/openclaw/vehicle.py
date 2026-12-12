"""On-demand projections of published messages. Never expose raw CAN, CarParams or arbitrary Params."""
import math
import time
from datetime import UTC, datetime

from openpilot.sunnypilot.openclaw.sensors import ReadingError
from openpilot.sunnypilot.openclaw.surroundings import surroundings

# Separate permissions even if several queries use the same local topic.
READS = {
  "vehicle_status": ("ICOpenClawVehicle", ("deviceState", "pandaStates", "carState")),
  "driving_status": ("ICOpenClawDriving", ("deviceState", "carState", "selfdriveState", "selfdriveStateSP", "carControl")),
  "driver_monitoring": ("ICOpenClawDriver", ("deviceState", "driverMonitoringState")),
  "vehicle_energy": ("ICOpenClawEnergy", ("deviceState", "peripheralState", "carStateIC")),
  "driving_context": ("ICOpenClawContext", ("deviceState", "carStateIC", "longitudinalPlanIC", "carControlIC")),
  "vehicle_diagnostics": ("ICOpenClawDiagnostics", ("deviceState", "carState", "carStateIC", "carControlIC", "controlsStateIC",
                                                     "onroadEvents", "onroadEventsSP", "onroadEventsIC")),
  "vehicle_surroundings": ("ICOpenClawSurroundings", ("deviceState", "radarState", "radarTracks", "carState")),
  "vehicle_events": ("ICOpenClawEvents", ()),
  "vehicle_parked": ("ICOpenClawParked", ()),
}
COMMANDS = {f"comma.{name}.v1": name for name in READS}
SLOW = {"deviceState": 1500, "peripheralState": 1500, "onroadEvents": 2000, "onroadEventsIC": 2000, "onroadEventsSP": 2000}


def allowed(name, params):
  return params.get_bool(READS[name][0]) and (name != "vehicle_parked" or params.get_bool("ICOpenClawVehicle"))


def timestamp():
  return datetime.now(UTC).isoformat()


def number(value, lower, upper, scale=1):
  return round(value * scale, 3) if math.isfinite(value) and lower <= value <= upper else None


def capabilities(params):
  # carParams is published only every 50 s. Read the current onroad value once, never the persistent copy.
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  raw = params.get("CarParams")
  if not raw:
    return {}
  cp = messaging.log_from_bytes(raw, car.CarParams)
  caps = {"radar": not cp.radarUnavailable}
  if cp.brand == "volkswagen":
    from opendbc.car.volkswagen.values import VolkswagenFlags as VW
    flags = VW(cp.flags)
    caps["bsm"] = bool(flags & VW.HAS_BSM)
    caps["meb"] = bool(flags & VW.MEB)
    caps["gateway"] = str(cp.networkLocation) == "gateway"
    caps["speedLimits"] = bool(flags & (VW.MEB | VW.MQB_EVO))
    caps["warnings"] = not (flags & (VW.DISABLE_RADAR | VW.PQ | VW.MLB))
    if flags & (VW.DISABLE_RADAR | VW.MQB_EVO_GEN2):
      caps["radar"] = False
  return caps


def vehicle(cs):
  return {"speedKph": number(cs.vEgo, -100, 150, 3.6), "accelerationMps2": number(cs.aEgo, -100, 100),
          "standstill": cs.standstill, "gear": str(cs.gearShifter), "parkingBrake": cs.parkingBrake,
          "doorOpen": cs.doorOpen, "seatbeltUnlatched": cs.seatbeltUnlatched,
          "leftBlinker": cs.leftBlinker, "rightBlinker": cs.rightBlinker}


def energy(b, caps):
  if not caps.get("meb"):
    return {}
  # Wh, not a fractional fuel gauge. Exclude the BMS init/error encodings.
  charge = number(b.charge, 1, 102325, 0.001)
  data = {"remainingKwh": charge}
  if caps.get("gateway") and number(b.voltage, 100, 600):
    capacity = number(b.capacity, 1, 200000, 0.001)
    soc = number(b.soc, 0, 100) if charge and capacity and charge <= capacity else None
    data.update(hvVoltageV=round(b.voltage, 2), estimatedCapacityKwh=capacity, estimatedSocPct=soc,
                heaterActive=b.heaterActive, drivePowerKw=number(b.power, -750, 750),
                dcDcTempC=number(b.temperature, -60, 200))
  return data


def driver_status(dm):
  vision = dm.visionPolicyState
  policy = str(dm.activePolicy)
  reliable = policy == "vision" and vision.faceDetected
  return {"policy": policy, "faceDetected": vision.faceDetected if policy == "vision" else None, "alertLevel": str(dm.alertLevel),
          "distracted": vision.isDistracted if reliable else None,
          "visionAwarenessPct": number(vision.awarenessPercent, 0, 100) if reliable else None,
          "wheelAwarenessPct": number(dm.wheeltouchPolicyState.awarenessPercent, 0, 100) if policy == "wheeltouch" else None}


def public_alert(name):
  # Never expose driver-monitoring warnings through ordinary status or diagnostics.
  return not name.startswith(("driverDistracted", "driverUnresponsive", "tooDistracted", "sleepWarning"))


def diagnostics(messages, caps):
  data = {}
  if (ds := messages.get("deviceState")) is not None:
    data.update(thermalStatus=str(ds.thermalStatus), maxTempC=number(ds.maxTempC, -60, 200),
                networkType=str(ds.networkType), networkStrength=str(ds.networkStrength),
                freeSpacePct=number(ds.freeSpacePercent, 0, 100))
  if (cs := messages.get("carState")) is not None:
    data.update(canValid=cs.canValid, canTimeout=cs.canTimeout, canErrorCounter=cs.canErrorCounter)
    if cs.canValid and not cs.canTimeout:
      data.update(carNotReady=cs.carNotReady, accFaulted=cs.accFaulted, steerFaultTemporary=cs.steerFaultTemporary,
                  steerFaultPermanent=cs.steerFaultPermanent, espActive=cs.espActive, espDisabled=cs.espDisabled,
                  stockAeb=cs.stockAeb if cs.stockAeb or caps.get("warnings") else None,
                  stockFcw=cs.stockFcw if cs.stockFcw or caps.get("warnings") else None)
  if (ic := messages.get("carStateIC")) is not None:
    data.update(steerFaultWarning=ic.steerFaultWarning, radarDisableFailed=ic.radarDisableFailed)
    if caps.get("speedLimits"):
      data["steeringCurvature"] = number(ic.steeringCurvature, -1, 1)
  if (cc := messages.get("carControlIC")) is not None:
    data.update(curvatureControllerActive=cc.curvatureControllerActive, steerLimited=cc.steerLimited)
  if (ctrl := messages.get("controlsStateIC")) is not None:
    data["curvatureLearningValid"] = ctrl.curvatureLearning.valid
  for source in ("onroadEvents", "onroadEventsSP", "onroadEventsIC"):
    if (events := messages.get(source)) is not None:
      names = (str(event.name) for event in (events if source == "onroadEvents" else events.events))
      data[source] = [event for event in names if public_alert(event)][:32]
  return data


def project(name, messages, caps, times):
  ds, cs, ic = (messages.get(key) for key in ("deviceState", "carState", "carStateIC"))
  data = {}
  if name == "vehicle_status":
    pandas = [ps for ps in messages.get("pandaStates", []) if str(ps.pandaType) != "unknown"]
    data["ignition"] = any(ps.ignitionLine or ps.ignitionCan for ps in pandas) if pandas else None
    if cs is not None:
      data.update(vehicle(cs))
  elif name == "driving_status":
    if (ss := messages.get("selfdriveState")) is not None:
      data.update(state=str(ss.state), enabled=ss.enabled, active=ss.active, engageable=ss.engageable,
                  personality=str(ss.personality))
      if ss.alertType and public_alert(ss.alertType):
        data.update(alertType=ss.alertType, alertStatus=str(ss.alertStatus))
    if (sp := messages.get("selfdriveStateSP")) is not None:
      data.update(madsAvailable=sp.mads.available, madsActive=sp.mads.active, madsEnabled=sp.mads.enabled)
    if (cc := messages.get("carControl")) is not None:
      data.update(latActive=cc.latActive, longActive=cc.longActive)
    if cs is not None:
      data.update(cruiseAvailable=cs.cruiseState.available, cruiseEnabled=cs.cruiseState.enabled,
                  setSpeedKph=number(cs.vCruise, 0.1, 254), brakePressed=cs.brakePressed,
                  gasPressed=cs.gasPressed, steeringPressed=cs.steeringPressed)
  elif name == "driver_monitoring":
    if ds is not None and ds.started and (dm := messages.get("driverMonitoringState")) is not None:
      data.update(driver_status(dm))
  elif name == "vehicle_energy":
    if ds is not None:
      data["devicePowerW"] = number(ds.powerDrawW, 0, 200)
    if (ps := messages.get("peripheralState")) is not None and str(ps.pandaType) != "unknown":
      data["supplyVoltageV"] = number(ps.voltage, 1, 40000, 0.001)
    if ic is not None:
      data.update(energy(ic.batteryDetails, caps))
  elif name == "driving_context":
    if ic is not None:
      data.update(speedLimitKph=number(ic.cruiseSpeedLimit, 0.1, 100, 3.6),
                  aheadKph=number(ic.cruiseSpeedLimitPredicative, 0.1, 100, 3.6),
                  aheadType={1: "limit", 2: "curve"}.get(ic.cruiseSpeedLimitPredicativeType))
    if (plan := messages.get("longitudinalPlanIC")) is not None:
      data.update(leadDistanceM=number(plan.leadDistance, 0.01, 1000), targetSpeedKph=number(plan.vTarget, 0, 150, 3.6))
    if (control := messages.get("carControlIC")) is not None:
      data.update(targetFollowSeconds=number(control.hudLeadFollowTime, 0.01, 10), comfortMode=control.longComfortMode)
  elif name == "vehicle_diagnostics":
    data = diagnostics(messages, caps)
  elif name == "vehicle_surroundings":
    data = surroundings(messages, caps, times)
  return data


class Samples(dict):
  """Per-request state only. The reader thread, not the request, owns the sockets."""
  def __init__(self, topics):
    super().__init__()
    self.seen = dict.fromkeys(topics, False)
    self.valid = self.seen.copy()
    self.logMonoTime = dict.fromkeys(topics, 0)

  def add(self, topic, msg):
    self[topic] = getattr(msg, topic)
    self.seen[topic] = True
    self.valid[topic] = msg.valid
    self.logMonoTime[topic] = msg.logMonoTime

  def ready(self):
    if self.seen["deviceState"] and self.valid["deviceState"] and not self["deviceState"].started:
      return all(self.seen[t] for t in self.seen if t in ("pandaStates", "peripheralState"))
    return all(self.seen.values())


def snapshot(name, params, observer):
  # Keep potentially slow filesystem access away from the event observer.
  caps = capabilities(params) if name in ("vehicle_energy", "vehicle_diagnostics", "vehicle_surroundings") else {}
  sm = observer.snapshot(READS[name][1])
  return collect(name, sm, caps, time.monotonic_ns())


def collect(name, sm, caps, now):
  messages, ages, unavailable = {}, {}, {}
  for topic in READS[name][1]:
    age = (now - sm.logMonoTime[topic]) / 1e6
    if not sm.seen[topic]:
      unavailable[topic] = "missing"
    elif not 0 <= age <= SLOW.get(topic, 300):
      unavailable[topic] = "stale"
    elif not sm.valid[topic]:
      unavailable[topic] = "invalid"
      # card marks carState invalid precisely when the CAN health flags matter.
      if topic == "carState" and name == "vehicle_diagnostics" and not sm[topic].canValid:
        messages[topic] = sm[topic]
        ages[topic] = round(age)
    elif topic == "carState" and (not sm[topic].canValid or sm[topic].canTimeout) and name != "vehicle_diagnostics":
      unavailable[topic] = "invalid"
    else:
      messages[topic] = sm[topic]
      ages[topic] = round(age)

  ds = messages.get("deviceState")
  if ds is not None and not ds.started:
    for key in set(messages) - {"deviceState", "pandaStates", "peripheralState"}:
      del messages[key], ages[key]
      unavailable[key] = "offroad"
  if not messages:
    raise ReadingError("UNAVAILABLE", "No current vehicle data")
  return {"action": name, "timestamp": timestamp(), "onroad": ds.started if ds is not None else None,
          "ageMs": ages, "unavailable": unavailable, "data": project(name, messages, caps, sm.logMonoTime)}
