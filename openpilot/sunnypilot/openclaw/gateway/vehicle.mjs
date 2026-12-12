// Project only named fields. A device reply is untrusted, not an arbitrary tool result.
const fields = {
  vehicle_status: "ignition speedKph accelerationMps2 standstill gear parkingBrake doorOpen seatbeltUnlatched leftBlinker rightBlinker",
  driving_status: "state enabled active engageable personality alertType alertStatus madsAvailable madsActive madsEnabled latActive longActive cruiseAvailable cruiseEnabled setSpeedKph brakePressed gasPressed steeringPressed",
  driver_monitoring: "policy faceDetected alertLevel distracted visionAwarenessPct wheelAwarenessPct",
  vehicle_energy: "devicePowerW supplyVoltageV remainingKwh hvVoltageV estimatedCapacityKwh estimatedSocPct heaterActive drivePowerKw dcDcTempC",
  driving_context: "speedLimitKph aheadKph aheadType leadDistanceM targetSpeedKph targetFollowSeconds comfortMode",
  vehicle_diagnostics: "thermalStatus maxTempC networkType networkStrength freeSpacePct canValid canTimeout canErrorCounter carNotReady accFaulted steerFaultTemporary steerFaultPermanent espActive espDisabled stockAeb stockFcw steerFaultWarning radarDisableFailed steeringCurvature curvatureControllerActive steerLimited curvatureLearningValid onroadEvents onroadEventsIC onroadEventsSP",
  vehicle_surroundings: "tracks errors objects truncated leftBlindspot rightBlindspot",
  vehicle_events: "observing events",
  vehicle_parked: "historical sampleAgeMs doorOpen parkingBrake gear standstill",
};
export const vehicleCommands = Object.fromEntries(Object.keys(fields).map(key => [key, "comma." + key + ".v1"]));

const topics = new Set("deviceState peripheralState pandaStates carState carStateIC carControl carControlIC selfdriveState selfdriveStateSP controlsStateIC radarState radarTracks longitudinalPlanIC onroadEvents onroadEventsIC onroadEventsSP".split(" "));
const numeric = new Set("speedKph accelerationMps2 setSpeedKph devicePowerW supplyVoltageV remainingKwh hvVoltageV estimatedCapacityKwh estimatedSocPct drivePowerKw dcDcTempC speedLimitKph aheadKph leadDistanceM targetSpeedKph targetFollowSeconds maxTempC freeSpacePct canErrorCounter steeringCurvature distanceM lateralM relativeKph modelProbability sampleAgeMs".split(" "));
const labels = new Set("gear state personality alertType alertStatus thermalStatus networkType networkStrength aheadType tracks source trackId".split(" "));
topics.add("driverMonitoringState");
labels.add("policy");
labels.add("alertLevel");
numeric.add("visionAwarenessPct");
numeric.add("wheelAwarenessPct");
const label = v => typeof v === "string" && /^[a-zA-Z0-9_./-]{1,96}$/.test(v);
const age = (v, max) => Number.isInteger(v) && v >= 0 && v <= max;
const record = v => v !== null && typeof v === "object" && !Array.isArray(v);

function check(ok) {
  if (!ok) throw new Error("Invalid onboard reading");
}

function validate(data, keys) {
  check(record(data));
  for (const [key, value] of Object.entries(data)) {
    check(keys.includes(key));
    if (value === null) continue;
    if (key === "objects") {
      check(Array.isArray(value) && value.length <= 64);
      for (const item of value) {
        validate(item, "distanceM lateralM relativeKph source trackId leads speedKph accelerationMps2 modelProbability".split(" "));
        check(["radar", "vision"].includes(item.source) && Number.isFinite(item.distanceM));
      }
    } else if (key === "events") {
      check(Array.isArray(value) && value.length <= 16);
      for (const event of value) {
        check(record(event) && Object.keys(event).length === 4 && typeof event.id === "string" && /^[0-9a-f]{32}$/.test(event.id)
          && ["stockAeb", "stockFcw", "fcw"].includes(event.name) && typeof event.alreadyActive === "boolean" && age(event.ageMs, 60000));
      }
    } else if (key.startsWith("onroadEvents") || key === "errors" || key === "leads") {
      check(Array.isArray(value) && value.length <= 32 && value.every(label));
    } else {
      check(numeric.has(key) ? Number.isFinite(value) : labels.has(key) ? label(value) : typeof value === "boolean");
    }
  }
}

export function vehicleResult(action, value) {
  check(record(value) && value.action === action && typeof value.timestamp === "string" &&
    /^\d{4}-\d\d-\d\dT[0-9:.]+(Z|\+00:00)$/.test(value.timestamp) && Number.isFinite(Date.parse(value.timestamp)));
  const { timestamp, data, onroad, ageMs, unavailable } = value;
  validate(data, fields[action].split(" "));
  if (action === "vehicle_events" || action === "vehicle_parked") {
    if (action === "vehicle_parked") check(data.historical === true && age(data.sampleAgeMs, 86400000));
    else check(typeof data.observing === "boolean" && Array.isArray(data.events));
    return {action, timestamp, data};
  }
  check((onroad === null || typeof onroad === "boolean") && record(ageMs) && record(unavailable));
  for (const [key, ms] of Object.entries(ageMs)) check(topics.has(key) && age(ms, 2000));
  for (const [key, why] of Object.entries(unavailable)) check(topics.has(key) && ["missing","invalid","stale","offroad"].includes(why));
  return {action, timestamp, onroad, ageMs, unavailable, data};
}
