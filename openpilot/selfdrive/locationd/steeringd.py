"""Passive steering diagnostics. No publishers, CAN input, actuator output or control parameters."""
import hashlib
import time
import math
from collections import deque

from openpilot.selfdrive.locationd.steering_learner import Sample, SteeringLearner
from openpilot.selfdrive.locationd.steering_model import SteeringModelObserver
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, FREEZE, GENERATION, HUD, Recorder, status_params
from openpilot.selfdrive.locationd.steering_quality import PROBE_ROLL, PROBE_STD, ROLL_GAP, ROLL_RATE, ROUGH, TRAIN_ROLL, Quality
from openpilot.selfdrive.locationd.steering_shadow import OPTIONAL, SteeringShadow

SERVICES = ("carState", "carControl", "vehicleParameters", "lateralDelay", "extrinsicsCalibration", "controlsState", "deviceMotion")
INPUTS = (*SERVICES, "carStateIC", *OPTIONAL)


def cache_key(cp):
  # Identification is used only for cache isolation. Never store raw identifiers.
  return hashlib.sha256(repr((cp.carFingerprint, cp.carVin, str(cp.steerControlType), cp.wheelbase,
                              cp.steerRatio, cp.steerActuatorDelay)).encode()).hexdigest()


def axes(rpy):
  # Columns of device_from_calib = Rz(yaw) Ry(pitch) Rx(roll).
  sr, sp, sy = map(math.sin, rpy)
  cr, cp, cy = map(math.cos, rpy)
  return ((cy * cp, sy * cp, -sp),
          (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr),
          (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr))


def yaw_axis(rpy):
  return axes(rpy)[2]


class Stream:
  def __init__(self, learner, cp=None):
    self.learner = learner
    self.model = None
    # Older logs used absolute rather than mass-normalized cornering stiffness.
    # Skip only V4 if the geometry is missing or clearly in the wrong units.
    if cp is not None and (1 < cp.wheelbase < 10 and 0 < cp.centerToFront < cp.wheelbase
                           and 0 < cp.tireStiffnessFrontPerMass < 1000 and 0 < cp.tireStiffnessRearPerMass < 1000):
      self.model = SteeringModelObserver(cp, learner.steering_curve, learner.steering_variants)
      self.model.shadow = SteeringShadow(learner.shadow_curve, learner.steering_variants["independent"], cp)
    self.history = deque(maxlen=400)
    self.reason = "startup"
    self.stamps = {}
    self.blocked = {}
    self.axis = None
    self.contacts = deque(maxlen=160)
    self.vertical = deque(maxlen=10)
    self.roll_window = deque(maxlen=32)
    self.probe = False
    self.last_pose = -math.inf
    self.ready = -math.inf
    self.mode = None

  def interrupt(self, reason, t, pause=.25):
    if self.history or self.learner.pending:
      self.learner.finish()
    self.history.clear()
    self.vertical.clear()
    self.roll_window.clear()
    self.ready = max(self.ready, t + pause)
    self.reason = reason

  def feed(self, name, t, msg, valid=True):
    """Common entry point for SubMaster and chronological log replay."""
    if not math.isfinite(t) or t <= 0:
      return None
    if self.model is not None:
      self.model.shadow.feed(name, t, msg, valid)
    if name == "carStateIC":
      # Optional evidence only. A missing or late IC stream must not interrupt V2.
      if self.contacts and t <= self.contacts[-1][0]:
        self.contacts.clear()
        return None
      self.contacts.append((t, msg.steeringSlightlyPressed if valid else None))
      return None
    if name not in SERVICES:
      return None
    previous = self.stamps.get(name)
    if previous is not None and t <= previous:
      self.interrupt("clock", t)
      if self.model is not None:
        self.model.interrupt("clock")
      self.learner.rejected["clock"] += 1
      return None
    if not self.stamps:
      self.ready = t + .5
    self.stamps[name] = t
    # V4 observes the measured angle, not controller commands. Do not apply V3's
    # delay, maneuver, saturation or lateral-acceleration gates to this stream.
    if self.model is not None:
      self.model.feed(name, t, msg, valid, self)
    if not valid:
      self.blocked[name] = "invalid_" + name
    else:
      self.blocked.pop(name, None)
      if name == "carState":
        self.car = msg
        if not msg.canValid or msg.canTimeout or msg.steerFaultTemporary or msg.steerFaultPermanent:
          self.blocked[name] = "car_fault"
        elif msg.steeringPressed or msg.steeringDisengage:
          self.blocked[name] = "override"
        elif msg.leftBlinker or msg.rightBlinker:
          self.blocked[name] = "indicator"
        elif not 5 <= msg.vEgo <= 55 or msg.standstill:
          self.blocked[name] = "speed"
      elif name == "carControl" and not msg.latActive:
        self.blocked[name] = "inactive"
      elif name == "vehicleParameters":
        self.vp = msg
        if not (msg.valid and msg.sensorValid and msg.steerRatioValid and msg.stiffnessFactorValid and msg.angleOffsetValid):
          self.blocked[name] = "model"
        elif not abs(msg.roll) < PROBE_ROLL:
          self.blocked[name] = "roll"
        elif not 0 < msg.steerRatio < math.inf:
          self.blocked[name] = "ratio"
        elif not 0 < msg.stiffnessFactor < math.inf:
          self.blocked[name] = "stiffness"
        elif self.probe != (abs(msg.roll) > TRAIN_ROLL):
          # Never align a training command with a response from the probe region.
          self.interrupt("roll", t)
          self.probe = abs(msg.roll) > TRAIN_ROLL
      elif name == "lateralDelay":
        self.delay = msg.lateralDelay
        self.delay_status = str(msg.status)
        if self.delay_status == "invalid" or not .03 <= self.delay <= 1.:
          self.blocked[name] = "delay"
      elif name == "extrinsicsCalibration":
        angles = list(msg.rpyCalib)
        if str(msg.calStatus) != "calibrated" or len(angles) != 3 or not all(map(math.isfinite, angles)):
          self.blocked[name] = "calibration"
        else:
          self.forward, self.lateral, self.axis = axes(angles)
      elif name == "controlsState":
        mode = msg.lateralControlState.which()
        controller = getattr(msg.lateralControlState, mode)
        if mode not in ("torqueState", "angleState", "curvatureState", "pidState"):
          self.blocked[name] = "unsupported_state"
        elif not controller.active or controller.saturated:
          self.blocked[name] = "inactive_or_saturated"
        else:
          if self.mode is not None and self.mode != mode:
            self.interrupt("mode_change", t)
          self.mode = mode
          if not self.blocked and self.fresh(t):
            c, p = self.car, self.vp
            pid = () if mode == "angleState" else (controller.p, controller.i, controller.f)
            speed, desired, model = c.vEgo, msg.desiredCurvature, msg.curvature
            values = (speed, desired, model, c.steeringTorque, c.steeringAngleDeg,
                      c.steeringRateDeg, p.steerRatio, p.stiffnessFactor, p.angleOffsetDeg, p.roll, self.delay)
            if not all(map(math.isfinite, (*values, *pid))) or max(abs(desired), abs(model)) * speed**2 > 3.:
              self.blocked[name] = "range"
            else:
              self.history.append(Sample(t, *values, mode, pid, p.angleOffsetAverageDeg))
    if name in self.blocked:
      reason = self.blocked[name]
      self.interrupt(reason, t, 2. if reason in ("inactive", "override") else .25)
    if name == "deviceMotion":
      return self.measure(t, msg)

  def fresh(self, t):
    for name in SERVICES[:-1]:
      age = t - self.stamps.get(name, -math.inf)
      if not 0 <= age <= (.8 if name in ("extrinsicsCalibration", "lateralDelay") else .15 if name == "vehicleParameters" else .06):
        return False
    return True

  def before(self, t):
    for point in reversed(self.history):
      if point.t <= t:
        return point if t - point.t <= .06 else None
    return None

  def reject(self, reason):
    self.learner.rejected[reason] += 1

  def contact(self, start, end):
    last = end
    for t, pressed in reversed(self.contacts):
      if t > end:
        continue
      if last - t > .06 or pressed is None:
        return None
      if pressed or t <= start:
        return pressed
      last = t
    return None

  def roll_group(self, orientation, start, end, roll, filtered, rate, vertical_std):
    # Retrospective only. The V2/V3 gate uses vehicleParameters.roll; CurvatureD
    # uses calibrated roll. Keep disagreement out of the stable comparison.
    region = "low" if not self.probe else "mid" if abs(filtered) <= math.radians(5.) else "high"
    window = self.roll_window
    if window and end - window[-1][0] > .1:
      window.clear()
    if (roll is None or not math.isfinite(rate) or vertical_std is None or
        not 0 <= orientation.xStd < PROBE_STD or not abs(orientation.x) < PROBE_ROLL):
      window.clear()
      return f"roll/{region}/incomplete"
    if (abs(roll) > TRAIN_ROLL) != self.probe:
      window.clear()
      return f"roll/{region}/boundary"
    disturbed = abs(rate) > ROLL_RATE or vertical_std > ROUGH or abs(roll - filtered) > ROLL_GAP
    window.append((end, roll, disturbed))
    cutoff = end - .5
    while len(window) > 1 and window[1][0] <= cutoff:
      window.popleft()
    if window[0][0] > cutoff:
      return f"roll/{region}/warming"
    angles = [angle for _, angle, _ in window]
    moving = any(flag for _, _, flag in window) or max(angles) - min(angles) > ROLL_GAP
    touch = self.contact(min(start, window[0][0]), end)
    hand = "unknown" if touch is None else "slight" if touch else "clear"
    return f"roll/{region}/{'disturbed' if moving else 'quiet'}/{hand}"

  def project_motion(self, msg):
    def project(axis, measurement):
      return axis[0] * measurement.x + axis[1] * measurement.y + axis[2] * measurement.z

    r, p = msg.orientationNED.x, msg.orientationNED.y
    roll = None
    if math.isfinite(r) and math.isfinite(p):
      # Last row of ned_from_device dotted with columns Y,Z of device_from_calib.
      a, b, c = -math.sin(p), math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)
      x, y, z = self.lateral
      i, j, k = self.axis
      roll = math.atan2(a*x + b*y + c*z, a*i + b*j + c*k)
    rate = project(self.forward, msg.angularVelocityDevice)
    acc = msg.accelerationDevice
    vertical = project(self.axis, acc) if acc.valid else math.nan
    return roll, rate, vertical

  def quality(self, msg, start, end, sigma, filtered_roll):
    roll, rate, vertical = self.project_motion(msg)
    std = None
    if math.isfinite(vertical) and abs(vertical) < 1000:
      self.vertical.append(vertical)
      if len(self.vertical) == self.vertical.maxlen:
        mean = sum(self.vertical) / len(self.vertical)
        std = math.sqrt(sum((v - mean)**2 for v in self.vertical) / len(self.vertical))
    else:
      self.vertical.clear()
    group = self.roll_group(msg.orientationNED, start, end, roll, filtered_roll, rate, std)
    return Quality(self.contact(start, end), roll, rate if math.isfinite(rate) else None, std, sigma, filtered_roll, group)

  def measure(self, t, msg):
    if self.blocked:
      return self.reject(next(iter(self.blocked.values())))
    if not self.fresh(t) or self.axis is None:
      self.interrupt("stale", t)
      return self.reject("stale")
    stamp = msg.timestamp * 1e-9
    omega = msg.angularVelocityDevice
    if not (msg.sensorsOK and msg.posenetOK and msg.inputsOK and msg.orientationNED.valid and omega.valid and
            self.last_pose < stamp and 0 <= t - stamp <= .12):
      self.interrupt("pose", t)
      return self.reject("pose")
    if stamp - self.last_pose > .15 and math.isfinite(self.last_pose):
      self.interrupt("pose_gap", t)
    self.last_pose = stamp
    if stamp < self.ready:
      return self.reject("buffer_" + self.reason)
    yaw = sum(a * b for a, b in zip(self.axis, (omega.x, omega.y, omega.z), strict=True))
    sigma = math.hypot(*(a * b for a, b in zip(self.axis, (omega.xStd, omega.yStd, omega.zStd), strict=True)))
    if not (abs(yaw) < 1 and sigma < .1):
      self.interrupt("yaw", t)
      return self.reject("yaw")
    response = self.before(stamp)
    command = self.before(stamp - self.delay)
    past = self.before(command.t - .2) if command else None
    if response is None or command is None or past is None:
      return self.reject("history")
    if abs(command.delay - self.delay) > .03 or abs(command.desired) * command.speed**2 > 1.:
      return self.reject("envelope")
    quality = self.quality(msg, command.t, stamp, sigma, response.roll)
    return self.learner.observe(command, past, yaw, response.speed, quality, probe=self.probe)

  def snapshot(self):
    report = dict(self.learner.report(), delay_status=getattr(self, "delay_status", "missing"),
                  blocked=self.blocked.copy(), mode=self.mode)
    if self.model is not None:
      report["steering_model"] = self.model.report()
      report["steering_model"]["v5"] = self.model.shadow.report()
    return report


def main():
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  from openpilot.common.params import Params

  params = Params()
  cp = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  generation = params.get(GENERATION) or ""
  key = cache_key(cp) + generation
  route = params.get("CurrentRoute")
  session = hashlib.sha256(str(route).encode()).hexdigest() if route else ""
  stream = Stream(SteeringLearner.restore(key, params.get(CACHE), session), cp)
  stream.learner.frozen = params.get_bool(FREEZE)
  recorder = Recorder(params, key, generation, status_params() if params.get_bool(HUD) else None)
  sm = messaging.SubMaster(list(INPUTS), poll="carState")
  run(sm, recorder, stream)


def run(sm, recorder, stream):
  last_save = last_heartbeat = -math.inf
  try:
    while True:
      sm.update()
      for name in sorted((s for s in INPUTS if sm.updated.get(s)), key=sm.logMonoTime.get):
        t = sm.logMonoTime[name] * 1e-9
        stream.feed(name, t, sm[name], sm.valid[name] and sm.alive[name])
      now = time.monotonic()
      if now - last_heartbeat >= 1.:
        recorder.heartbeat(stream.learner)
        last_heartbeat = now
      if now - last_save >= 30.:
        recorder.save(stream)
        last_save = now
  finally:
    stream.learner.finish()
    recorder.save(stream, final=True)


if __name__ == "__main__":
  main()
