"""Passive steering diagnostics. No publishers, CAN input, actuator output or control parameters."""
import hashlib
import time
import math
from collections import deque

from openpilot.selfdrive.locationd.steering_learner import Sample, SteeringLearner
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, FREEZE, GENERATION, HUD, Recorder, status_params

SERVICES = ("carState", "carControl", "vehicleParameters", "lateralDelay", "extrinsicsCalibration", "controlsState", "deviceMotion")


def cache_key(cp):
  # Identification is used only for cache isolation. Never store raw identifiers.
  return hashlib.sha256(repr((cp.carFingerprint, cp.carVin, str(cp.steerControlType), cp.wheelbase,
                              cp.steerRatio, cp.steerActuatorDelay)).encode()).hexdigest()


def yaw_axis(rpy):
  # Third column of device_from_calib = Rz(yaw) Ry(pitch) Rx(roll).
  sr, sp, sy = map(math.sin, rpy)
  cr, cp, cy = map(math.cos, rpy)
  return (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr)


class Stream:
  def __init__(self, learner):
    self.learner = learner
    self.history = deque(maxlen=400)
    self.reason = "startup"
    self.stamps = {}
    self.blocked = {}
    self.axis = None
    self.last_pose = -math.inf
    self.ready = -math.inf
    self.mode = None

  def interrupt(self, reason, t, pause=.25):
    if self.history or self.learner.pending:
      self.learner.finish()
    self.history.clear()
    self.ready = max(self.ready, t + pause)
    self.reason = reason

  def feed(self, name, t, msg, valid=True):
    """Common entry point for SubMaster and chronological log replay."""
    if name not in SERVICES or not math.isfinite(t) or t <= 0:
      return None
    previous = self.stamps.get(name)
    if previous is not None and t <= previous:
      self.interrupt("clock", t)
      self.learner.rejected["clock"] += 1
      return None
    if not self.stamps:
      self.ready = t + .5
    self.stamps[name] = t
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
        elif not abs(msg.roll) <= math.radians(2.):
          self.blocked[name] = "roll"
        elif not 0 < msg.steerRatio < math.inf:
          self.blocked[name] = "ratio"
        elif not 0 < msg.stiffnessFactor < math.inf:
          self.blocked[name] = "stiffness"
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
          self.axis = yaw_axis(angles)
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
              self.history.append(Sample(t, *values, mode, pid))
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
    return self.learner.observe(command, past, yaw, response.speed)

  def snapshot(self):
    return dict(self.learner.report(), delay_status=getattr(self, "delay_status", "missing"),
                blocked=self.blocked.copy(), mode=self.mode)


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
  stream = Stream(SteeringLearner.restore(key, params.get(CACHE), session))
  stream.learner.frozen = params.get_bool(FREEZE)
  recorder = Recorder(params, key, generation, status_params() if params.get_bool(HUD) else None)
  sm = messaging.SubMaster(list(SERVICES), poll="carState")
  run(sm, recorder, stream)


def run(sm, recorder, stream):
  last_save = last_heartbeat = -math.inf
  try:
    while True:
      sm.update()
      for name in sorted((s for s in SERVICES if sm.updated[s]), key=sm.logMonoTime.get):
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
