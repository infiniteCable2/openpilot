"""Passive V4 steering map. Never used for actuation or published as vehicleParameters."""
import math
from collections import Counter, defaultdict, deque

import numpy as np
from opendbc.car.vehicle_model import VehicleModel

from openpilot.selfdrive.locationd.steering_quality import PROBE_ROLL, PROBE_STD, ROLL_GAP, ROLL_RATE, ROUGH, TRAIN_ROLL


# Degrees after removing angleOffsetDeg. Doubling the knots and limiting gain
# to [0.75, 1.25] guarantees strictly increasing outputs, even between speeds.
ANGLES = np.exp2(np.arange(-2, 10, dtype=float))
SPEEDS = (10., 20., 40., 60., 80., 100., 120., 140.)  # km/h
SHAPE = (1 + len(SPEEDS), len(ANGLES), 2)  # shared row + local rows, signed support
WINDOW = .5


class SteeringCurve:
  """Piecewise linear effective angle relative to the live scalar steering ratio."""
  def __init__(self):
    self.gain = np.ones(SHAPE)
    self.support = np.zeros(SHAPE)
    self.updates = 0

  @staticmethod
  def rows(speed):
    kph = speed * 3.6
    # Fade to the shared curve beyond the last populated speed anchors.
    if kph < SPEEDS[0]:
      return ((1, max(0., kph / SPEEDS[0])),)
    if kph > SPEEDS[-1]:
      return ((len(SPEEDS), max(0., 1. - (kph - SPEEDS[-1]) / 20.)),)
    high = min(len(SPEEDS) - 1, int(np.searchsorted(SPEEDS, kph, side="right")))
    fraction = (kph - SPEEDS[high-1]) / (SPEEDS[high] - SPEEDS[high-1])
    return ((high, 1. - fraction), (high + 1, fraction))

  def knots(self, speed, local=True):
    # Signed fits get equal weight. One direction alone cannot identify a
    # symmetric curve separately from a steering zero error.
    support = self.support.min(axis=2)
    gain = self.gain.mean(axis=2)
    shared = 1. + (gain[0] - 1.) * (support[0] / (support[0] + 3.))
    result = shared.copy()
    if local:
      for row, w in self.rows(speed):
        result += w * (gain[row] - shared) * (support[row] / (support[row] + 8.))
    return ANGLES * result

  def wheel_angle(self, angle, speed, ratio, *, local=True):
    """Offset-corrected steering degrees to effective wheel degrees. Speed in m/s."""
    if not (math.isfinite(angle) and abs(angle) <= ANGLES[-1] and math.isfinite(speed) and 0 <= speed
            and math.isfinite(ratio) and ratio > 0):
      raise ValueError("outside steering map")
    return math.copysign(np.interp(abs(angle), np.r_[0., ANGLES], np.r_[0., self.knots(speed, local)]), angle) / ratio

  def steering_angle(self, wheel, speed, ratio, *, local=True):
    """Inverse of wheel_angle on the same supported domain, before adding the offset."""
    if not (math.isfinite(speed) and speed >= 0 and math.isfinite(ratio) and ratio > 0):
      raise ValueError("outside steering map")
    knots = self.knots(speed, local)
    if not (math.isfinite(wheel) and abs(wheel) <= knots[-1] / ratio):
      raise ValueError("outside steering map")
    return math.copysign(np.interp(abs(wheel) * ratio, np.r_[0., knots], np.r_[0., ANGLES]), wheel)

  def learn(self, angle, speed, equivalent):
    """One bounded innovation per disjoint steady window, never divide by a near-zero angle."""
    a = abs(angle)
    if not ANGLES[0] <= a <= ANGLES[-1] or not math.isfinite(equivalent) or not SPEEDS[0] <= speed * 3.6 <= SPEEDS[-1]:
      return False
    hi = int(np.searchsorted(ANGLES, a))
    side = int(angle > 0)
    # Equivalent-angle interpolation expressed as a convex combination of gains.
    lo = max(0, hi - 1)
    w = (ANGLES[hi] - a) * ANGLES[lo] / ((ANGLES[hi] - ANGLES[lo]) * a) if hi else 0.
    target = equivalent / angle
    if not .5 <= target <= 1.5:
      return False
    for row, weight in ((0, 1.), *self.rows(speed)):
      g = self.gain[row, :, side]
      n = self.support[row, :, side]
      error = target - (w * g[lo] + (1. - w) * g[hi])
      for j, fraction in ((lo, w), (hi, 1. - w)):
        vote = fraction * weight
        if vote > 0.:
          n[j] = min(180., n[j] + vote)
          step = vote / max(4., n[j]) * min(.1, max(-.1, error))
          g[j] = min(1.25, max(.75, g[j] + step))
    self.updates += 1
    return True

  def dump(self):
    return {"version": 1, "updates": self.updates, "gain": self.gain.tolist(), "support": self.support.tolist()}

  @classmethod
  def restore(cls, state):
    curve = cls()
    if state is None:
      return curve
    count = state["updates"]
    if state["version"] != 1 or type(count) is not int or not 0 <= count <= 10**12:
      raise ValueError
    curve.updates = count
    for key, low, high in (("gain", .75, 1.25), ("support", 0., 180.)):
      values = np.asarray(state[key], dtype=float)
      if values.shape != SHAPE or not (low <= values.min() and values.max() <= high):
        raise ValueError
      setattr(curve, key, values)
    return curve


class SteeringModelObserver:
  """Compare measured steering to simultaneous yaw, not a delayed controller command."""
  def __init__(self, cp, curve):
    self.curve = curve
    self.initial_updates = curve.updates
    self.vm = VehicleModel(cp)
    self.cars = deque(maxlen=32)
    self.params = deque(maxlen=12)
    self.window = deque(maxlen=32)
    self.last_hand = self.last_pose = -math.inf
    self.groups = defaultdict(Counter)
    self.rejected = Counter()
    self.samples = 0

  def interrupt(self, reason):
    self.rejected[reason] += 1
    self.window.clear()

  def feed(self, name, t, msg, valid, stream):
    if name == "carState":
      if not (valid and msg.canValid and not (msg.canTimeout or msg.standstill or msg.steerFaultTemporary or msg.steerFaultPermanent)
              and str(msg.gearShifter) in ("drive", "sport", "low", "eco", "manumatic") and 2.5 <= msg.vEgo <= 55 and abs(msg.steeringAngleDeg) < 720
              and abs(msg.steeringRateDeg) < 2000):
        self.cars.clear()
        return self.interrupt("car")
      if msg.steeringPressed or msg.steeringDisengage:
        self.last_hand = t
      self.cars.append((t, msg.vEgo, msg.steeringAngleDeg, msg.steeringRateDeg))
    elif name == "vehicleParameters":
      if not (valid and msg.valid and msg.sensorValid and msg.steerRatioValid and msg.stiffnessFactorValid and msg.angleOffsetValid
              and .1 < msg.steerRatio < 100 and .2 <= msg.stiffnessFactor <= 5 and abs(msg.roll) < PROBE_ROLL
              and abs(msg.angleOffsetDeg) < 20):
        self.params.clear()
        return self.interrupt("params")
      self.params.append((t, msg.steerRatio, msg.stiffnessFactor, msg.angleOffsetDeg, msg.roll))
    elif name == "deviceMotion":
      stamp = msg.timestamp * 1e-9
      if not (valid and msg.sensorsOK and msg.inputsOK and msg.posenetOK and msg.orientationNED.valid and msg.angularVelocityDevice.valid
              and stream.axis is not None and "extrinsicsCalibration" not in stream.blocked
              and 0 <= t - stream.stamps.get("extrinsicsCalibration", -math.inf) <= .8
              and self.last_pose < stamp and 0 <= t - stamp <= .12):
        return self.interrupt("pose")
      if stamp - self.last_pose > .1:
        self.window.clear()
      self.last_pose = stamp
      car = next((p for p in reversed(self.cars) if p[0] <= stamp), None)
      params = next((p for p in reversed(self.params) if p[0] <= stamp), None)
      if car is None or params is None or stamp - car[0] > .06 or stamp - params[0] > .15:
        return self.interrupt("history")
      omega = msg.angularVelocityDevice
      yaw = sum(a*b for a, b in zip(stream.axis, (omega.x, omega.y, omega.z), strict=True))
      sigma = math.hypot(*(a*b for a, b in zip(stream.axis, (omega.xStd, omega.yStd, omega.zStd), strict=True)))
      if not (abs(yaw) < 1 and sigma < .1):
        return self.interrupt("yaw")
      angle, rate, vertical = stream.project_motion(msg)
      hand = self.last_hand >= stamp - WINDOW or stream.contact(stamp - WINDOW, stamp) is not False
      self.measure(stamp, car, params, yaw, msg.orientationNED.xStd, angle, rate, vertical, hand, stream.learner.frozen)

  def measure(self, stamp, car, params, yaw, roll_std, roll, rate, vertical, hand, frozen):
    _, speed, steering, steering_rate = car
    _, ratio, stiffness, offset, bank = params
    angle = steering - offset
    if not abs(angle) <= ANGLES[-1]:
      return self.interrupt("angle")
    vm = self.vm
    vm.update_params(stiffness, ratio)
    try:
      factor = vm.curvature_factor(speed)
    except ZeroDivisionError:
      return self.interrupt("geometry")
    if not 0.01 < factor < 2.:
      return self.interrupt("geometry")
    # Same sign and units as controlsd.currentCurvature. Score before updating.
    base = -vm.calc_curvature(math.radians(angle), speed, bank)
    roll_term = -vm.roll_compensation(bank, speed)
    shared = roll_term - factor * math.radians(self.curve.wheel_angle(angle, speed, ratio, local=False))
    local = roll_term - factor * math.radians(self.curve.wheel_angle(angle, speed, ratio))
    measured = yaw / speed
    errors = tuple((k - measured) * speed**2 for k in (base, shared, local))
    self.samples += 1
    self.score("all", errors)
    self.score("over_45" if abs(steering) >= 45 else "under_45", errors)
    self.score("positive" if angle >= 0 else "negative", errors)
    self.score("near" if abs(angle) < 2 else "outer", errors)
    self.score(f"speed_{min(SPEEDS, key=lambda anchor: abs(anchor - speed * 3.6)):g}", errors)
    if hand:
      self.score("contact_or_unknown", errors)
      return self.interrupt("contact_or_unknown")
    if roll is None or not (0 <= roll_std < PROBE_STD and abs(roll - bank) <= ROLL_GAP and abs(rate) <= ROLL_RATE
                            and abs(vertical) < 1000 and abs(steering_rate) <= 5.):
      return self.interrupt("motion")
    # One vote per non-overlapping interval. Adjacent windows can still correlate.
    equivalent = math.degrees((roll_term - measured) * ratio / factor)
    self.window.append((stamp, angle, speed, equivalent, roll, vertical, bank))
    if stamp - self.window[0][0] < WINDOW:
      return
    window = np.asarray(self.window)
    self.window.clear()
    if (np.ptp(window[:, 1]) > max(.25, .02 * abs(angle)) or np.ptp(window[:, 2]) > .75 or
        np.ptp(window[:, 4]) > ROLL_GAP or np.std(window[:, 5]) > ROUGH):
      return self.interrupt("unsteady")
    self.score("steady", errors)
    if np.max(abs(window[:, [4, 6]])) > TRAIN_ROLL:
      self.score("banked", errors)
      return
    if frozen:
      return
    _, a, v, eq, *_ = np.median(window, axis=0)
    if not self.curve.learn(float(a), float(v), float(eq)):
      self.rejected["unresolved"] += 1

  def score(self, group, errors):
    row = self.groups[group]
    row["samples"] += 1
    for name, error in zip(("dbm", "angle", "angle_speed"), errors, strict=True):
      row[name] += abs(error)

  def report(self):
    return {"version": 4, "samples": self.samples, "updates": self.curve.updates, "updates_this_trip": self.curve.updates - self.initial_updates,
            "rejected": dict(self.rejected), "angle_deg": ANGLES.tolist(), "speed_kph": SPEEDS,
            "shared_deg": self.curve.knots(0.).tolist(), "speed_deg": [self.curve.knots(v / 3.6).tolist() for v in SPEEDS],
            "support": self.curve.support.tolist(),
            "mae_mps2": {group: {k: v if k == "samples" else v / row["samples"] for k, v in row.items()}
                         for group, row in self.groups.items()}}
