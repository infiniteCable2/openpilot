"""V5: passive, time-aligned steering model. No actuator or controller output."""
import math
from collections import Counter, defaultdict, deque
from copy import deepcopy
from itertools import pairwise
from typing import NamedTuple

from openpilot.selfdrive.locationd.steering_model import MapTrial
from openpilot.selfdrive.locationd.steering_quality import PROBE_ROLL, TRAIN_ROLL

# Measured wheel angle -> yaw, not lagd's desired path -> yaw. Fixed before the test drives.
ALIGNMENT = .055
OPTIONAL = ("controlsStateIC", "carControlIC")


class Prediction(NamedTuple):
  t: float
  speed: float
  angle: float
  slope: float  # signed yaw rate per steering degree
  roll_yaw: float
  stock: float
  previous: float
  frozen: float
  online: float


def summarize(groups):
  return {key: {k: v if k == "samples" else v / row["samples"] for k, v in row.items()} for key, row in groups.items()}


def score(groups, group, **values):
  row = groups[group]
  row["samples"] += 1
  for key, value in values.items():
    row[key] += abs(value)


class Validation:
  """Bounded, paired diagnostics. A window gets one vote, regardless of curve count."""

  def __init__(self):
    self.timing = defaultdict(Counter)
    self.stats = defaultdict(Counter)
    self.start = None
    self.windows = defaultdict(Counter)
    self.block = defaultdict(Counter)

  def timing_grid(self, history, yaw, speed, groups):
    now = history[-1].t
    if now - history[0].t < .1:
      return
    errors = {}
    for delay in (0, 25, 40, 50, 55, 60, 65, 75, 100):
      target = now - delay * .001
      for a, b in pairwise(history):
        if a.t <= target <= b.t:
          predicted = a.stock + (b.stock - a.stock) * (target - a.t) / (b.t - a.t)
          errors[str(delay)] = (predicted - yaw) * speed
          break
      else:
        return
    for group in groups:
      score(self.timing, group, **errors)

  def compare(self, t, groups, errors):
    if self.start is None or t < self.start:
      self.start = t
      self.block.clear()
    if t >= self.start + 30.:
      for name, row in self.block.items():
        if row["samples"] < 150:
          continue
        votes = self.windows[name]
        votes["blocks"] += 1
        for model in ("v41", "frozen", "online"):
          delta = (row["aligned"] - row[model]) / row["samples"]
          votes[model + "_wins"] += int(delta > 1e-10)
          votes[model + "_losses"] += int(delta < -1e-10)
          votes[model + "_sum_gain_mps2"] += delta
      self.block.clear()
      self.start += 30. * int((t - self.start) / 30.)
    for name in groups:
      score(self.block, name, **errors)
      row = self.stats[name]
      row["samples"] += 1
      for model, error in errors.items():
        row[model + "_bias"] += error
        row[model + "_square"] += error**2

  def report(self):
    moments = {}
    for k, row in summarize(self.stats).items():
      moments[k] = {n.replace("_square", "_rmse"): math.sqrt(x) if n.endswith("_square") else x for n, x in row.items()}
    return {"timing_mae_mps2": summarize(self.timing), "moments_mps2": moments, "windows_30s": dict(self.windows)}


class SteeringShadow:
  """One independent V5 learner; compare against snapshots taken before this stream's first update."""

  def __init__(self, curve, previous, cp):
    self.trial = MapTrial(curve)
    self.frozen = deepcopy(curve)
    self.previous = deepcopy(previous)
    self.last_unstable = -math.inf
    self.history = deque(maxlen=6)
    self.groups = defaultdict(Counter)
    self.controls = defaultdict(Counter)
    self.signals = {}
    self.frames = deque(maxlen=96)
    self.validation = Validation()
    self.coverage = Counter()
    self.delay = None
    self.meb = (cp.brand == "volkswagen" and not cp.carFingerprint.startswith("FORD") and
                any(str(c.safetyModel) == "volkswagenMeb" for c in cp.safetyConfigs))

  def reset(self):
    self.history.clear()
    self.trial.window.clear()
    self.frames.clear()
    self.signals.clear()

  def feed(self, name, t, msg, valid):
    if name == "lateralDelay":
      self.delay = (t, msg.lateralDelay) if valid and str(msg.status) == "estimated" and .15 <= msg.lateralDelay <= .65 else None
      return
    # These messages are optional: invalid/missing IC telemetry never blocks a model sample.
    if name not in (*OPTIONAL, "carStateIC", "controlsState", "carControl"):
      return
    if not valid or (name in self.signals and t <= self.signals[name][0]):
      self.signals.clear()
      self.frames.clear()
      return
    if name == "carStateIC":
      self.signals[name] = t, msg.steeringCurvature
    elif name == "controlsStateIC":
      x = msg.curvatureLearning
      self.signals[name] = t, x.valid, x.desiredCurvature, x.correction
    elif name == "carControlIC":
      self.signals[name] = t, msg.rollCompensation, msg.curvatureControllerActive, msg.steerLimited
    elif name == "controlsState":
      state = msg.lateralControlState
      self.signals.pop(name, None)
      if state.which() == "curvatureState":
        x = state.curvatureState
        if x.active and not x.saturated:
          self.signals[name] = t, msg.desiredCurvature, msg.curvature, x.p, x.i
    else:
      # controlsd publishes carControl last. Never join arbitrary adjacent 100 Hz cycles.
      if not msg.latActive:
        self.frames.clear()
        return
      self.coverage["active"] += 1
      if not all(k in self.signals and 0 <= t - self.signals[k][0] < .008 for k in (*OPTIONAL, "controlsState")):
        self.coverage["incomplete_or_saturated"] += 1
        return
      _, desired, stock, p, i = self.signals["controlsState"]
      _, ok, target, correction = self.signals["controlsStateIC"]
      _, roll, enabled, limited = self.signals["carControlIC"]
      if not (ok and enabled and not limited and abs(desired - target) < 1e-7 and abs(stock - msg.currentCurvature) < 1e-7):
        self.coverage["unavailable_or_limited"] += 1
        return
      if not all(math.isfinite(x) for x in (desired, stock, p, i, correction, roll)):
        return
      qfk = None
      if self.meb and "carStateIC" in self.signals:
        stamp, curvature = self.signals["carStateIC"]
        if 0 <= t - stamp <= .025 and abs(curvature) <= .25:
          qfk = curvature - stock + roll
      self.coverage["matched"] += 1
      self.frames.append((t, desired - stock, p, i, correction, qfk, desired))

  def compare_control(self, stamp, speed, delta, band, yaw=None, contact="unknown"):
    # Approximate the instantaneous change of the estimator only. No simulated PID integration,
    # no change to steering timing, no assumption that the vehicle followed a different path.
    frame = next((f for f in reversed(self.frames) if f[0] <= stamp), None)
    if frame is None or stamp - frame[0] > .02:
      return
    _, error, p, i, correction, qfk, _ = frame
    scale = speed**2
    for group in ("all", band, "contact/" + contact):
      score(self.controls, group, pid_error=error * scale, shadow_error=(error - delta) * scale,
            pid_feedback=(p + i) * scale, p=p * scale, i=i * scale, curvatured=correction * scale, model_delta=delta * scale)
      if qfk is not None:
        score(self.controls, "qfk/" + group, stock=qfk * scale, shadow=(qfk - delta) * scale)
    # Native lag applies to the actual path target only, not to measured-angle predictions.
    if yaw is not None and self.delay is not None and 0 <= stamp - self.delay[0] <= .8:
      target = stamp - self.delay[1]
      old = next((f for f in reversed(self.frames) if f[0] <= target), None)
      if old is not None and target - old[0] <= .02:
        score(self.controls, "realized", tracking=(old[-1] * speed - yaw) * speed, curvatured=old[4] * scale)

  def observe(self, stamp, speed, angle, ratio, factor, roll_term, bank, yaw, roll, vertical, contact, moving, stable, frozen):
    if self.history and not 0 < stamp - self.history[-1].t <= .075:
      self.history.clear()
      self.trial.reject("gap")
    slope = -math.radians(factor) * speed / ratio
    roll_yaw = roll_term * speed
    stock = slope * angle + roll_yaw
    estimates = [roll_yaw + slope * curve.wheel_angle(angle, speed, 1.) for curve in (self.previous, self.frozen, self.trial.curve)]
    current = Prediction(stamp, speed, angle, slope, roll_yaw, stock, *estimates)
    self.history.append(current)
    band = "near" if abs(angle) < 2 else "outer"
    self.compare_control(stamp, speed, (current.online - stock) / speed, band, yaw, contact)
    motion = "moving" if moving else "slow"
    pace = "low" if speed < 10 else "medium" if speed < 20 else "fast"
    self.validation.timing_grid(self.history, yaw, speed, ("all", band, motion, pace))
    if not stable or contact == "unknown" or roll is None or not abs(roll) < PROBE_ROLL:
      self.last_unstable = stamp
      self.trial.reject("quality")
    target = stamp - ALIGNMENT
    while len(self.history) > 2 and self.history[1].t <= target:
      self.history.popleft()
    if self.history[0].t > target:
      return
    left, right = self.history[0], self.history[1]
    weight = (target - left.t) / (right.t - left.t)
    old = Prediction(*(a + weight * (b - a) for a, b in zip(left, right, strict=True)))
    # All predictions were stored before observing their response. Same rows for all methods.
    errors = {"dbm": (stock - yaw) * speed, "aligned": (old.stock - yaw) * speed, "v41": (old.previous - yaw) * speed,
              "frozen": (old.frozen - yaw) * speed, "online": (old.online - yaw) * speed}
    direction = "positive" if angle >= 0 else "negative"
    self.validation.compare(stamp, ("all", band, motion, pace, direction), errors)
    for group in ("all", band, motion, pace, direction, "contact/" + contact, "banked" if abs(bank) > TRAIN_ROLL else "flat",
                  f"{pace}/{band}", f"{band}/{direction}", f"{band}/contact/{contact}", "stable" if stable else "disturbed",
                  "over_45" if abs(angle) >= 45 else "under_45"):
      score(self.groups, group, **errors)

    if self.last_unstable >= left.t:
      return
    equivalent = (yaw - old.roll_yaw) / old.slope
    self.trial.observe((stamp, old.angle, old.speed, equivalent, roll, vertical, bank), frozen, False)

  def report(self):
    return {"version": 5, "alignment_ms": round(1000 * ALIGNMENT), "initial_updates": self.frozen.updates,
            "v41_initial_updates": self.previous.updates, **self.trial.report(),
            "mae_mps2": summarize(self.groups), "control_abs_mps2": summarize(self.controls),
            "control_coverage": dict(self.coverage), **self.validation.report()}
