"""Online path tracking diagnostics. No actuator interface or command inversion.

All timestamps are monotonic seconds, speed in m/s, curvature in 1/m, yaw rate
in rad/s. Positive yaw and curvature have the controlsState convention.
"""
import json
import math
from collections import Counter, defaultdict, deque
from dataclasses import dataclass
from statistics import median

import numpy as np

from openpilot.selfdrive.locationd.steering_model import VARIANTS, SteeringCurve
from openpilot.selfdrive.locationd.steering_quality import Comparison, Quality


VERSION = 1
SPEEDS = tuple(range(20, 141, 20))  # km/h
CENTERS = tuple(math.sqrt(2) * 2**i * 1e-6 for i in range(12))
PHASES = ("center", "steady", "building", "returning", "reversing", "settling")
HISTORY = 48  # completed maneuvers per signed cell
FEATURES = 6
UNKNOWN = Quality()


@dataclass(frozen=True, slots=True)
class Sample:
  t: float
  speed: float
  desired: float
  model: float
  torque: float
  angle: float
  rate: float
  ratio: float
  stiffness: float
  offset: float
  roll: float
  delay: float
  mode: str
  pid: tuple[float, ...] = ()
  average: float | None = None


def classify(now: Sample, past: Sample) -> str:
  if now.desired * past.desired < 0:
    return "reversing"
  if abs(now.desired) < 16e-6:
    return "center"
  change = abs(now.desired) - abs(past.desired)
  threshold = max(15e-6, abs(now.desired) * 0.08)
  if abs(change) > threshold:
    return "building" if change > 0 else "returning"
  if abs(now.model - past.model) > threshold or abs(now.speed - past.speed) > 0.5:
    return "settling"
  return "steady"


def bracket(values, x):
  if x <= values[0]:
    return [(0, 1.)]
  for i, upper in enumerate(values[1:]):
    if x <= upper:
      f = (x - values[i]) / (upper - values[i])
      return [(i, 1. - f), (i + 1, f)]
  return [(len(values) - 1, 1.)]


def score(stats, dynamic, model, zero, static):
  stats["predictions"] += 1
  stats["dynamic_abs_error"] += dynamic
  stats["model_abs_error"] += model
  stats["zero_abs_error"] += zero
  if static is not None:
    stats["paired"] += 1
    stats["paired_dynamic_abs_error"] += dynamic
    stats["paired_model_abs_error"] += model
    stats["paired_zero_abs_error"] += zero
    stats["paired_static_abs_error"] += static


def means(stats):
  result = {}
  for key, value in stats.items():
    if key in ("samples", "predictions", "paired"):
      result[key] = value
    elif key.startswith("paired_"):
      result[key] = value / stats["paired"]
    elif key in ("dynamic_abs_error", "model_abs_error", "zero_abs_error"):
      result[key] = value / stats["predictions"]
    else:
      result[key] = value / stats["samples"]
  return result


class SteeringLearner:
  def __init__(self):
    self.cells = defaultdict(lambda: deque(maxlen=HISTORY))
    self.frozen = False
    self.trip = 1
    self.pending = defaultdict(list)
    self.end = None
    self.direction = 0
    self.quiet_since = None
    self.samples = 0
    self.roll_probes = 0
    self.rejected = Counter()
    self.phases = defaultdict(Counter)
    self.departures = defaultdict(Counter)
    self.delay_bins = defaultdict(Counter)
    self.maneuvers = defaultdict(Counter)
    self._maneuver = defaultdict(Counter)
    self.initial_count = 0
    self.same_session = None
    self.profile = {}
    self.previous_profile = {}
    self.session = ""
    self.gram = np.zeros((FEATURES, FEATURES))
    self.rhs = np.zeros(FEATURES)
    self.count = 0
    self.beta = np.zeros(FEATURES)
    self.comparison = Comparison()
    self.steering_curve = SteeringCurve()
    self.shadow_curve = SteeringCurve()
    self.steering_variants = {name: SteeringCurve() for name in VARIANTS}
    self.last = None
    self._curve = [None] * len(CENTERS)
    self._dirty = set(range(len(CENTERS)))

  def finish(self):
    """One vote per visited cell per maneuver, irrespective of dwell time."""
    for key, pairs in self.pending.items():
      if len(pairs) >= 3:
        # Fit through the origin in acceleration units. Never divide individual near-zero samples.
        x, y = np.asarray(pairs).T
        slope = float(x @ y) / float(x @ x)
        if abs(slope) <= 2.:
          self.cells[key].append((self.trip, slope))
          self._dirty.add(key[0])
        else:
          self.rejected["outlier_episode"] += 1
    self.pending.clear()
    # Each maneuver contributes once to each non-centre phase it visited.
    for phase_key, stats in self._maneuver.items():
      vote = means(stats)
      vote["predictions"] = 1
      if "paired" in vote:
        vote["paired"] = 1
      self.maneuvers[phase_key].update(vote)
    self._maneuver.clear()
    self.end = self.quiet_since = None
    self.direction = 0

  def _fit(self):
    """Partial pooling. Empty speed rows are explicitly marked as pooled."""
    if not self._dirty:
      return
    rows = self._curve.copy()
    for j in self._dirty:
      group = [list(self.cells.get((j, i, side), ())) for i in range(len(SPEEDS)) for side in (-1, 1)]
      all_values = [value for part in group for _, value in part]
      base = median(all_values) if all_values else None
      row = []
      for i in range(len(SPEEDS)):
        left, right = group[2*i:2*i+2]
        data = left + right
        n = len(data)
        trips = len({trip for trip, _ in data})
        values = [value for _, value in data]
        local = median(values) if n else None
        mad = median(abs(v - local) for v in values) if n else None
        # Evidence score, not a probability. Avoid overconfidence on a single route or turn direction.
        support = min(1., n / 12) * min(1., trips / 3) * min(1., min(len(left), len(right)) / 3)
        weight = support / (1. + (mad or 0.) * 5.)
        estimate = base if not n else base + weight * (local - base)
        row.append({
          "episodes": n, "trips": trips, "negative": len(left), "positive": len(right),
          "negative_median": median(v for _, v in left) if left else None,
          "positive_median": median(v for _, v in right) if right else None,
          "local": local, "mad": mad, "pooled": base, "confidence": weight, "relative_error": estimate,
        })
      rows[j] = row
    self._curve = rows
    self._dirty.clear()

  def relative_error(self, speed, curvature):
    if not CENTERS[0] <= abs(curvature) <= CENTERS[-1] or not SPEEDS[0] <= speed * 3.6 <= SPEEDS[-1]:
      return None
    if self._dirty:
      self._fit()
    result = 0.
    speeds = bracket(SPEEDS, speed * 3.6)
    for j, a in bracket(CENTERS, abs(curvature)):
      for i, b in speeds:
        if a * b > 0:
          value = self._curve[j][i]["relative_error"]
          if value is None:
            return None
          result += a * b * value
    return result

  def _solve(self):
    self.beta = np.linalg.solve(self.gram + 0.25 * np.eye(FEATURES), self.rhs)

  def observe(self, now: Sample, past: Sample, yaw: float, measured_speed: float, quality: Quality = UNKNOWN, *, probe=False):
    """Score the old estimate first. Only the response label may depend on the future."""
    phase = classify(now, past)
    v2 = now.speed ** 2
    target = now.desired * v2
    residual = (now.desired - yaw / measured_speed) * v2
    # Sign-symmetric online ridge regression, independent of the static estimate.
    # No torque magnitudes here: native units differ across platforms.
    x = np.array([target, target * abs(target), target * (now.speed - 20.) / 20.,
                  target - now.model * v2, (now.desired - past.desired) * v2, (now.model - past.model) * v2])
    prediction = float(self.beta @ x) if self.count >= 100 else None
    fixed, shadow = self.comparison.observe(now, past, phase, x, residual, prediction, quality, self.frozen, probe=probe)
    if probe:
      # Never advance the training cadence, maneuver state, cache or legacy scores.
      self.roll_probes += 1
      self.rejected["roll"] += 1
      return None

    if self.end is not None and (now.t - self.end > 0.15 or now.t <= self.end):
      self.finish()
    side = 1 if now.desired >= 0 else -1
    if phase == "center":
      if self.quiet_since is None:
        self.quiet_since = now.t
      if now.t - self.quiet_since > .5:
        self.finish()
    else:
      if self.direction and self.direction != side:
        self.finish()
      self.direction = side
      self.quiet_since = None
    self.end = now.t

    relative = self.relative_error(now.speed, now.desired)
    static = relative * target if relative is not None else None
    self.last = {"phase": phase, "target": target, "residual": residual, "static": static, "dynamic": prediction, "model_error": float(x[3])}
    self.last.update(reference=fixed, v3=shadow)
    phase_key = (now.mode, phase, side)
    stats = self.phases[phase_key]
    stats["samples"] += 1
    stats["abs_error"] += abs(residual)
    stats["projected_error"] += side * residual
    stats["torque_abs"] += abs(now.torque)
    stats["rate_abs"] += abs(now.rate)
    stats["angle_abs"] += abs(now.angle)
    stats["delay"] += now.delay
    for name, value in zip(("p", "i", "f"), now.pid, strict=False):
      stats[name + "_abs"] += abs(value)
    if prediction is not None:
      dynamic_error = abs(prediction - residual)
      model_error = abs(float(x[3]) - residual)
      zero_error = abs(residual)
      static_error = abs(static - residual) if static is not None else None
      score(stats, dynamic_error, model_error, zero_error, static_error)
      if phase != "center":
        score(self._maneuver[phase_key], dynamic_error, model_error, zero_error, static_error)
      if phase == "building" and abs(past.desired) < 16e-6:
        key = (now.mode, "from_center", side)
        score(self.departures[key], dynamic_error, model_error, zero_error, static_error)
        score(self._maneuver[key], dynamic_error, model_error, zero_error, static_error)
      # Nearest 50 ms of the selected delay, not an estimate of actual lag.
      delay_ms = round(now.delay * 20) * 50
      score(self.delay_bins[delay_ms], dynamic_error, model_error, zero_error, static_error)
    for key in ("ratio", "offset", "stiffness", "roll"):
      value = getattr(now, key)
      start, low, high, _ = self.profile.get(key, (value,) * 4)
      self.profile[key] = (start, min(low, value), max(high, value), value)
    self.samples += 1
    if self.frozen:
      return self.last
    if self.samples % 4 == 1:  # reduce serial correlation and bound numerical history
      decay = 0.9998
      self.gram = decay * self.gram + np.outer(x, x)
      self.rhs = decay * self.rhs + x * np.clip(residual, -.8, .8)
      self.count += 1
      if self.count % 20 == 0:
        self._solve()
        self.comparison.anchor(self.beta, self.count)

    # Avoid learning from sign changes, the unresolved center, or large transients.
    if phase == "steady" and abs(target) >= .02 and 20 <= now.speed * 3.6 <= 140 and 16e-6 <= abs(now.desired) <= .004096:
      j = min(11, int(math.log2(abs(now.desired) * 1e6)))
      i = min(range(len(SPEEDS)), key=lambda k: abs(SPEEDS[k] - now.speed * 3.6))
      points = self.pending[j, i, side]
      if len(points) < 80:
        points.append((target, residual))
    return self.last

  def report(self):
    if self._dirty:
      self._fit()

    def by_phase(groups):
      return {f"{mode}/{phase}/{side}": means(stats) for (mode, phase, side), stats in groups.items()}

    return {
      "version": VERSION, "evaluation_version": 3, "trip": self.trip, "accepted": self.samples, "rejected": dict(self.rejected),
      "comparison": self.comparison.report(), "roll_probes": self.roll_probes,
      "phases": by_phase(self.phases), "from_center": by_phase(self.departures), "maneuvers": by_phase(self.maneuvers),
      "delay_ms": {str(ms): means(stats) for ms, stats in self.delay_bins.items()},
      "updates_this_trip": self.count - self.initial_count, "same_training_session": self.same_session,
      "profile": self.profile, "previous_profile": self.previous_profile, "speed_kph": SPEEDS, "curvature": CENTERS,
      "cells": self._curve, "updates": self.count, "last": self.last,
    }

  def dump(self, key: str) -> bytes:
    cells = [[*cell, list(points)] for cell, points in self.cells.items() if points]
    state = {
      "version": VERSION, "key": key, "trip": self.trip, "count": self.count, "cells": cells, "session": self.session,
      "profile": self.previous_profile if self.frozen else self.profile or self.previous_profile,
      "gram": self.gram.tolist(), "rhs": self.rhs.tolist(),
      "comparison": self.comparison.dump(),
    }
    if self.shadow_curve.updates or self.steering_curve.updates or any(curve.updates for curve in self.steering_variants.values()):
      state["steering_model"] = self.steering_curve.dump()
      if self.shadow_curve.updates:
        state["steering_model"]["v5"] = self.shadow_curve.dump()
      state["steering_model"]["variants"] = {name: curve.dump() for name, curve in self.steering_variants.items() if curve.updates}
    return json.dumps(state, allow_nan=False, separators=(",", ":")).encode()

  @classmethod
  def restore(cls, key: str, raw: bytes | None, session: str = ""):
    result = cls()
    result.session = session
    if not raw:
      return result
    try:
      if len(raw) > 1_000_000:
        raise ValueError
      obj = json.loads(raw)
      if obj["version"] != VERSION or obj["key"] != key:
        raise ValueError
      trip, count = obj["trip"], obj["count"]
      if type(trip) is not int or type(count) is not int or not (1 <= trip <= 1_000_000 and 0 <= count <= 10**12):
        raise ValueError
      result.trip = trip if session and session == obj["session"] else trip + 1
      result.count = result.initial_count = count
      if session and obj["session"]:
        result.same_session = session == obj["session"]
      profile = obj["profile"]
      if not isinstance(profile, dict) or set(profile) - {"ratio", "offset", "stiffness", "roll"}:
        raise ValueError
      for values in profile.values():
        if not isinstance(values, list) or len(values) != 4 or not all(math.isfinite(v) for v in values):
          raise ValueError
      result.previous_profile = profile
      for j, i, side, points in obj["cells"]:
        if not (type(i) is int and type(j) is int and 0 <= j < 12 and 0 <= i < 7 and side in (-1, 1) and len(points) <= HISTORY):
          raise ValueError
        for t, value in points:
          if type(t) is not int or not 1 <= t <= trip or not isinstance(value, (int, float)) or not abs(value) <= 2:
            raise ValueError
          result.cells[j, i, side].append((t, float(value)))
      result.gram = np.asarray(obj["gram"], dtype=float)
      result.rhs = np.asarray(obj["rhs"], dtype=float)
      if result.gram.shape != (FEATURES, FEATURES) or result.rhs.shape != (FEATURES,):
        raise ValueError
      if not np.max(abs(result.gram)) < 1e9 or not np.max(abs(result.rhs)) < 1e9:
        raise ValueError
      if not np.allclose(result.gram, result.gram.T) or np.linalg.eigvalsh(result.gram).min() < -1e-6:
        raise ValueError
      result._solve()
      try:
        result.comparison.load(obj.get("comparison"), result.beta, count)
      except (ValueError, KeyError, TypeError, RecursionError, OverflowError, np.linalg.LinAlgError):
        result.comparison = Comparison()
        result.comparison.anchor(result.beta, count)
        result.rejected["comparison_reset"] += 1
      try:
        result.steering_curve = SteeringCurve.restore(obj.get("steering_model"))
      except (ValueError, KeyError, TypeError, RecursionError, OverflowError):
        result.rejected["steering_model_reset"] += 1
      model = obj.get("steering_model")
      if type(model) is dict:
        try:
          result.shadow_curve = SteeringCurve.restore(model.get("v5"))
        except (ValueError, KeyError, TypeError, AttributeError, RecursionError, OverflowError):
          result.rejected["steering_v5_reset"] += 1
        for name in VARIANTS:
          try:
            result.steering_variants[name] = SteeringCurve.restore(model.get("variants", {}).get(name))
          except (ValueError, KeyError, TypeError, AttributeError, RecursionError, OverflowError):
            result.rejected[f"steering_{name}_reset"] += 1
      return result
    except (ValueError, KeyError, TypeError, RecursionError, OverflowError, np.linalg.LinAlgError):
      result = cls()
      result.session = session
      result.rejected["cache_reset"] += 1
      return result
