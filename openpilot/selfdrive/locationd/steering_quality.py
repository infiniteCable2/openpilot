"""Passive V3 comparison. The reference and both residual fits are diagnostic only."""
import math
from collections import Counter, defaultdict
from dataclasses import dataclass

import numpy as np


NEAR = 64e-6
MIN_UPDATES = 20
DIM = 4
TRAIN_ROLL = math.radians(2.)
# Mirror paramsd's observation envelope, not a new training threshold.
PROBE_ROLL = math.radians(10.)
PROBE_STD = math.radians(1.5)
ROLL_GAP = math.radians(.5)
ROLL_RATE = math.radians(3.)
ROUGH = .5


@dataclass(frozen=True, slots=True)
class Quality:
  touch: bool | None = None
  roll: float | None = None
  rate: float | None = None
  vertical_std: float | None = None
  yaw_std: float | None = None
  filtered_roll: float | None = None
  roll_group: str | None = None


class ResidualFit:
  """Small ridge correction to a fixed prediction. No sharing, not even decay, between bands."""
  def __init__(self):
    self.gram = np.zeros((DIM, DIM))
    self.rhs = np.zeros(DIM)
    self.beta = np.zeros(DIM)
    self.updates = 0
    self.eligible = 0

  def solve(self):
    self.beta = np.linalg.solve(self.gram + .25 * np.eye(DIM), self.rhs)

  def learn(self, features, error):
    self.eligible += 1
    if self.eligible % 4 != 1:
      return
    self.gram *= .9998
    self.gram += np.outer(features, features)
    self.rhs *= .9998
    self.rhs += features * min(.8, max(-.8, error))
    self.updates += 1
    if self.updates % MIN_UPDATES == 0:
      self.solve()

  def dump(self):
    return {"gram": self.gram.tolist(), "rhs": self.rhs.tolist(), "eligible": self.eligible}

  def load(self, obj):
    self.eligible = obj["eligible"]
    if type(self.eligible) is not int or not 0 <= self.eligible <= 4 * 10**12:
      raise ValueError
    self.updates = (self.eligible + 3) // 4
    self.gram = np.asarray(obj["gram"], dtype=float)
    self.rhs = np.asarray(obj["rhs"], dtype=float)
    if self.gram.shape != (DIM, DIM) or self.rhs.shape != (DIM,) or not np.max(abs(self.rhs)) < 1e9:
      raise ValueError
    if not np.max(abs(self.gram)) < 1e9 or not np.allclose(self.gram, self.gram.T) or np.linalg.eigvalsh(self.gram).min() < -1e-6:
      raise ValueError
    self.solve()


class Comparison:
  def __init__(self):
    self.reference = None
    self.reference_count = 0
    self.fits = {"near": ResidualFit(), "outer": ResidualFit()}
    self.stats = defaultdict(Counter)
    self.motion = {}

  def anchor(self, beta, count):
    if self.reference is None and count >= 100:
      self.reference = beta.copy()
      self.reference_count = count

  def track(self, name, value):
    if value is not None and math.isfinite(value):
      n, total, low, high, first, _ = self.motion.get(name, (0, 0., value, value, value, value))
      self.motion[name] = (n + 1, total + value, min(low, value), max(high, value), first, value)

  def training_groups(self, now, past, phase, q, band):
    gap = q.roll - q.filtered_roll if q.roll is not None and q.filtered_roll is not None else None
    self.track("roll_gap_abs", abs(gap) if gap is not None else None)
    self.track("calibrated_roll", q.roll)
    self.track("roll_rate_abs", abs(q.rate) if q.rate is not None else None)
    self.track("vertical_std", q.vertical_std)
    self.track("yaw_std", q.yaw_std)
    if now.average is not None:
      self.track("offset_average_deg", now.average)
      self.track("offset_short_deg", now.offset - now.average)

    touch = "unknown" if q.touch is None else "slight" if q.touch else "clear"
    groups = ["all", band, touch, phase, "positive" if now.desired >= 0 else "negative"]
    if phase == "building" and abs(past.desired) < 16e-6:
      groups.append("from_center")
    if gap is None or q.rate is None or q.vertical_std is None or q.yaw_std is None:
      motion = "incomplete"
    else:
      # Provisional diagnostic boundaries. Keep individual flags as well as their union.
      flags = []
      if abs(gap) > ROLL_GAP:
        flags.append("roll_gap")
      if abs(q.rate) > ROLL_RATE:
        flags.append("rolling")
      if q.vertical_std > ROUGH:
        flags.append("rough")
      # Sensor uncertainty has a device-specific floor. Stratify within V2's
      # validated envelope instead of treating a fixed floor as rough motion.
      groups.append(f"yaw_std_mrad_s/{round(q.yaw_std * 1000)}")
      groups.extend(flags)
      motion = "disturbed" if flags else "quiet"
    groups.append(motion)
    stable_band = (abs(past.desired) < NEAR) == (band == "near")
    if band == "near" and max(abs(now.model), abs(past.model)) >= NEAR:
      stable_band = False
    eligible = touch == "clear" and motion == "quiet" and stable_band
    if eligible:
      groups.append("eligible")
    return groups, eligible

  def observe(self, now, past, phase, x, residual, online, quality, frozen, *, probe=False):
    # Motion at response is a label for retrospective grouping, never a predictor.
    band = "near" if abs(now.desired) < NEAR else "outer"
    fit = self.fits[band]
    groups, eligible = ([], False) if probe else self.training_groups(now, past, phase, quality, band)
    if quality.roll_group is not None:
      groups.append(quality.roll_group)
      groups.append(f"{quality.roll_group}/{band}")
    reference = prediction = None
    if online is not None and self.reference is not None:
      reference = float(self.reference @ x)
      # Small intercept for a persistent signed bias, not a physical steering zero.
      features = np.array([.05, x[0], x[3], x[4]])
      if fit.updates >= MIN_UPDATES:
        prediction = reference + float(fit.beta @ features)
      if eligible and not frozen:
        fit.learn(features, residual - reference)
    for group in groups:
      row = self.stats[group]
      row["samples"] += 1
      if group.startswith("roll/"):
        row["path_abs_sum"] += abs(residual)
        row["path_signed_sum"] += residual
      if reference is not None:
        row["baseline"] += 1
        row["online_error"] += abs(online - residual)
        row["fixed_error"] += abs(reference - residual)
      if prediction is not None:
        row["predictions"] += 1
        row["zero_abs_error"] += abs(residual)
        row["dynamic_abs_error"] += abs(online - residual)
        row["reference_abs_error"] += abs(reference - residual)
        row["v3_abs_error"] += abs(prediction - residual)
    return reference, prediction

  def report(self):
    rows = {}
    for group, stats in self.stats.items():
      row = dict(stats)
      if group.startswith("roll/"):
        row["path_mae"] = row.pop("path_abs_sum") / row["samples"]
        row["path_bias"] = row.pop("path_signed_sum") / row["samples"]
      for key in row:
        if key.endswith("_error"):
          row[key] /= stats["predictions" if key.endswith("_abs_error") else "baseline"]
      rows[group] = row
    motion = {key: {"n": n, "mean": total / n, "min": low, "max": high, "first": first, "last": last}
              for key, (n, total, low, high, first, last) in self.motion.items()}
    return {"reference_count": self.reference_count, "updates": {k: v.updates for k, v in self.fits.items()},
            "motion": motion, "groups": rows}

  def dump(self):
    if self.reference is None:
      return None
    return {"reference": self.reference.tolist(), "count": self.reference_count,
            "fits": {k: v.dump() for k, v in self.fits.items()}}

  def load(self, obj, beta, count):
    if obj is None:
      self.anchor(beta, count)
      return
    self.reference_count = obj["count"]
    self.reference = np.asarray(obj["reference"], dtype=float)
    if type(self.reference_count) is not int or not 100 <= self.reference_count <= count:
      raise ValueError
    if self.reference.shape != beta.shape or not np.max(abs(self.reference)) < 1e9:
      raise ValueError
    for name, fit in self.fits.items():
      fit.load(obj["fits"][name])
