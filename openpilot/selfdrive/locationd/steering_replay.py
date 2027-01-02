"""Evaluate the passive observer on one local route. No running manager, vehicle, or Params required."""
import argparse
import csv
import json
import math
from collections import Counter, defaultdict, deque
from pathlib import Path

import numpy as np
from opendbc.car.vehicle_model import create_dyn_state_matrices

from openpilot.cereal import log
from openpilot.selfdrive.locationd.steering_learner import SteeringLearner
from openpilot.selfdrive.locationd.steeringd import INPUTS, Stream, cache_key


class DynamicReplay:
  """Open-loop bicycle model: drive with measured steering and roll, never feed measured yaw back."""
  def __init__(self):
    self.groups = defaultdict(Counter)
    self.reset()

  def reset(self):
    self.last = None
    self.history = deque()

  def observe(self, vm, stamp, speed, angle, bank, yaw, static_error, large, moving):
    if not 0 < vm.j < 100:
      self.reset()
      return
    a, b = create_dyn_state_matrices(speed, vm)
    force = b @ np.array([math.radians(angle), bank])
    try:
      if self.last is None or not 0 < stamp - self.last <= .1:
        self.history.clear()
        self.state = np.linalg.solve(-a, force)
        self.start = stamp
      else:
        # Trapezoidal integration uses both endpoint speeds and actual pose intervals.
        h = (stamp - self.last) / 2
        self.state = np.linalg.solve(np.eye(2) - h * a, self.state + h * (self.derivative + force))
    except np.linalg.LinAlgError:
      self.reset()
      return
    if not np.isfinite(self.state).all() or abs(self.state[1]) > 5:
      self.reset()
      return
    self.last = stamp
    self.derivative = a @ self.state + force
    # Timing control: interpolate the stock prediction one nominal pose period back.
    # No measured yaw enters either trajectory, and no controller delay is changed.
    target = stamp - .05
    self.history.append((stamp, -vm.calc_curvature(math.radians(angle), speed, bank) * speed))
    while len(self.history) > 2 and self.history[1][0] <= target:
      self.history.popleft()
    if stamp - self.start < 1.:
      return
    (t0, y0), (t1, y1) = self.history[0], self.history[1]
    shifted_error = (y0 + (y1 - y0) * (target - t0) / (t1 - t0) - yaw) * speed
    # OpenDBC yaw has the opposite sign to calibrated device yaw.
    dynamic_error = (-self.state[1] - yaw) * speed
    for key in ("all", "over_45" if large else "under_45", "moving" if moving else "slow"):
      row = self.groups[key]
      row["samples"] += 1
      row["dbm"] += abs(static_error)
      row["dbm_50ms"] += abs(shifted_error)
      row["dynamic"] += abs(dynamic_error)

  def report(self):
    return {name: {k: v if k == "samples" else v / row["samples"] for k, v in row.items()} for name, row in self.groups.items()}


def events(path, preload_car_params=False):
  import zstandard

  with path.open("rb") as source, zstandard.ZstdDecompressor().stream_reader(source) as reader:
    data = reader.read()
  messages = [e for e in log.Event.read_multiple_bytes(data) if e.which() in (*INPUTS, "carParams")]
  messages.sort(key=lambda e: e.logMonoTime)
  if preload_car_params:
    # Only the constant vehicle configuration may precede the first sample.
    # Keep every measurement (including vehicleParameters) in original order.
    config = next((i for i, e in enumerate(messages) if e.which() == "carParams" and e.valid), None)
    if config is None:
      raise ValueError("Missing valid carParams in first segment")
    yield messages.pop(config)
  yield from messages


def replay(paths, trace=None, cache=None, frozen=False, *, preload_car_params=False, dynamics=False):
  stream = None
  identity = None
  dynamic = DynamicReplay() if dynamics else None
  for path in paths:
    for event in events(path, preload_car_params and stream is None):
      name = event.which()
      if name == "carParams":
        key = cache_key(event.carParams)
        if identity is not None and key != identity:
          raise ValueError("Mixed vehicle configurations")
        if stream is None:
          identity = key
          learner = SteeringLearner.restore(key, cache)
          if cache and learner.rejected["cache_reset"]:
            raise ValueError("Incompatible or invalid cache")
          learner.frozen = frozen
          stream = Stream(learner, event.carParams)
          if stream.model is not None:
            stream.model.dynamics = dynamic
      elif stream is not None:
        row = stream.feed(name, event.logMonoTime * 1e-9, getattr(event, name), event.valid)
        if row and trace is not None:
          trace.writerow([event.logMonoTime, row["phase"], row["target"], row["residual"], row["static"], row["dynamic"], row["model_error"],
                          row["reference"], row["v3"]])
  if stream is None:
    raise ValueError("Missing carParams")
  stream.learner.finish()
  report = stream.snapshot()
  if dynamic is not None:
    report["dynamic_mae_mps2"] = dynamic.report()
  return report, stream.learner.dump(identity)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("segments", type=Path, nargs="+", help="Chronological rlog.zst segments of one route")
  parser.add_argument("--out", type=Path, required=True, help="New directory for report, cache and time series")
  parser.add_argument("--cache", type=Path)
  parser.add_argument("--frozen", action="store_true", help="Evaluate a prior route without updating estimates")
  parser.add_argument("--dynamics", action="store_true", help="Compare steady and dynamic bicycle models offline on matched samples")
  parser.add_argument("--preload-car-params", action="store_true", help="Use the first segment's fixed carParams from its start")
  args = parser.parse_args()
  if args.frozen and args.cache is None:
    parser.error("--frozen requires --cache")
  args.out.mkdir(parents=True, exist_ok=False)
  with (args.out / "trace.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["logMonoTime", "phase", "target", "residual", "static", "dynamic", "model_error", "reference", "v3"])
    report, state = replay(args.segments, writer, args.cache.read_bytes() if args.cache else None, args.frozen,
                           preload_car_params=args.preload_car_params, dynamics=args.dynamics)
  (args.out / "report.json").write_text(json.dumps(report, allow_nan=False, indent=2))
  if not args.frozen:
    (args.out / "cache.json").write_bytes(state)
  print(f"Accepted {report['accepted']} samples. Report in {args.out}")
  if "steering_model" in report:
    model = report["steering_model"]
    print(f"V4: {model['samples']} comparisons, {model['updates_this_trip']} updates.")
    for name, variant in model["variants"].items():
      print(f"V4.1 {name}: {variant['updates_this_trip']} updates, {variant['updates']} total.")
    shadow = model["v5"]
    print(f"V5: {shadow['updates_this_trip']} updates, {shadow['updates']} total. Matched MAE (m/s²): {shadow['mae_mps2'].get('all', {})}")


if __name__ == "__main__":
  main()
