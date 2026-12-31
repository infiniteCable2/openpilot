"""Evaluate the passive observer on one local route. No running manager, vehicle, or Params required."""
import argparse
import csv
import json
from pathlib import Path

from openpilot.cereal import log
from openpilot.selfdrive.locationd.steering_learner import SteeringLearner
from openpilot.selfdrive.locationd.steeringd import INPUTS, Stream, cache_key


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


def replay(paths, trace=None, cache=None, frozen=False, *, preload_car_params=False):
  stream = None
  identity = None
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
      elif stream is not None:
        row = stream.feed(name, event.logMonoTime * 1e-9, getattr(event, name), event.valid)
        if row and trace is not None:
          trace.writerow([event.logMonoTime, row["phase"], row["target"], row["residual"], row["static"], row["dynamic"], row["model_error"],
                          row["reference"], row["v3"]])
  if stream is None:
    raise ValueError("Missing carParams")
  stream.learner.finish()
  return stream.snapshot(), stream.learner.dump(identity)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("segments", type=Path, nargs="+", help="Chronological rlog.zst segments of one route")
  parser.add_argument("--out", type=Path, required=True, help="New directory for report, cache and time series")
  parser.add_argument("--cache", type=Path)
  parser.add_argument("--frozen", action="store_true", help="Evaluate a prior route without updating estimates")
  parser.add_argument("--preload-car-params", action="store_true", help="Use the first segment's fixed carParams from its start")
  args = parser.parse_args()
  if args.frozen and args.cache is None:
    parser.error("--frozen requires --cache")
  args.out.mkdir(parents=True, exist_ok=False)
  with (args.out / "trace.csv").open("w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["logMonoTime", "phase", "target", "residual", "static", "dynamic", "model_error", "reference", "v3"])
    report, state = replay(args.segments, writer, args.cache.read_bytes() if args.cache else None, args.frozen,
                           preload_car_params=args.preload_car_params)
  (args.out / "report.json").write_text(json.dumps(report, allow_nan=False, indent=2))
  if not args.frozen:
    (args.out / "cache.json").write_bytes(state)
  print(f"Accepted {report['accepted']} samples. Report in {args.out}")
  if "steering_model" in report:
    model = report["steering_model"]
    print(f"V4: {model['samples']} comparisons, {model['updates_this_trip']} updates.")


if __name__ == "__main__":
  main()
