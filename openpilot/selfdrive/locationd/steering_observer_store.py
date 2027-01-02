"""Private diagnostics for steeringd. No settings from the steering controllers."""
import json
import math
import time
import uuid

ENABLE = "EnableSteeringObserver"
FREEZE = "SteeringObserverFrozen"
HUD = "ShowSteeringObserverStatus"
CACHE = "SteeringObserverCache"
REPORT = "SteeringObserverReport"
HISTORY = "SteeringObserverHistory"
GENERATION = "SteeringObserverGeneration"
STATUS = "SteeringObserverStatus"
KEEP = 6


def status_params():
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.params import Params
  return Params(Paths.shm_path() + "/steering_observer")


def encode(value):
  return json.dumps(value, allow_nan=False, separators=(",", ":")).encode()


def decode(raw):
  if not raw or len(raw) > 2_000_000:
    return None
  try:
    return json.loads(raw)
  except (TypeError, ValueError, RecursionError):
    return None


def number(value):
  return type(value) in (float, int) and abs(value) < 1e15 and math.isfinite(value)


def valid_report(report):
  if not isinstance(report, dict) or report.get("version") != 1 or not number(report.get("accepted")):
    return False
  if not number(report.get("roll_probes", 0)):
    return False
  model = report.get("steering_model", {})
  if not isinstance(model, dict) or not number(model.get("samples", 0)):
    return False
  cells = report.get("cells")
  if not isinstance(cells, list) or len(cells) != 12:
    return False
  for row in cells:
    if not isinstance(row, list) or len(row) != 7:
      return False
    for cell in row:
      if not isinstance(cell, dict) or not all(number(cell.get(k)) for k in ("episodes", "confidence", "trips")):
        return False
      if any(cell.get(k) is not None and not number(cell[k]) for k in ("local", "pooled")):
        return False
  for key in ("phases", "from_center", "maneuvers", "delay_ms"):
    rows = report.get(key, {} if key != "phases" else None)
    if not isinstance(rows, dict) or not all(isinstance(p, dict) and all(map(number, p.values())) for p in rows.values()):
      return False
  if report.get("evaluation_version") == 3:
    comparison = report.get("comparison")
    if not isinstance(comparison, dict) or not isinstance(comparison.get("groups"), dict):
      return False
    for row in comparison["groups"].values():
      if not isinstance(row, dict) or not all(map(number, row.values())):
        return False
  rejected = report.get("rejected")
  return isinstance(rejected, dict) and all(map(number, rejected.values()))


def read_reports(params):
  generation = params.get(GENERATION) or ""
  history = decode(params.get(HISTORY))
  candidates = [decode(params.get(REPORT)), *(history[:KEEP-1] if isinstance(history, list) else [])]
  return [r for r in candidates if valid_report(r)
          and (r["accepted"] > 0 or r.get("roll_probes", 0) > 0 or r.get("steering_model", {}).get("samples", 0) > 0)
          and r.get("generation", "") == generation]


def reset(params):
  # Fence off delayed shutdown writes from an older process before clearing this observer only.
  params.put(GENERATION, uuid.uuid4().hex, block=True)
  params.put_bool(FREEZE, False, block=True)
  for key in (CACHE, REPORT, HISTORY):
    params.remove(key)


class Recorder:
  def __init__(self, params, key, generation, live):
    self.params, self.key, self.generation, self.live = params, key, generation, live
    self.started = int(time.time())  # noqa: TID251 - wall time for the trip label only
    self.previous_count = 0
    self.archived = False

  def heartbeat(self, learner):
    if self.live is not None:
      self.live.put(STATUS, encode([time.monotonic(), learner.samples, learner.samples > self.previous_count, learner.frozen]))
      self.previous_count = learner.samples

  def save(self, stream, final=False):
    if self.live is not None and final:
      self.live.remove(STATUS)
    if (self.params.get(GENERATION) or "") != self.generation:
      return
    if not stream.learner.samples and not stream.learner.roll_probes and not (stream.model and stream.model.samples):
      return
    if not self.archived:
      reports = read_reports(self.params)
      self.params.put(HISTORY, encode(reports[:KEEP-1]), block=True)
      self.archived = True
    report = stream.snapshot()
    report.update(started=self.started, frozen=stream.learner.frozen, generation=self.generation, complete=final)
    self.params.put(REPORT, encode(report), block=final)
    model = report.get("steering_model", {})
    learned = (model.get("updates_this_trip") or model.get("v5", {}).get("updates_this_trip") or
               any(v["updates_this_trip"] for v in model.get("variants", {}).values()))
    if not stream.learner.frozen and (stream.learner.samples or learned):
      self.params.put(CACHE, stream.learner.dump(self.key), block=final)
