"""Opt-in, RAM-only observations. No remote actions or notifications."""
from collections import deque
from concurrent.futures import Future
from queue import Empty, Queue
from threading import Event, Lock, Thread
import time
import uuid

from openpilot.sunnypilot.openclaw.sensors import ReadingError
from openpilot.sunnypilot.openclaw.vehicle import Samples, allowed, timestamp

EVENT_NAMES = ("stockAeb", "stockFcw", "fcw")
EVENT_TTL = 60
PARKED_TTL = 24 * 3600


class Observations:
  def __init__(self):
    self.lock = Lock()
    self.stop = Event()
    self.requests = Queue(maxsize=1)
    self.recent = deque(maxlen=16)
    self.previous = set()
    self.last_event = None
    self.last_vehicle = None
    self.parked = None
    self.last_device = None

  def clear(self, events, parked):
    with self.lock:
      now = time.monotonic()
      while self.recent and now - self.recent[0][0] > EVENT_TTL:
        self.recent.popleft()
      if self.parked and now - self.parked[0] > PARKED_TTL:
        self.parked = None
      if not events:
        self.recent.clear()
        self.previous.clear()
        self.last_event = None
      if not parked:
        self.parked = self.last_vehicle = self.last_device = None

  def observe(self, names, when):
    active = set(names).intersection(EVENT_NAMES)
    with self.lock:
      if self.last_event is not None and when <= self.last_event:
        return
      baseline = self.last_event is None or when - self.last_event > 2.0
      for name in EVENT_NAMES:
        if name in active and name not in self.previous:
          self.recent.append((when, {"id": uuid.uuid4().hex, "name": name, "alreadyActive": baseline}))
      self.previous = active
      self.last_event = when

  def sample_vehicle(self, sm, now):
    with self.lock:
      stamp = sm.logMonoTime["deviceState"] / 1e9
      if not sm.valid["deviceState"] or not 0 <= now - stamp <= 1.5:
        self.last_vehicle = self.last_device = None
        return
      started = sm["deviceState"].started
      self.last_device = (stamp, started)
      if not started:
        if self.last_vehicle and now - self.last_vehicle[0] <= 3:
          self.parked = self.last_vehicle
        self.last_vehicle = None
        return
      self.parked = None
      sample = sm.logMonoTime["carState"] / 1e9
      if not sm.valid["carState"] or not 0 <= now - sample <= 0.3:
        return
      cs = sm["carState"]
      if cs.canValid and not cs.canTimeout:
        self.last_vehicle = (sample, {"doorOpen": cs.doorOpen, "parkingBrake": cs.parkingBrake,
                                      "gear": str(cs.gearShifter), "standstill": cs.standstill})

  def read(self, name):
    with self.lock:
      now = time.monotonic()
      if name == "vehicle_parked":
        if (not self.parked or now - self.parked[0] > PARKED_TTL or not self.last_device or
            self.last_device[1] or now - self.last_device[0] > 1.5):
          raise ReadingError("UNAVAILABLE", "No recent pre-offroad snapshot")
        data = {"historical": True, "sampleAgeMs": round((now - self.parked[0]) * 1000), **self.parked[1]}
      else:
        data = {"observing": self.last_event is not None and now - self.last_event <= 2,
                "events": [dict(info, ageMs=round((now - when) * 1000))
                           for when, info in self.recent if 0 <= now - when <= EVENT_TTL]}
      return {"action": name, "timestamp": timestamp(), "data": data}

  def snapshot(self, topics):
    result = Future()
    self.requests.put_nowait((Samples(topics), result, time.monotonic() + 1.25))
    return result.result(timeout=2)

  def run(self, params):
    # One owner per socket for the process lifetime. Re-subscribing for each query
    # would exhaust msgq's reader slots and evict unrelated subscribers.
    sockets = {}
    while not self.stop.is_set():
      try:
        self._listen(params, sockets)
      except Exception:
        self.clear(False, False)
        self.stop.wait(2)

  def _listen(self, params, sockets):
    check_at = sample_at = events_since = 0.
    events = parked = False
    parking = Samples(("deviceState", "carState"))
    pending = None
    while not self.stop.is_set():
      now = time.monotonic()
      if now >= check_at:
        enabled = params.get_bool("ICOpenClawNode")
        if not events:
          events_since = now
        events = enabled and allowed("vehicle_events", params)
        parked = enabled and allowed("vehicle_parked", params)
        self.clear(events, parked)
        if not parked and parking:
          parking = Samples(("deviceState", "carState"))
        check_at = now + 1

      if pending is None:
        try:
          pending = self.requests.get(timeout=0.1 if events else 0.45 if parked else 1)
        except Empty:
          pass
      now = time.monotonic()
      sample = parked and now >= sample_at
      topics = set(pending[0].seen) if pending else set()
      if sample:
        topics.update(parking.seen)
      if events:
        topics.add("onroadEvents")
      if not topics:
        continue
      from openpilot.cereal import messaging
      for topic in topics:
        # selfdrived publishes on change and at 1 Hz. Keep short warning pulses.
        if topic not in sockets:
          sockets[topic] = messaging.sub_sock(topic, conflate=topic != "onroadEvents")
        for _ in range(64 if topic == "onroadEvents" else 1):
          msg = messaging.recv_one_or_none(sockets[topic])
          if msg is None:
            break
          if pending and topic in pending[0].seen:
            pending[0].add(topic, msg)
          if sample and topic in parking.seen:
            parking.add(topic, msg)
          if events and topic == "onroadEvents" and msg.valid:
            when = msg.logMonoTime / 1e9
            if events_since <= when and 0 <= time.monotonic() - when <= 2:
              self.observe((str(e.name) for e in msg.onroadEvents), when)
      if sample:
        self.sample_vehicle(parking, time.monotonic())
        # Do not keep a whole carState between observations or after going offroad.
        parking.pop("carState", None)
        parking.valid["carState"] = False
        sample_at = now + 0.45
      if pending:
        samples, result, deadline = pending
        if samples.ready() or now >= deadline:
          result.set_result(samples)
          pending = None
        else:
          self.stop.wait(0.04)

  def start(self, params):
    worker = Thread(target=self.run, args=(params,), name="onboard-events", daemon=True)
    worker.start()
    return worker
