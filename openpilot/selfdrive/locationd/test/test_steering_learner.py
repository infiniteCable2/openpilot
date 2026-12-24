import json
import math
import unittest
from dataclasses import replace
from unittest.mock import Mock

import numpy as np
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.selfdrive.locationd.steering_learner import CENTERS, HISTORY, Sample, SteeringLearner, classify
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, FREEZE, GENERATION, HISTORY as ARCHIVE, REPORT, STATUS, Recorder, read_reports, reset
from openpilot.selfdrive.locationd.steeringd import Stream, cache_key, run, yaw_axis


def sample(t=10., k=.00025):
  return Sample(t, 20., k, k, 0., 0., 0., 14., 1., 0., 0., .3, "angleState")


def episode(learner, k, error=.2, n=10):
  for i in range(n):
    point = sample(10 + i * .05, k)
    learner.observe(point, replace(point, t=point.t - .2), k * (1 - error) * 20., 20.)
  learner.finish()


class TestLearner(unittest.TestCase):
  def test_constant_fraction_survives_interpolation(self):
    model = SteeringLearner()
    for k in CENTERS[6:9]:
      for sign in (-1, 1):
        episode(model, sign * k)
    for k in (CENTERS[6], 128e-6, CENTERS[7], 256e-6):
      self.assertAlmostEqual(model.relative_error(20., k), .2)
    self.assertIsNone(model.relative_error(20., 0.))
    self.assertIsNone(model.relative_error(45., 128e-6))
    self.assertIsNone(model.relative_error(20., 32e-6))

  def test_phase_and_zero(self):
    point = sample()
    for k, phase in [(0., "center"), (-.0002, "reversing"), (.0004, "building"), (.0001, "returning"), (.00025, "steady")]:
      self.assertEqual(classify(sample(k=k), point), phase)
    self.assertEqual(classify(replace(point, model=0.), point), "settling")
    m = SteeringLearner()
    episode(m, 0.)
    self.assertFalse(m.cells)

  def test_evidence(self):
    model = SteeringLearner()
    episode(model, .0002, n=2000)
    self.assertEqual(len(model.cells[7, 3, 1]), 1)
    self.assertEqual(model.report()["cells"][7][3]["confidence"], 0.)
    for _ in range(3):
      model = SteeringLearner.restore("a", model.dump("a"))
      for _ in range(3):
        episode(model, -.0002, .15)
        episode(model, .0002, .25)
    cell = model.report()["cells"][7][3]
    self.assertGreater(cell["confidence"], .5)
    self.assertAlmostEqual(cell["negative_median"], .15)
    self.assertAlmostEqual(cell["positive_median"], .25)
    self.assertEqual(model.report()["cells"][7][1]["confidence"], 0.)
    for _ in range(HISTORY + 1):
      episode(model, .0002)
    self.assertEqual(len(model.cells[7, 3, 1]), HISTORY)

  def test_cache(self):
    m = SteeringLearner()
    episode(m, .0002)
    raw = m.dump("a")
    restored = SteeringLearner.restore("a", raw)
    self.assertEqual(restored.cells, m.cells)
    self.assertTrue(np.allclose(restored.gram, m.gram))
    for payload in (raw, b"{", b"[]", b"null", b"x"*1_000_001, raw.replace(b'"key":"a"', b'"key":"b"').replace(b'"gram":[', b'"gram":[NaN,')):
      bad = SteeringLearner.restore("b", payload)
      self.assertFalse(bad.cells)
      self.assertEqual(bad.rejected["cache_reset"], 1)
    cp = car.CarParams.new_message(carFingerprint="A", carVin="vehicle1")
    key = cache_key(cp)
    cp.carVin = "vehicle2"
    self.assertNotEqual(key, cache_key(cp))
    self.assertNotIn("vehicle1", key)

  def test_prediction_before_training(self):
    learner = SteeringLearner()
    episode(learner, .00025, n=1000)
    a, b = [SteeringLearner.restore("key", learner.dump("key")) for _ in range(2)]
    y1 = a.observe(sample(), sample(9.8), .004, 20.)
    y2 = b.observe(sample(), sample(9.8), -.004, 20.)
    self.assertEqual(y1["dynamic"], y2["dynamic"])
    self.assertNotEqual(y1["residual"], y2["residual"])
    self.assertAlmostEqual(y1["dynamic"], .02, delta=.004)
    b.frozen = True
    initial = b.dump("key")
    episode(b, .00045, n=100)
    self.assertEqual(initial, b.dump("key"))


def messages(mode="curvatureState"):
  cs = log.ControlsState.new_message(desiredCurvature=.00025, curvature=.00022)
  cs.lateralControlState.init(mode).active = True
  return {
    "carState": car.CarState.new_message(canValid=True, vEgo=20.),
    "carControl": car.CarControl.new_message(latActive=True),
    "vehicleParameters": log.VehicleParameters.new_message(valid=True, sensorValid=True, steerRatio=14., stiffnessFactor=1.),
    "lateralDelay": log.LateralDelay.new_message(lateralDelay=.30, status="estimated"),
    "extrinsicsCalibration": log.ExtrinsicsCalibration.new_message(calStatus="calibrated", rpyCalib=[0., 0., 0.]),
    "controlsState": cs,
    "deviceMotion": log.DeviceMotion.new_message(sensorsOK=True, inputsOK=True, posenetOK=True,
                                                 orientationNED={"valid": True}, angularVelocityDevice={"z": .004, "valid": True}),
  }


def drive(stream, msgs, start=0, stop=160):
  for i in range(start, stop):
    t = 10 + i * .01
    for name, msg in msgs.items():
      if name in ("extrinsicsCalibration", "lateralDelay") and i % 25:
        continue
      if name in ("deviceMotion", "vehicleParameters") and i % 5:
        continue
      if name == "deviceMotion":
        msg.timestamp = round((t - .025) * 1e9)
      stream.feed(name, t, msg)


class TestStream(unittest.TestCase):
  def test_modes(self):
    for mode in ("pidState", "torqueState", "angleState", "curvatureState"):
      with self.subTest(mode=mode):
        stream = Stream(SteeringLearner())
        drive(stream, messages(mode))
        self.assertGreater(stream.learner.samples, 12)
        self.assertAlmostEqual(stream.learner.last["residual"], .02)
        report = stream.snapshot()
        self.assertEqual(report["mode"], mode)
        self.assertEqual("i_abs" in next(iter(report["phases"].values())), mode != "angleState")
        json.dumps(report, allow_nan=False)
        params = Mock()
        params.get.return_value = None
        Recorder(params, "abc", "", None).save(stream)
        self.assertEqual([c.args[0] for c in params.put.call_args_list], [ARCHIVE, REPORT, CACHE])

  def test_command_is_in_the_past(self):
    msgs = messages()
    stream = Stream(SteeringLearner())
    drive(stream, msgs, 0, 100)
    msgs["controlsState"].desiredCurvature = -.00025
    drive(stream, msgs, 100, 120)
    self.assertAlmostEqual(stream.learner.last["target"], .1)
    drive(stream, msgs, 120, 146)
    self.assertAlmostEqual(stream.learner.last["target"], -.1)
    self.assertEqual(stream.learner.last["phase"], "reversing")

  def test_invalid_inputs(self):
    for service, key, value in [("carState", "steeringPressed", True), ("carState", "steeringDisengage", True),
                                ("carState", "leftBlinker", True), ("carState", "canValid", False),
                                ("carState", "steeringTorque", math.nan), ("carControl", "latActive", False),
                                ("lateralDelay", "status", "invalid"), ("extrinsicsCalibration", "calStatus", "uncalibrated"),
                                ("deviceMotion", "sensorsOK", False), ("vehicleParameters", "roll", .1),
                                ("controlsState", "desiredCurvature", math.inf), ("controlsState", "desiredCurvature", .004)]:
      with self.subTest(key=key):
        msgs = messages()
        setattr(msgs[service], key, value)
        stream = Stream(SteeringLearner())
        drive(stream, msgs)
        self.assertEqual(stream.learner.samples, 0)
        self.assertTrue(stream.learner.rejected)

  def test_transient_override(self):
    msgs = messages()
    stream = Stream(SteeringLearner())
    drive(stream, msgs)
    n = stream.learner.samples
    msgs["carState"].steeringPressed = True
    drive(stream, msgs, 160, 161)
    msgs["carState"].steeringPressed = False
    drive(stream, msgs, 161, 360)
    self.assertEqual(n, stream.learner.samples)
    drive(stream, msgs, 360, 390)
    self.assertGreater(stream.learner.samples, n)

  def test_saturated_or_stale(self):
    msgs = messages()
    stream = Stream(SteeringLearner())
    msgs["controlsState"].lateralControlState.curvatureState.saturated = True
    drive(stream, msgs)
    self.assertEqual(stream.learner.samples, 0)
    msgs["controlsState"].lateralControlState.curvatureState.saturated = False
    del msgs["lateralDelay"]
    # The last 4 Hz update at 11.50 s remains usable for 0.8 s.
    drive(stream, msgs, 160, 231)
    accepted = stream.learner.samples
    self.assertGreater(accepted, 0)
    drive(stream, msgs, 231, 340)
    self.assertEqual(stream.learner.samples, accepted)
    self.assertGreater(stream.learner.rejected["stale"], 0)

  def test_daemon_persists_on_exit(self):
    class FakeSubMaster(dict):
      frame = 0

      def update(self):
        if self.frame == 160:
          raise KeyboardInterrupt
        stamp = 10_000_000_000 + self.frame * 10_000_000
        self["deviceMotion"].timestamp = stamp - 25_000_000
        self.valid = self.alive = dict.fromkeys(self, True)
        self.logMonoTime = dict.fromkeys(self, stamp)
        self.updated = dict.fromkeys(self, True)
        self.updated["deviceMotion"] = self.frame % 5 == 0
        self.frame += 1

    stream = Stream(SteeringLearner())
    params = Mock()
    params.get.return_value = None
    with self.assertRaises(KeyboardInterrupt):
      run(FakeSubMaster(messages("torqueState")), Recorder(params, "key", "", None), stream)
    calls = dict(c.args for c in params.put.call_args_list)
    self.assertEqual(set(calls), {ARCHIVE, REPORT, CACHE})
    self.assertGreater(json.loads(calls[REPORT])["accepted"], 0)
    self.assertTrue(SteeringLearner.restore("key", calls[CACHE]).cells)

  def test_clock_and_gaps(self):
    stream = Stream(SteeringLearner())
    msgs = messages()
    drive(stream, msgs)
    n = stream.learner.samples
    stream.feed("carState", 11.4, msgs["carState"])
    self.assertFalse(stream.history)
    self.assertEqual(stream.learner.rejected["clock"], 1)
    drive(stream, msgs, 210, 230)
    self.assertEqual(stream.learner.samples, n)

  def test_restored_route(self):
    model = SteeringLearner.restore("cp", None, "route")
    episode(model, .0002)
    same = SteeringLearner.restore("cp", model.dump("cp"), "route")
    new = SteeringLearner.restore("cp", model.dump("cp"), "new")
    self.assertEqual(same.trip, 1)
    self.assertEqual(new.trip, 2)
    self.assertEqual(new.previous_profile["ratio"][0], 14.)

  def test_yaw_projection(self):
    np.testing.assert_allclose(yaw_axis([0., 0., 1.]), [0., 0., 1.])
    np.testing.assert_allclose(yaw_axis([0., math.pi / 2., 0.]), [1., 0., 0.], atol=1e-8)



class Store(dict):
  def put(self, key, value, block=False):
    self[key] = value

  put_bool = put

  def remove(self, key):
    self.pop(key, None)


class TestObserverStore(unittest.TestCase):
  def test_archive_and_reset(self):
    params = Store(EnableCurvatureD=True, LiveCurvatureParameters=b"original")
    stream = Stream(SteeringLearner())
    for i in range(8):
      recorder = Recorder(params, "key", "", None)
      stream.learner.samples = i + 1
      recorder.save(stream)
      recorder.save(stream, final=True)
    self.assertEqual([r["accepted"] for r in read_reports(params)], [8, 7, 6, 5, 4, 3])
    self.assertTrue(read_reports(params)[0]["complete"])
    reset(params)
    recorder.save(stream, final=True)
    self.assertTrue(params[GENERATION])
    self.assertFalse(params[FREEZE])
    self.assertNotIn(CACHE, params)
    self.assertEqual(read_reports(params), [])
    self.assertTrue(params["EnableCurvatureD"])
    self.assertEqual(params["LiveCurvatureParameters"], b"original")

  def test_invalid_snapshots(self):
    for raw in (b"{}", b"[]", b"!", b"x"*2_000_001, b'{"version":1,"accepted":NaN}'):
      self.assertEqual(read_reports(Store({REPORT: raw, ARCHIVE: raw})), [])

  def test_frozen_scoring_and_heartbeat(self):
    learner = SteeringLearner()
    episode(learner, .0002, n=600)
    raw = learner.dump("key")
    stream = Stream(SteeringLearner.restore("key", raw))
    stream.learner.frozen = True
    params, live = Store({CACHE: raw}), Store()
    recorder = Recorder(params, "key", "", live)
    drive(stream, messages())
    recorder.heartbeat(stream.learner)
    self.assertTrue(json.loads(live[STATUS])[2])
    recorder.heartbeat(stream.learner)
    self.assertFalse(json.loads(live[STATUS])[2])
    recorder.save(stream, final=True)
    self.assertNotIn(STATUS, live)
    self.assertEqual(params[CACHE], raw)
    report = read_reports(params)[0]
    self.assertTrue(report["frozen"])
    self.assertIsNotNone(report["last"]["dynamic"])
