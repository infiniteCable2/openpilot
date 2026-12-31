import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
import zstandard
from opendbc.car.structs import car

from openpilot.cereal import custom, log
from openpilot.selfdrive.locationd.steering_learner import SteeringLearner
from openpilot.selfdrive.locationd.steering_model import ANGLES, SteeringCurve
from openpilot.selfdrive.locationd.steering_replay import events, replay
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, Recorder, read_reports
from openpilot.selfdrive.locationd.steeringd import Stream
from openpilot.selfdrive.locationd.test.test_steering_learner import Store, drive, episode, messages


def vehicle():
  return car.CarParams.new_message(wheelbase=2.7, centerToFront=1.2, rotationalInertiaPerMass=1.3, steerRatio=14.,
                                   tireStiffnessFrontPerMass=75., tireStiffnessRearPerMass=90.)


class TestCurve(unittest.TestCase):
  def test_linear_and_inverse(self):
    curve = SteeringCurve()
    for a in (0., .01, -.1, 2., -30., 80., 180., 512.):
      self.assertAlmostEqual(curve.wheel_angle(a, 21., 15.), a / 15.)
    curve.support.fill(180.)
    curve.gain[:, ::2] = 1.25
    curve.gain[:, 1::2] = .75
    curve.gain[::2] = 2 - curve.gain[::2]
    for v in (0., 4., 13., 28., 44.):
      angles = np.r_[-ANGLES[::-1], -3., 0., .01, ANGLES, 100.]
      angles.sort()
      wheels = [curve.wheel_angle(a, v, 14.) for a in angles]
      self.assertTrue(np.all(np.diff(wheels) > 0))
      np.testing.assert_allclose([curve.steering_angle(w, v, 14.) for w in wheels], angles, atol=1e-10)
    for a in (math.inf, math.nan, 512.01):
      with self.assertRaises(ValueError):
        curve.wheel_angle(a, 20., 14.)
      with self.assertRaises(ValueError):
        curve.steering_angle(a, 20., 14.)

  def test_sparse_support(self):
    curve = SteeringCurve()
    for _ in range(50):
      curve.learn(4., 20., 4.5)
    np.testing.assert_array_equal(curve.knots(20.), ANGLES)
    curve.learn(-4., 20., -4.5)
    self.assertGreater(curve.wheel_angle(4., 20., 1.), 4.)
    self.assertEqual(curve.wheel_angle(1., 20., 1.), 1.)
    self.assertEqual(curve.wheel_angle(4., 9., 1.), curve.wheel_angle(4., 9., 1., local=False))
    self.assertFalse(curve.learn(0., 20., 1.))
    self.assertFalse(curve.learn(1., 20., 10.))

  def test_separate_synthetic_trips(self):
    for progressive, speed_dependent in ((False, False), (True, False), (True, True)):
      curve = SteeringCurve()

      def trip(seed, length, progressive=progressive, speed_dependent=speed_dependent):
        rng = np.random.default_rng(seed)
        for i in range(length):
          a = (-1 if i % 2 else 1) * 2**rng.uniform(-1.5, 7.5)
          v = rng.uniform(10., 140.) / 3.6
          shape = .09 * math.tanh(math.log2(abs(a) / 4)) if progressive else 0.
          delta = .05 * (v - 20.) / 20. if speed_dependent else 0.
          yield a, v, a * (1. + shape + delta)

      noise = np.random.default_rng(16)
      for a, v, eq in trip(42, 4000):
        curve.learn(a, v, eq + noise.normal(0., .01))
      errors = []
      for a, v, eq in trip(43, 1200):
        estimates = np.array([a, curve.wheel_angle(a, v, 1., local=False), curve.wheel_angle(a, v, 1.)])
        errors.append(abs(estimates - eq) / abs(a))
      baseline, shared, local = np.mean(errors, axis=0)
      if not progressive:
        self.assertLess(max(shared, local), .002)
      else:
        self.assertLess(shared, baseline * .5)
        if speed_dependent:
          self.assertLess(local, shared * .6)


class TestSteeringModel(unittest.TestCase):
  def test_preload_only_static_configuration(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = Path(tmp) / "rlog.zst"
      motion = log.Event.new_message(logMonoTime=1, valid=True)
      motion.init("deviceMotion")
      params = log.Event.new_message(logMonoTime=2, valid=True)
      params.init("vehicleParameters")
      cp = log.Event.new_message(logMonoTime=3, valid=True, carParams=vehicle())
      prefix = motion.to_bytes() + params.to_bytes()
      path.write_bytes(zstandard.ZstdCompressor().compress(prefix + cp.to_bytes()))
      self.assertEqual([e.logMonoTime for e in events(path)], [1, 2, 3])
      self.assertEqual([e.logMonoTime for e in events(path, True)], [3, 1, 2])
      self.assertIn("steering_model", replay([path], preload_car_params=True)[0])
      path.write_bytes(zstandard.ZstdCompressor().compress(prefix))
      with self.assertRaises(ValueError):
        replay([path], preload_car_params=True)

  def setup_stream(self, angle=3., speed=18.):
    stream = Stream(SteeringLearner(), vehicle())
    msgs = messages()
    msgs["carStateIC"] = custom.CarStateIC.new_message()
    c = msgs["carState"]
    c.gearShifter, c.vEgo, c.steeringAngleDeg = "drive", speed, angle
    motion = msgs["deviceMotion"]
    motion.accelerationDevice.valid = True
    motion.angularVelocityDevice.z = -stream.model.vm.calc_curvature(math.radians(angle), speed, 0.) * speed
    return stream, msgs

  def test_large_angle_independent_of_control_and_persistence(self):
    stream, msgs = self.setup_stream(90., 5.)
    msgs["carControl"].latActive = False
    drive(stream, msgs, 0, 300)
    self.assertEqual(stream.learner.samples, 0)
    report = stream.snapshot()["steering_model"]
    self.assertGreater(report["updates"], 0)
    self.assertLess(report["mae_mps2"]["over_45"]["dbm"], 1e-5)
    params = Store()
    Recorder(params, "car", "", None).save(stream, final=True)
    self.assertEqual(len(read_reports(params)), 1)
    restored = SteeringLearner.restore("car", params[CACHE])
    self.assertEqual(restored.steering_curve.dump(), stream.learner.steering_curve.dump())
    self.assertEqual(SteeringLearner.restore("other", params[CACHE]).steering_curve.updates, 0)
    restored.frozen = True
    second = Stream(restored, vehicle())
    drive(second, msgs, 0, 300)
    self.assertGreater(second.model.samples, 0)
    self.assertEqual(second.snapshot()["steering_model"]["updates_this_trip"], 0)

  def test_quality_gates(self):
    for fault in ("reverse", "car", "pose", "ratio", "hand", "missing", "rough", "bank", "fast", "gap"):
      with self.subTest(fault=fault):
        stream, msgs = self.setup_stream()
        motion = msgs["deviceMotion"]
        if fault == "reverse":
          msgs["carState"].gearShifter = "reverse"
        elif fault == "car":
          msgs["carState"].canValid = False
        elif fault == "pose":
          motion.sensorsOK = False
        elif fault == "ratio":
          msgs["vehicleParameters"].steerRatio = math.nan
        elif fault == "hand":
          msgs["carStateIC"].steeringSlightlyPressed = True
        elif fault == "missing":
          del msgs["carStateIC"]
        elif fault == "rough":
          motion.accelerationDevice.valid = False
        elif fault == "bank":
          motion.orientationNED.x = msgs["vehicleParameters"].roll = math.radians(4.)
        elif fault == "fast":
          msgs["carState"].steeringRateDeg = 25.
        elif fault == "gap":
          motion.orientationNED.x = .02
        drive(stream, msgs, 0, 250)
        self.assertEqual(stream.learner.steering_curve.updates, 0)
        if fault in ("reverse", "car", "pose", "ratio"):
          self.assertEqual(stream.model.samples, 0)
        if fault == "bank":
          self.assertGreater(stream.model.groups["banked"]["samples"], 0)
        json.dumps(stream.snapshot(), allow_nan=False)

  def test_legacy_and_corrupt_state(self):
    learner = SteeringLearner()
    episode(learner, .00025, n=500)
    legacy = learner.dump("k")
    restored = SteeringLearner.restore("k", legacy)
    self.assertNotIn("steering_model", json.loads(legacy))
    self.assertEqual(restored.steering_curve.updates, 0)
    restored.steering_curve.learn(3., 20., 3.2)
    state = json.loads(restored.dump("k"))
    state["steering_model"]["gain"][0][0][0] = -1.
    recovered = SteeringLearner.restore("k", json.dumps(state).encode())
    self.assertEqual(recovered.rejected["steering_model_reset"], 1)
    self.assertEqual(recovered.steering_curve.updates, 0)
    self.assertEqual(recovered.count, learner.count)
    self.assertEqual(recovered.cells, learner.cells)
    self.assertEqual(recovered.comparison.dump(), learner.comparison.dump())

  def test_old_vehicle_units_do_not_block_v3(self):
    cp = vehicle()
    cp.tireStiffnessFrontPerMass = 80000.
    stream = Stream(SteeringLearner(), cp)
    drive(stream, messages())
    self.assertGreater(stream.learner.samples, 0)
    self.assertNotIn("steering_model", stream.snapshot())

  def test_v3_unchanged_across_cache_and_restart(self):
    baseline, extended = SteeringLearner(), SteeringLearner()
    for angle in (3., -3.):
      _, msgs = self.setup_stream(angle)
      for learner, cp in ((baseline, None), (extended, vehicle())):
        stream = Stream(learner, cp)
        drive(stream, msgs, 0, 300)
        learner.finish()
      self.assertEqual(baseline.report(), extended.report())
      cache = json.loads(extended.dump("k"))
      self.assertGreater(cache.pop("steering_model")["updates"], 0)
      self.assertEqual(json.loads(baseline.dump("k")), cache)
      baseline = SteeringLearner.restore("k", baseline.dump("k"))
      extended = SteeringLearner.restore("k", extended.dump("k"))

  def test_freeze_and_generation_fence(self):
    stream, msgs = self.setup_stream()
    params = Store()
    drive(stream, msgs, 0, 280)
    Recorder(params, "car", "", None).save(stream, final=True)
    state = params[CACHE]
    restored = SteeringLearner.restore("car", state)
    restored.frozen = True
    frozen = Stream(restored, vehicle())
    drive(frozen, msgs, 0, 300)
    Recorder(params, "car", "", None).save(frozen, final=True)
    self.assertEqual(params[CACHE], state)
    self.assertEqual(read_reports(params)[0]["steering_model"]["updates_this_trip"], 0)
    before = params.copy()
    Recorder(params, "car", "another-generation", None).save(stream, final=True)
    self.assertEqual(params, before)
