import json
import math
import unittest

from openpilot.cereal import custom
from openpilot.selfdrive.locationd.steering_learner import SteeringLearner
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, Recorder, read_reports
from openpilot.selfdrive.locationd.steering_shadow import ALIGNMENT
from openpilot.selfdrive.locationd.steeringd import Stream
from openpilot.selfdrive.locationd.test.test_steering_learner import Store, drive, messages
from openpilot.selfdrive.locationd.test.test_steering_model import vehicle


def sample(shadow, t, angle=2., yaw=None, *, stable=True, frozen=False, contact="pressed"):
  if yaw is None:
    yaw = -math.radians(angle) * .5
  shadow.observe(t, 20., angle, 12., .3, 0., 0., yaw, 0., 0., contact, not stable, stable, frozen)


class TestShadow(unittest.TestCase):
  def setUp(self):
    self.learner = SteeringLearner()
    self.cp = vehicle()
    self.cp.brand = "volkswagen"
    self.cp.init("safetyConfigs", 1)[0].safetyModel = "volkswagenMeb"
    self.stream = Stream(self.learner, self.cp)
    self.shadow = self.stream.model.shadow

  def test_delayed_ramp_does_not_train(self):
    for i in range(100):
      t = 10 + i * .05
      sample(self.shadow, t, 10 * t, -math.radians(10 * (t - ALIGNMENT)) * .5, stable=False)
    m = self.shadow.report()
    self.assertEqual(m["updates"], 0)
    row = m["mae_mps2"]["moving"]
    self.assertEqual(row["samples"], 98)
    self.assertGreater(row["dbm"], .05)
    for k in ("aligned", "frozen", "online", "v41"):
      self.assertLess(row[k], 1e-12)

  def test_discontinuous_time(self):
    for start in range(20):
      for i in range(10):
        sample(self.shadow, start + .05 * i)
    self.assertEqual(self.shadow.report()["updates"], 0)
    self.assertEqual(self.shadow.groups["all"]["samples"], 160)
    self.shadow.reset()
    sample(self.shadow, 21.)
    self.assertEqual(self.shadow.groups["all"]["samples"], 160)
    for i in range(80):
      sample(self.shadow, 21.05 + .05 * i, contact="unknown")
    self.assertEqual(self.shadow.report()["updates"], 0)

  def test_independent_curve_and_forward_validation(self):
    for i in range(600):
      angle = -2. if i % 60 < 30 else 2.
      sample(self.shadow, i * .05, angle, -math.radians(1.1 * angle) * .5)
    result = self.shadow.report()
    self.assertGreater(result["updates"], 20)
    self.assertEqual(result["initial_updates"], 0)
    self.assertEqual(result["v41_initial_updates"], 0)
    self.assertEqual(self.learner.steering_variants["independent"].updates, 0)
    row = result["mae_mps2"]["all"]
    self.assertEqual(row["aligned"], row["frozen"])
    self.assertLess(row["online"], row["aligned"])
    params = Store()
    self.stream.model.samples = 600
    Recorder(params, "k", "", None).save(self.stream, final=True)
    self.assertEqual(read_reports(params)[0]["steering_model"]["v5"]["updates"], result["updates"])
    restored = SteeringLearner.restore("k", params[CACHE])
    self.assertEqual(restored.shadow_curve.dump(), self.learner.shadow_curve.dump())
    other = Stream(restored, self.cp).model.shadow
    for i in range(60):
      sample(other, i * .05, yaw=-math.radians(2.2) * .5, frozen=True)
    self.assertEqual(other.report()["updates_this_trip"], 0)
    self.assertLess(other.report()["mae_mps2"]["all"]["frozen"], .012)

  def test_invalid_v5_cache_is_local(self):
    self.learner.steering_variants["light"].learn(2., 20., 2.2)
    raw = json.loads(self.learner.dump("k"))
    raw["steering_model"]["v5"] = {"version": 1, "updates": -1}
    restored = SteeringLearner.restore("k", json.dumps(raw).encode())
    self.assertEqual(restored.shadow_curve.updates, 0)
    self.assertEqual(restored.rejected["steering_v5_reset"], 1)
    self.assertEqual(restored.steering_variants["light"].updates, 1)

  def test_control_frames(self):
    msgs = messages()
    msgs["carControl"].currentCurvature = msgs["controlsState"].curvature
    msgs["carStateIC"] = custom.CarStateIC.new_message(steeringCurvature=.0004)
    msgs["carControlIC"] = custom.CarControlIC.new_message(curvatureControllerActive=True, rollCompensation=.0001)
    msgs["controlsStateIC"] = custom.ControlsStateIC.new_message()
    x = msgs["controlsStateIC"].init("curvatureLearning")
    x.valid, x.desiredCurvature, x.correction = True, .00025, -.00002
    for name in ("carStateIC", "controlsState", "carControlIC", "controlsStateIC", "carControl"):
      self.stream.feed(name, 1., msgs[name])
    self.shadow.compare_control(1., 20., .00001, "near")
    result = self.shadow.report()["control_abs_mps2"]
    self.assertAlmostEqual(result["all"]["pid_error"], .012)
    self.assertAlmostEqual(result["all"]["shadow_error"], .008)
    self.assertAlmostEqual(result["all"]["curvatured"], .008)
    self.assertAlmostEqual(result["qfk/all"]["stock"], .112)
    self.assertAlmostEqual(result["qfk/all"]["shadow"], .108)
    self.stream.feed("carControl", 1.01, msgs["carControl"])
    self.shadow.compare_control(1.025, 20., .00001, "near")
    self.assertEqual(self.shadow.controls["all"]["samples"], 1)
    self.stream.feed("carControlIC", 1.03, msgs["carControlIC"], False)
    self.assertFalse(self.shadow.frames)

  def test_optional_telemetry_does_not_change_models(self):
    def run(optional):
      stream = Stream(SteeringLearner(), self.cp)
      msgs = messages()
      msgs["carStateIC"] = custom.CarStateIC.new_message()
      msgs["carState"].gearShifter = "drive"
      msgs["carState"].steeringAngleDeg = -1.
      msgs["deviceMotion"].accelerationDevice.valid = True
      msgs["deviceMotion"].angularVelocityDevice.z = -stream.model.vm.calc_curvature(math.radians(-1.), 20., 0.) * 20.
      if optional:
        msgs["carControlIC"] = custom.CarControlIC.new_message()
        msgs["controlsStateIC"] = custom.ControlsStateIC.new_message()
      drive(stream, msgs, 0, 250)
      self.assertGreater(stream.learner.shadow_curve.updates, 0)
      return stream.snapshot(), stream.learner.dump("k")

    self.assertEqual(run(True), run(False))

  def test_grid_blocks_and_signed_metrics(self):
    for i in range(1300):
      t = 20 + i / 20
      sample(self.shadow, t, 3. * t, -math.radians(3. * (t - ALIGNMENT)) * .5, stable=False)
    m = self.shadow.report()
    grid = m["timing_mae_mps2"]["all"]
    self.assertLess(grid["55"], 1e-12)
    self.assertGreater(grid["50"], .001)
    self.assertGreater(grid["60"], .001)
    self.assertEqual(m["windows_30s"]["all"]["blocks"], 2)
    self.assertEqual(m["windows_30s"]["all"]["online_wins"], 0)
    moments = m["moments_mps2"]["moving"]
    self.assertAlmostEqual(moments["dbm_rmse"], -moments["dbm_bias"])
    self.assertGreater(moments["dbm_rmse"], .02)
    self.assertEqual(m["mae_mps2"]["fast"]["samples"], 1298)
    self.assertLess(len(json.dumps(m, allow_nan=False)), 75000)

  def test_native_lag_only_for_path_tracking(self):
    msgs = messages()
    self.stream.feed("lateralDelay", 2., msgs["lateralDelay"])
    self.shadow.frames.extend([(2., .0002, .0001, .0, .0001, None, .0003), (2.31, .0, .0, .0, .0, None, .0002)])
    self.shadow.compare_control(2.31, 20., .0001, "near", .005)
    self.assertAlmostEqual(self.shadow.controls["realized"]["tracking"], .02)
    msgs["lateralDelay"].status = "unestimated"
    self.stream.feed("lateralDelay", 2.32, msgs["lateralDelay"])
    self.shadow.compare_control(2.32, 20., .0001, "near", .005)
    self.assertEqual(self.shadow.controls["realized"]["samples"], 1)

  def test_roll_and_offset_match_native_model(self):
    msgs = messages()
    c = msgs["carState"]
    c.gearShifter, c.steeringAngleDeg = "drive", 3.
    msgs["carStateIC"] = custom.CarStateIC.new_message()
    motion = msgs["deviceMotion"]
    motion.accelerationDevice.valid = True
    motion.orientationNED.x = msgs["vehicleParameters"].roll = math.radians(3.)
    msgs["vehicleParameters"].angleOffsetDeg = -1.
    motion.angularVelocityDevice.z = -self.stream.model.vm.calc_curvature(math.radians(4.), 20., math.radians(3.)) * 20.
    drive(self.stream, msgs, 0, 350)
    result = self.shadow.report()
    self.assertLess(result["mae_mps2"]["banked"]["dbm"], 1e-6)
    self.assertGreater(result["learned"]["banked"], 0)
    self.assertFalse(self.learner.steering_curve.updates)
    self.assertFalse(self.shadow.controls)
