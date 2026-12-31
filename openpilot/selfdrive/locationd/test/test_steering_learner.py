import json
import math
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import numpy as np
from opendbc.car.structs import car

from openpilot.cereal import custom, log
from openpilot.selfdrive.locationd.steering_learner import CENTERS, HISTORY, Sample, SteeringLearner, classify
from openpilot.selfdrive.locationd.steering_observer_store import CACHE, FREEZE, GENERATION, HISTORY as ARCHIVE, REPORT, STATUS, Recorder, read_reports, reset
from openpilot.selfdrive.locationd.steering_quality import Quality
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


class TestObserverEvaluation(unittest.TestCase):
  def test_all_baselines_share_points(self):
    learner = SteeringLearner()
    learner.count = 100
    learner.frozen = True
    with patch.object(learner, "relative_error", side_effect=[None, .1]):
      for t, yaw in [(1., 0.), (1.05, .004)]:
        learner.observe(sample(t), sample(t - .2), yaw, 20.)
    report = learner.report()
    row = report["phases"]["angleState/steady/1"]
    self.assertEqual((row["predictions"], row["paired"]), (2, 1))
    self.assertAlmostEqual(row["zero_abs_error"], .06)
    for name in ("model", "zero", "dynamic"):
      self.assertAlmostEqual(row[f"paired_{name}_abs_error"], .02)
    self.assertAlmostEqual(row["paired_static_abs_error"], .01)
    self.assertEqual(report["delay_ms"]["300"]["predictions"], 2)

  def test_from_center_is_a_subset_of_building(self):
    learner = SteeringLearner()
    learner.count = 100
    learner.frozen = True
    for side in (-1, 1):
      for t, prev in enumerate((0., side * .0001, -side * .00001)):
        learner.observe(sample(3 + side + t * .05, side * .00025), sample(k=prev), .004, 20.)
    learner.finish()
    report = learner.report()
    self.assertEqual(sum(row["samples"] for row in report["phases"].values()), 6)
    for sign in (-1, 1):
      for group in ("from_center", "maneuvers"):
        self.assertEqual(report[group][f"angleState/from_center/{sign}"]["predictions"], 1)
      self.assertEqual(report["phases"][f"angleState/building/{sign}"]["predictions"], 2)
      self.assertEqual(report["phases"][f"angleState/reversing/{sign}"]["predictions"], 1)

  def test_maneuver_weight_and_live_snapshot(self):
    learner = SteeringLearner()
    learner.count = 100
    learner.frozen = True
    with patch.object(learner, "relative_error", return_value=.2):
      for t in (1., 1.05, 1.1):
        learner.observe(sample(t), sample(t - .2), 0., 20.)
      self.assertFalse(learner.report()["maneuvers"])
      learner.observe(sample(2.), sample(1.8), .005, 20.)
      learner.finish()
      learner.finish()
    report = learner.report()
    key = "angleState/steady/1"
    self.assertAlmostEqual(report["phases"][key]["zero_abs_error"], .075)
    row = report["maneuvers"][key]
    self.assertEqual((row["predictions"], row["paired"]), (2, 2))
    self.assertAlmostEqual(row["zero_abs_error"], .05)
    self.assertAlmostEqual(row["paired_static_abs_error"], .05)
    self.assertFalse(learner._maneuver)

  def test_legacy_cache_and_frozen_trip(self):
    learner = SteeringLearner()
    learner.session = "first"
    episode(learner, .0002, n=500)
    cache = learner.dump("k")
    for session, same in [("first", True), ("second", False), ("", None)]:
      frozen = SteeringLearner.restore("k", cache, session)
      frozen.frozen = True
      before = frozen.dump("k")
      episode(frozen, .0002)
      report = frozen.report()
      self.assertIs(report["same_training_session"], same)
      self.assertEqual(report["updates_this_trip"], 0)
      self.assertEqual(before, frozen.dump("k"))

  def test_dirty_row_keeps_previous_report(self):
    learner = SteeringLearner()
    first = learner.report()["cells"]
    episode(learner, .0002)
    second = learner.report()["cells"]
    self.assertIs(first[6], second[6])
    self.assertIsNot(first[7], second[7])
    self.assertEqual(first[7][3]["episodes"], 0)
    self.assertEqual(second[7][3]["episodes"], 1)
    self.assertAlmostEqual(second[7][1]["pooled"], .2)

  def test_geometry_rejections(self):
    for param, value, reason in (("roll", .1, "roll"), ("steerRatio", 0., "ratio"), ("stiffnessFactor", 0., "stiffness")):
      with self.subTest(param=param):
        stream = Stream(SteeringLearner())
        events = messages()
        setattr(events["vehicleParameters"], param, value)
        drive(stream, events)
        self.assertEqual(stream.learner.samples, 0)
        self.assertGreater(stream.learner.rejected[reason], 0)

  def test_empty_session_does_not_evict_or_reset(self):
    params, live = Store(), Store()
    stream = Stream(SteeringLearner())
    drive(stream, messages())
    Recorder(params, "k", "", None).save(stream, final=True)
    before = params.copy()
    empty = Stream(SteeringLearner())
    recorder = Recorder(params, "k", "", live)
    recorder.heartbeat(empty.learner)
    recorder.save(empty)
    recorder.save(empty, final=True)
    self.assertNotIn(STATUS, live)
    self.assertEqual(before, params)
    data = json.loads(params[REPORT])
    for key in ("maneuvers", "from_center", "delay_ms", "evaluation_version"):
      data.pop(key)
    params[ARCHIVE] = json.dumps([data]).encode()
    params[REPORT] = json.dumps(dict(data, accepted=0)).encode()
    self.assertEqual(read_reports(params), [data])
    params[REPORT] = json.dumps(dict(data, maneuvers={"a": {"predictions": "x"}})).encode()
    self.assertEqual(read_reports(params), [data])


class TestQuality(unittest.TestCase):
  clean = Quality(False, 0., 0., .1, .001, 0.)

  def legacy(self):
    learner = SteeringLearner()
    episode(learner, .00025, n=500)
    state = json.loads(learner.dump("k"))
    del state["comparison"]
    return SteeringLearner.restore("k", json.dumps(state).encode())

  def learn(self, learner, k, n=100, quality=None):
    for i in range(n):
      point = sample(10 + i * .05, k)
      learner.observe(point, replace(point, t=point.t - .2), k * 15., 20., quality or self.clean)
    learner.finish()

  def test_reference_and_band_isolation(self):
    learner = self.legacy()
    initial = learner.beta.copy()
    self.learn(learner, .00001)
    near = learner.comparison.fits["near"].dump()
    self.assertEqual(learner.report()["comparison"]["groups"]["center"]["predictions"], 23)
    self.learn(learner, .001, 600)
    self.assertEqual(near, learner.comparison.fits["near"].dump())
    self.assertFalse(np.allclose(learner.beta, initial))
    restored = SteeringLearner.restore("k", learner.dump("k"))
    np.testing.assert_array_equal(restored.comparison.reference, initial)
    self.assertEqual(restored.comparison.dump(), learner.comparison.dump())
    restored.frozen = True
    before = restored.dump("k")
    self.learn(restored, .00001)
    self.assertEqual(restored.dump("k"), before)
    self.assertEqual(restored.report()["comparison"]["groups"]["all"]["predictions"], 100)

  def test_matched_scores_no_lookahead(self):
    learner = self.legacy()
    self.learn(learner, .00025)
    rows = []
    for yaw, quality in ((0., self.clean), (.007, replace(self.clean, touch=True))):
      m = SteeringLearner.restore("k", learner.dump("k"))
      row = m.observe(sample(), sample(9.8), yaw, 20., quality)
      rows.append(row)
      stats = m.report()["comparison"]["groups"]["all"]
      self.assertEqual(stats["predictions"], 1)
      for key in ("dynamic", "reference", "v3"):
        self.assertAlmostEqual(stats[key + "_abs_error"], abs(row["residual"] - row[key]))
    self.assertEqual(rows[0]["v3"], rows[1]["v3"])
    self.assertNotEqual(rows[0]["residual"], rows[1]["residual"])

  def test_contaminated_points_only_score(self):
    learner = self.legacy()
    for field, value in (("touch", True), ("touch", None), ("rate", .1), ("roll", .02), ("yaw_std", None),
                         ("vertical_std", .7), ("vertical_std", None)):
      self.learn(learner, .00001, 20, replace(self.clean, **{field: value}))
    learner.observe(sample(k=.00001), sample(k=.001), 0., 20., self.clean)
    learner.observe(replace(sample(k=.00001), model=.001), sample(k=.00001), 0., 20., self.clean)
    report = learner.report()["comparison"]
    self.assertEqual(report["updates"], {"near": 0, "outer": 0})
    self.assertEqual(report["groups"]["all"]["baseline"], 142)
    self.assertEqual(report["groups"]["disturbed"]["samples"], 60)
    self.assertGreater(learner.count, learner.initial_count)

  def test_yaw_uncertainty_is_not_road_motion(self):
    stream = Stream(self.legacy())
    msgs = messages()
    msgs["carStateIC"] = custom.CarStateIC.new_message()
    msgs["deviceMotion"].accelerationDevice.valid = True
    msgs["deviceMotion"].angularVelocityDevice.zStd = .0127
    drive(stream, msgs, 0, 300)
    report = stream.snapshot()["comparison"]
    self.assertGreater(report["updates"]["outer"], 0)
    self.assertIn("yaw_std_mrad_s/13", report["groups"])
    n = stream.learner.samples
    msgs["deviceMotion"].angularVelocityDevice.zStd = .11
    drive(stream, msgs, 300, 400)
    self.assertEqual(stream.learner.samples, n)
    self.assertGreater(stream.learner.rejected["yaw"], 0)

  @staticmethod
  def banked(degrees=4.):
    msgs = messages()
    msgs["carStateIC"] = custom.CarStateIC.new_message()
    msgs["deviceMotion"].accelerationDevice.valid = True
    msgs["deviceMotion"].orientationNED.x = math.radians(degrees)
    msgs["vehicleParameters"].roll = math.radians(degrees)
    return msgs

  def test_banked_curves_score_without_training(self):
    learner = self.legacy()
    self.learn(learner, .00025)
    learner = SteeringLearner.restore("k", learner.dump("k"))
    before = learner.dump("k")
    stream = Stream(learner)
    drive(stream, self.banked(), 0, 300)
    drive(stream, self.banked(-7.), 300, 600)
    report = stream.snapshot()
    self.assertEqual(report["accepted"], 0)
    self.assertGreater(report["roll_probes"], 0)
    self.assertEqual(learner.dump("k"), before)
    self.assertFalse(learner.pending)
    rows = report["comparison"]["groups"]
    self.assertNotIn("all", rows)
    for region in ("mid", "high"):
      row = rows[f"roll/{region}/quiet/clear/outer"]
      self.assertGreater(row["predictions"], 0)
      self.assertAlmostEqual(row["path_mae"], .02)
      self.assertAlmostEqual(row["path_bias"], .02)
      self.assertIn("v3_abs_error", row)
    params = Store()
    Recorder(params, "k", "", None).save(stream, final=True)
    self.assertNotIn(CACHE, params)
    self.assertEqual(read_reports(params)[0]["roll_probes"], report["roll_probes"])

  def test_roll_window_retains_impulse_and_contact(self):
    stream = Stream(SteeringLearner())
    msgs = self.banked()
    drive(stream, msgs, 0, 250)
    groups = stream.learner.comparison.stats
    quiet = groups["roll/mid/quiet/clear"]["samples"]
    self.assertGreater(quiet, 0)
    msgs["deviceMotion"].angularVelocityDevice.x = .1
    drive(stream, msgs, 250, 255)
    msgs["deviceMotion"].angularVelocityDevice.x = 0.
    drive(stream, msgs, 255, 295)
    self.assertEqual(groups["roll/mid/quiet/clear"]["samples"], quiet)
    self.assertGreater(groups["roll/mid/disturbed/clear"]["samples"], 1)
    msgs["carStateIC"].steeringSlightlyPressed = True
    drive(stream, msgs, 295, 340)
    self.assertGreater(groups["roll/mid/quiet/slight"]["samples"], 0)
    del msgs["carStateIC"]
    drive(stream, msgs, 340, 420)
    self.assertGreater(groups["roll/mid/quiet/unknown"]["samples"], 0)
    self.assertEqual(groups["roll/mid/quiet/clear"]["samples"], quiet)

  def test_probe_quality_and_limits(self):
    for field, value, label in (("xStd", .03, "incomplete"), ("xStd", math.nan, "incomplete"),
                                ("x", .02, "boundary"), ("x", .05, "disturbed/clear")):
      with self.subTest(field=field, value=value):
        stream = Stream(SteeringLearner())
        msgs = self.banked()
        setattr(msgs["deviceMotion"].orientationNED, field, value)
        drive(stream, msgs, 0, 250)
        groups = stream.snapshot()["comparison"]["groups"]
        self.assertIn("roll/mid/" + label, groups)
        self.assertNotIn("roll/mid/quiet/clear", groups)
    for angle in (-11., 11., math.nan):
      stream = Stream(SteeringLearner())
      drive(stream, self.banked(angle))
      self.assertEqual(stream.learner.roll_probes, 0)
      self.assertEqual(stream.learner.samples, 0)
      self.assertGreater(stream.learner.rejected["roll"], 0)

  def test_roll_transition_separates_history(self):
    stream = Stream(SteeringLearner())
    drive(stream, self.banked(1.), 0, 250)
    n = stream.learner.samples
    self.assertGreater(n, 0)
    self.assertIn("roll/low/quiet/clear", stream.learner.comparison.stats)
    drive(stream, self.banked(), 250, 450)
    self.assertEqual(stream.learner.samples, n)
    probes = stream.learner.roll_probes
    self.assertGreater(probes, 0)
    drive(stream, self.banked(1.), 450, 490)
    self.assertEqual(stream.learner.samples, n)
    drive(stream, self.banked(1.), 490, 650)
    self.assertGreater(stream.learner.samples, n)
    self.assertEqual(stream.learner.roll_probes, probes)
    self.assertEqual(stream.learner.comparison.stats["all"]["samples"], stream.learner.samples)

  def test_cache_damage_is_local(self):
    learner = self.legacy()
    state = json.loads(learner.dump("k"))
    state["comparison"]["fits"]["outer"]["gram"][0][0] = -1
    restored = SteeringLearner.restore("k", json.dumps(state).encode())
    self.assertEqual(restored.rejected["comparison_reset"], 1)
    self.assertEqual(restored.count, learner.count)
    self.assertEqual(restored.cells, learner.cells)
    self.assertEqual(SteeringLearner.restore("wrong", learner.dump("k")).comparison.dump(), None)

  def test_motion_and_optional_contact(self):
    stream = Stream(self.legacy())
    msgs = messages()
    msgs["deviceMotion"].accelerationDevice.valid = True
    msgs["deviceMotion"].orientationNED.x = .02
    msgs["extrinsicsCalibration"].rpyCalib = [-.02, 0., 0.]
    msgs["vehicleParameters"].angleOffsetAverageDeg = .3
    msgs["vehicleParameters"].angleOffsetDeg = .4
    drive(stream, msgs)
    n = stream.learner.samples
    self.assertEqual(stream.snapshot()["comparison"]["groups"]["unknown"]["samples"], n)
    msgs["carStateIC"] = custom.CarStateIC.new_message()
    drive(stream, msgs, 160, 360)
    report = stream.snapshot()["comparison"]
    self.assertAlmostEqual(report["motion"]["calibrated_roll"]["mean"], 0.)
    self.assertAlmostEqual(report["motion"]["offset_short_deg"]["mean"], .1)
    self.assertGreater(report["updates"]["outer"], 0)
    self.assertFalse(stream.contact(13.3, 13.5))
    stream.feed("carStateIC", 13.6, custom.CarStateIC.new_message(steeringSlightlyPressed=True))
    stream.feed("carStateIC", 13.61, msgs["carStateIC"])
    self.assertTrue(stream.contact(13.3, 13.61))
    self.assertIsNone(stream.contact(13.3, 13.7))
    stream.feed("carStateIC", 13.5, msgs["carStateIC"])
    self.assertTrue(stream.history)
