# Steering observer

`steeringd` is an opt-in diagnostic process for the steering-learner branch. It estimates the **remaining tracking error with the existing controller running**. There is no estimate of the command required to cancel that error. The process has no publisher, actuator interface, CAN input, trained vehicle weights or dependency on vendor messages. The observer leaves curvatured, torqued, live parameters, control loops and safety checks unchanged. OpenDBC is pinned to the matching steering-learner branch commit.

## V5: time-aligned steering shadow

Only steeringd and its replay consume this experiment. Nothing is published or read back into controlsd, the vehicle model, vehicle parameters or safety. No raw tracks, VIN, audio or coordinates are stored by V5. The existing observer toggle, cache isolation, reset generation and freeze option apply. The private V5 map starts empty; older maps remain separate. Restarting the process takes another snapshot (check same_training_session before interpreting it as cross-trip validation).

Read `steering_model.v5` in the private report. Numerical groups overlap. Each comparison uses matched samples and reports counts. Missing groups indicate insufficient telemetry, not zero error.

* `mae_mps2`: absolute error of predicted yaw rate versus calibrated measured yaw rate, scaled by response speed. Compare simultaneous stock DBM (`dbm`) with stock at t−55 ms (`aligned`). Compare that aligned baseline to the V4.1 Independent map at startup (`v41`), V5 at startup (`frozen`), and the updating V5 (`online`). The first trip's frozen map is neutral. Only frozen scores from later trips with both steering directions represented test transfer.
* Predictions are computed at pose cadence with prior car/parameter samples, then interpolated using timestamps. Discard gaps over 75 ms. Learn an equivalent steering angle using the aligned DBM yaw slope and roll contribution, retaining the V4.1 Independent quality gates and signed support. No fitted delay, torque threshold or change to actuation timing. A fixed 55 ms is a test hypothesis, not a sensor or actuator calibration.
* `timing_mae_mps2` compares stock yaw at multiple offsets in milliseconds on the same samples. `moments_mps2` adds signed bias (prediction minus measurement) and RMSE. `windows_30s` counts closed intervals with at least 150 paired points, wins and losses versus aligned stock, and summed per-window MAE gains (divide by blocks). These adjacent windows are not independent statistical trials. Speed bands use 10 and 20 m/s; near means under 2 degrees after offset removal. Moving means over 5 degrees/s. Stable describes instantaneous motion gates, not a completed learning window.
* `control_coverage` and `control_abs_mps2` require synchronized, active, unsaturated curvature control with PID and valid CurvatureD telemetry. Report actual P, I, P+I, additive CurvatureD correction, current model delta, and estimated change in instantaneous PID error. On compatible VW MEB configurations, estimate the QFK correction before limits using the most recent IC measurement. These are absolute curvature terms scaled by speed squared, not new commands. Only `realized` uses lagd's estimated command-to-response delay to compare a previous real target to measured yaw. No counterfactual path, PID integration, driver feedback or lane-keeping improvement is inferred.
* Use `python -m unittest openpilot.selfdrive.locationd.test.test_steering_shadow` in addition to the V3/V4 suites. For rollout decisions compare frozen versus aligned by speed, direction, contact, bank and motion across trips; inspect sparse support, tails and regressions before considering any active changes.

## V4: passive steering map

V4 runs alongside V3 in the same process, without a new publisher, controller dependency, Params key or actuator path. The HUD, legacy report fields and CSV trace still describe V3. V4 results are under `steering_model` in the report JSON. The existing opt-in, freeze, vehicle key, reset and archival rules apply. The private cache contains an optional versioned map; a missing or damaged map does not discard V3. A frozen run scores without fitting. No map is installed into paramsd or controlsd.

This is a different question from tracking error: does measured, offset-corrected steering explain simultaneous calibrated yaw better than the stock DBM? Pair car state and live parameters at or before the device pose timestamp. Do not shift by command delay. For each point, before updating, compare:

* `dbm`: unchanged VehicleModel with live ratio, stiffness and bank.
* `angle`: shared nonlinear steering curve, same DBM.
* `angle_speed`: additional speed-specific deviations shrunk toward the shared curve.

`mae_mps2` is the mean absolute value of (predicted curvature − measured yaw rate / speed) × speed², not a lane error or a simulated closed-loop improvement. Group rows overlap. The speed bins use the nearest anchor for reporting. `steady` scores the last observation of a settled window; `all` includes transients and hand contact. This is a steady-state steering proxy. It cannot identify mechanical progression independently of angle signal processing, tires, bank or error in the live model. It does not model actuator dynamics.

The odd map interpolates effective steering degrees at 0.25–512° knots relative to the live scalar ratio. Zero is fixed. Divide the mapped degrees by that ratio for effective wheel degrees. The same strictly increasing curve supports the inverse lookup. `shared_deg` and `speed_deg` give mapped steering degrees, not ratios. `support` is effective weight per [shared, then speed row][angle knot][negative, positive], not independent trips. Until both directions have support the shared estimate stays linear; unsupported local cells use the shared estimate. Beyond the speed anchors local influence fades out. Learning remains adaptive at capped support.

Only forward motion and valid sensor, calibration and live vehicle data are scored. For the V4 reference a missing IC contact signal, steering intervention, excessive motion, uncertain tilt or unsettled samples prevent learning. One bounded update at most per disjoint half-second window. Above 2° roll the reference scores only. A 45° steering cutoff is not applied here: large angles are reported separately. Beyond paramsd's linear region some live parameters can be held, and the linear tire approximation becomes less reliable. Do not interpret these data as validated steering geometry. The synthetic large-angle test covers the data path only.

### V4.1: passive trials

The original V4 map stays in place. Two independent maps in `steering_model.variants` start empty, even when resuming an existing V4 cache. Each uses its own non-overlapping windows and has its own update, rejection and directional support counts:

* `light` allows slight torque but not steeringPressed or steeringDisengage in the preceding half-second.
* `independent` does not use torque magnitude or contact level for training. Both trials require known contact telemetry so that the comparison remains attributable. Unknown is never counted as clear.

Both require valid live parameters and sensors, measured and estimated roll strictly inside ±10°, roll uncertainty below 1.5°, agreement within 0.5°, and the existing motion and stability checks. Neither assumes every roll inside the paramsd envelope is reliable. The 2° boundary only labels banked updates in these trials.

Compare `dbm`, `angle_speed` (reference), `light`, and `independent` in the same `mae_mps2` row. All predictions precede updates. Check `contact/{clear,slight,pressed,unknown}` and their near/outer subsets. The steady rows select different windows; do not compare across rows. The learned angle counts use the median offset-corrected angle, while the over_45 score group uses raw steering. A frozen replay on another route avoids fitting the evaluation samples.

Optional replay flag `--dynamics`: `dynamic_mae_mps2` compares the stock steady DBM with OpenDBC's two-state bicycle dynamics using the same scalar ratio, stiffness, measured steering and estimated roll. The dynamic baseline has no learned map and no yaw feedback. It starts at equilibrium, excludes the first second after each restart, and reports paired samples only. Moving means absolute steering rate above 5°/s. This comparison runs offline only.

For isolated segments use `--preload-car-params` to read fixed geometry from the first segment before replaying its measurements. This changes the available sample count, not the measurement timestamps. Leave it off for legacy comparisons. Train on one route and evaluate the same cache with `--frozen` on different routes. Compare both directions, near-center error and support before interpreting gains. Run the V4 tests with `python -m unittest openpilot.selfdrive.locationd.test.test_steering_model`.

The offline `dbm_50ms` control compares measured yaw with the stock model's predicted yaw interpolated at t − 50 ms. This exploratory offset was selected on one Born route. It is not a measured actuator delay or a change to control timing.

## Using the observer

When parked and offroad, open **Settings → ictoggles → Steering Observer** on the compact display or **Settings → infiniteCable → Steering Observer** on the large display. The menu closes on an onroad transition. All three switches are independent of CurvatureD. The observer never switches another controller off or on.

* **Observer** enables the diagnostic process on the next drive. The default is off.
* **Freeze learning** scores the saved fit without changing the saved cache. Leave this off for the first collection. With no suitable cache the frozen mode has no trained model to score. Scoring still records diagnostics.
* **Live status** shows an optional, read-only OBS badge with the accepted sample count. Learning means new samples arrived in the last interval, Waiting means none arrived, and Frozen identifies evaluation mode. The indicator hides on alerts, narrow views or stale heartbeats. It uses shared memory, not a continuous stream of writes to persistent storage.
* **Reset data** requires a second confirmation. It removes the observer cache, the reports and the frozen setting. It does not change the enable or HUD switches. A generation marker isolates deferred saves from a reset.

Use the trip button to cycle through the last six reports, latest first. Dates are in UTC. The report label records the mode of that drive, while the switches apply to the next drive. Curves shows local residual medians and the pooled reference against absolute curvature on a log scale. Unobserved cells are blank. The static grid spans drive sessions. Dynamics shows prediction counts and mean absolute errors in m/s² per phase for the selected session. Quality shows coverage, cells with support on both sides over multiple sessions, and the most frequent exclusion reasons. Coverage is not a calibration percentage or a steering quality rating. Sessions without accepted samples are skipped.

## Comparing trips (evaluation version 2)

Open Dynamics while parked. Tap the top-left table header to cycle between three views. Errors are mean absolute errors in m/s². A dash means no comparable estimate. Older reports retain the all-points view. Empty sessions no longer replace useful reports or consume history slots.

* **All points** uses each point with a dynamic prediction. Zero predicts zero residual. Model uses the difference between desired and current model curvature times speed squared.
* **Paired** compares zero, model, static and dynamic on exactly the points where both learned predictions existed. The count often drops, particularly at center. Compare within each row.
* **Maneuvers** gives each completed maneuver one vote per non-center phase and commanded direction. The displayed count is the number of such votes. One turn can contribute to several rows. This prevents a long turn from dominating a phase. Ongoing maneuvers enter at the next boundary or final save.

From center is a subset of Building with absolute desired curvature below 16 × 10⁻⁶/m at the earlier sample (about 200 ms before the command). It excludes sign reversals. Do not add its count to Building. The maneuver view applies the same subset rule.

Cache format and report version stay at 1. New reports set evaluation_version to 3. Phase keys retain mode/phase/sign. Aggregate predictions with predictions as weights and paired_* fields with paired as weights. In maneuvers these counts refer to phase votes. from_center and delay_ms are additional point summaries, the latter grouped by selected delay rounded to 50 ms across phases. Delay groups are descriptive and cannot identify the physical actuator lag. No raw sample history is persisted. Rejections distinguish roll, ratio and stiffness after the existing model validity check.

## V3: passive stability comparison

Leave Freeze learning **off**. A fixed copy of the first warm V2 dynamic fit (restored or after 100 updates) is saved alongside the original online fit. V3 predicts that fixed reference plus a four-term ridge correction: constant 0.05, target, target minus model, and change in target curvature scaled by current speed squared. The constant allows a signed bias, not a steering zero measurement. The near band (absolute desired curvature below 64 × 10⁻⁶/m) and outer band never share updates. Band crossings are scored only. Near training also requires both model curvatures inside the band. The original center phase remains 16 × 10⁻⁶/m.

The optional carStateIC signal must be fresh and clear from command through response for V3 training. Missing evidence is unknown. A slight press is not proof of driver contact and causes no extra timeout. The original override and roll exclusions still apply. Response motion is used for classification only. Provisional quiet limits: calibrated versus filtered roll at response within 0.5°, body roll rate within 3°/s, vertical acceleration population deviation over ten consecutive accepted responses ≤ 0.5 m/s². Projected yaw-rate uncertainty retains V2's < 0.1 rad/s validity gate and is grouped to the nearest mrad/s, not used as a motion veto. These are exploratory filters, not steering limits. Motion summaries use radians, seconds and SI units except angle offsets in degrees (slow average and total minus average).

Dynamics → V2 / V3 shows pointwise mean absolute errors in m/s² on identical points after 20 updates in that band (one update every fourth eligible point). Frozen is the fixed V2 reference, V2 is the normal fit, V3 is the separate candidate. No candidate means no paired score. The manual freeze still stops all training. The JSON comparison.groups rows overlap: samples count observations, baseline counts online_error and fixed_error pairs even during V3 warm-up, predictions counts all four matched *_abs_error values. Movement and contact flags are descriptive, not additive. The comparison measures residual prediction, not closed-loop performance.

For a held-out check, enable Freeze learning while parked before a new trip. Verify frozen is true and updates_this_trip is zero. same_training_session is true for a known session match to the saved fit, false for a different known session and null when unavailable. A different session alone does not establish route independence. Turn freeze off to resume learning. Keep normal controller settings unchanged during a comparison.

## Entry points

* `steering_learner.py` contains the numerical estimator.
* `steeringd.py` reads seven generic services, joins command and response times, and writes private diagnostic snapshots. The manager predicate requires a started car and `EnableSteeringObserver` (default off). Live integration requires a native build including the new Params keys. No device activation is part of this experiment.
* `steering_replay.py` exercises the same input adapter from complete local rlog segments. It requires the fork's Python environment with pycapnp and zstandard. Replay does not access Params. Supply numerically ordered segments from one trip per invocation. Use new output directories.

```sh
python -m openpilot.selfdrive.locationd.steering_replay --out train trip-a/0/rlog.zst trip-a/1/rlog.zst
python -m openpilot.selfdrive.locationd.steering_replay --cache train/cache.json --frozen --out test trip-b/0/rlog.zst
python -m unittest openpilot.selfdrive.locationd.test.test_steering_learner
```

Use a matching vehicle for both trips. Frozen replay scores previous estimates without fitting. For sequential learning supply the cache without `--frozen`. Reports omit raw identifiers, positions and raw CAN. Keep traces and caches local. The OpenDBC companion branch adds contract checks only and is optional at runtime.

## Interpretation

For a target at time t and a device pose at t + lateralDelay, the label is

```
v(t)^2 * (controlsState.desiredCurvature(t) - calibrated_yaw_rate(t + delay) / v(t + delay))
```

Units are m/s². A positive signed label means the observed curvature was numerically smaller. The diagnostic uses the last available sample at or before each timestamp. Motion uses deviceMotion.timestamp, including projection of angular velocity onto the calibrated yaw axis. The other streams use logMonoTime. Lag comes from lateralDelay, including its initial estimate. Unestimated delays are identified in the snapshot. No automatic lag search. The stream excludes stale or invalid inputs, reported driver intervention, inactive or saturated control, faults, indicators, excessive roll, low speed and requests above 1 m/s². History is discarded across interruptions. Conflated live inputs can miss very short events. No vendor override bit or car-specific torque threshold is assumed. The generic signals cannot identify hand contact or every downstream limit.

* **Static.** Only steady samples contribute. A maneuver ends at a direction reversal, prolonged center crossing, gap or interruption. A signed speed/curvature cell receives at most one through-origin slope per such episode. Very small accelerations are excluded. The slope is relative remaining error. Up to 48 episodes per side are kept per cell. Medians give a shared curve. Local deviations are shrunk toward the shared value using support across sessions and both signs, with a penalty for median absolute deviation. The score is a heuristic, not a probability. A locally empty cell may have a pooled prediction with zero local confidence. Interpolation preserves constant proportions. There is no extrapolation outside the center grid.
* **Dynamic.** A six-feature online ridge regression uses signed target acceleration, its nonlinear magnitude and speed interactions, current target minus modeled curvature, and 200 ms changes in target and model in acceleration units. Coefficients are shared across phases. Separate breakdowns cover center, steady, building, returning, reversing and settling by sign and controller state. Every fourth accepted sample updates discounted sufficient statistics. Every 20 updates the coefficients are refreshed. Scoring precedes each update. The first 100 updates are warm-up. No raw torque enters the regression. Torque and available PID magnitudes are diagnostic only and retain the controller's units.
* **Baselines.** Compare dynamic_abs_error against zero_abs_error (predict no error) and model_abs_error (assume the current model curvature persists). Compare paired_dynamic_abs_error and paired_static_abs_error only on rows with both predictions. Always inspect counts, sign coverage and the profile of learned vehicle parameters. A small prediction error is not proof of better lane keeping.

## Storage and review

`SteeringObserverReport` and `SteeringObserverCache` are dedicated persistent, DONT_LOG byte parameters containing JSON. The service snapshots approximately every 30 s and at orderly shutdown. The report describes the latest session. The five prior reports are stored in `SteeringObserverHistory` when the next session is saved. The versioned cache holds bounded statistics and completed episodes. It is rejected on corruption or vehicle-key mismatch. A cache key uses the reported identification and geometry only for isolation. Missing or generic VINs reduce isolation. A route hash helps avoid counting a process restart as a separate drive when CurrentRoute is available. If absent, counts refer to process sessions. Use the offroad reset confirmation to remove the cache and all reports.

The replay writes report.json, trace.csv and, unless frozen, cache.json. CSV timestamps refer to response event log time. All numeric columns besides time are in m/s². The report contains signed phase statistics and a grid indexed by curvature then speed. Profile tuples contain initial, minimum, maximum and latest values.

Review on independent trips, vehicles, tire conditions and controller modes before drawing conclusions. Firmware changes, changes in the active controller, or a switch between cars without distinct IDs warrant starting a new cache. This diagnostic does not establish a mechanical steering ratio, friction coefficient, or causal effect of a different controller.
