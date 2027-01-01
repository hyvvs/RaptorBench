# Raptor Bench 5.5 · PX4 campaign

These are development tests of a patched PX4 **v1.17.0** SIH airplane (10041). Every scheduled case starts its own local PX4 process. None connects to a vehicle. An attempt can stop before its intended challenge. The test ID, seed, executable hash, ULog digest when available, outcome and first error travel together. Extra tuning runs, replays, unit tests and reruns do not add to the denominator.

## What changes in 5.5

- When the aircraft is climbing or banking, the planner can slow down less. The additional reserve can never raise the preceding request. The measured airspeed veto and slew limit still apply. A calibrated speed audit checks the interval between guidance updates separately.
- A small correction responds to persistent excess distance on a continuous, stable track. It fades as the offset shrinks. It clears when closing rapidly, inside the uncertainty band, at an airspeed limit or on loss of trust. After a gap a new motion fit is required. No stored distance correction can drive through a visual interruption.
- **Flight review** asks for a distance tolerance. It reports range availability, following time, time in band and time with the entire reported uncertainty interval inside that band. Each eligible interval requires two consecutive qualifying endpoints less than 250 ms apart. Missing uncertainty earns no credit for the strict measure. The default ±5 m is a reporting choice. It does not set the aircraft's distance, prove continuous visibility between frames or establish the identity of an individual bird.
- [Camera experiments](VISION55.md) add stereo images, calibrated video replay, latency, ambiguity and detection scoring. [Livox experiments](LIDAR55.md) exercise the production decoder and clearance logic. These tests are separate from physical validation.
- [Aircraft, contact and power analysis](PHYSICS55.md) adds an editable component comparison and estimates wing, tail and propeller clearance, stopping distance, bounce, loads, battery temperature and observation time after reserving energy for return. [Landing repeatability](APPROACH55.md) compares predictions on held-out repetitions. All are experimental diagnostics.

## Test matrix

| IDs | Group | Count | What the fixture asks PX4 to do |
| --- | --- | ---: | --- |
| 1–45 | Regression | 45 | Repeat the original five winds and three scenarios three times. Track or avoid vertically for 120 s, or request Return when visibility ahead is removed after 45 s of search. |
| 46–145 | Weather | 100 | Fly a rotating mix of directions, gusts, multi-frequency turbulence, vertical air motion, shear and combined disturbances. |
| 146–245 | Surface | 100 | Fly the same calm approach with one of six simulated contact resistances. Compare the independent slope and surface calculation. |
| 246–345 | Camera | 100 | Fly on delayed, noisy stereo geometry and a varying synthetic trajectory. Record the camera coordinates for image tests. |
| 346–420 | Sensor | 75 | Stop one simulated sensor after arming and before release. Verify release was withheld and PX4 disarmed. |
| 421–470 | Power | 50 | Present battery faults to the companion during ground review. Check it sends no launch command. |
| 471–520 | Link | 50 | Interrupt a telemetry stream during the countdown. Check ground rejection. |
| 521–620 | Aircraft | 100 | Vary mass, thrust, motor lag, drag parameter and inertia around the generic SIH airplane. Check parameter readback. |
| 621–650 | Extended | 30 | Request 180 s of survey, half with the extra vertical reflectors. |
| 651–900 | Combined | 250 | Combine seeded aircraft, wind, contact, stereo and trajectory variations over 60 s of survey. |

The schedule specifies **725 takeoff-through-disarm attempts and 175 ground challenges**. Weather, surface, camera and aircraft groups request 30 s of active survey. Each positive test includes the full countdown, simulated hand launch, climb, survey handover, return, approach and belly landing unless stopped. The same 55 m goal and 12 m lower guard are simulation fixtures inherited from the earlier comparison. They are not biological recommendations. The three ground groups test the launch sequence only. They do not prove in-flight failure recovery.

### What affects the flight

The seven seeded wind modes in [sih_wind.hpp](sih_wind.hpp) act on the SIH air-relative velocity. A second implementation in [wind_report.py](wind_report.py) compares independent position truth with measured pitot readings. The bottom 2 m taper to zero. This is a mild, synthetic disturbance model. Surface resistance adds a bounded ground force only at contact. Terrain height remains level. Slope, roughness, snagging, rebound and structural loads are sensitivity calculations after flight. The SIH parameter changes are small variations around a generic 0.3 kg airplane. The proposed V-tail layout and parts calculator are separate from that dynamic model.

The 350 camera and combined cases replace ideal range with projected stereo measurements, disparity noise, a calibration offset, subpixel centre error and one scan of delivery delay. The original capture time is retained. The app still has to resolve the programmed interruptions. The onboard test input is analytic. The separate image replay uses generated scenes and actual recorded SIH view geometry where available. Inference uses a local trusted YOLO checkpoint. These scores do not drive PX4 and no rendered bird carries a verified species identity. The in-flight obstacle fixture supplies analytical point returns, including a stationary post. The separate Livox replay includes malformed, incomplete and between-beam evidence. A correct refusal to clear a sector is distinct from detecting a hazard.

### Pass criteria

Every flight must show the expected mode sequence, confirmed arming, no PX4 failsafe, fence compliance, ordered requests, takeoff detector and health evidence, the scheduled survey, the expected Return trigger, landing and disarm. The flight audit checks the known test point against the flown ground track, requires actual lateral displacement and verifies the vertical exercises where requested. The search-only regression instead requires an explicit blocked route and no more guidance. A touchdown alone does not establish a pass. Regression retains the original mission, landing precision and speed audits separately. Expanded flights additionally require an uninterrupted airspeed record within 9.1–20 m/s during the active survey, complete replay inputs and both contact and stop within 10 m of the fixed point. No failed test is replaced by a later attempt.

Ground passes require the exact expected response and a matching ULog. A different exception, even a conservative stop, does not prove that the intended fault was handled. [Ground test details](FAULTS55.md)

## Reproduction on Linux

Use the [pinned PX4 simulator build](../px4/README.md#build-the-landing-comparison), the current [SIH installer](prepare.py) and the [software test setup](TEST_PLAN.md). Rebuild after the new wind and contact headers have been installed. Use Python 3.11 or later. Run from the repository root with a local build and a new output directory. Set the two paths first.

```bash
BUILD=/absolute/path/to/PX4-Autopilot/build/px4_sitl_default
OUT=/absolute/path/to/new-output
mkdir "$OUT"
python3 sitl/campaign.py "$OUT/regression" --build "$BUILD" --repeat 3 --sim-speed 4 --jobs 3 --instance 30
python3 sitl/speed_audit.py "$OUT/regression" > "$OUT/speed.json"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --jobs 3 --instance 10
```

A nonzero exit means at least one test failed or execution stopped. Inspect the records before continuing. Use `--groups weather surface` or `--only 46 900` for focused checks. Use `--resume` only with the same build and sources. It will not overwrite a completed trial or an interrupted folder. A rerun needs a different directory. Worker ranges on the same host must not overlap. The speed factor is a request to the platform. Scheduling and sensor noise can vary between runs even with the same seed. The expansion flight countdown is aligned between 2 Hz heartbeat edges, preserving all state checks.

Full raw logging can take tens of gigabytes. The optional `--compact` flag removes each new trial's bulky raw ULog, setup copy and per-command stream after the audit and digest have been written. It preserves the result, failure details, console and sampled views. A hash cannot reconstruct an erased ULog. Omit the flag for independent raw-log reanalysis.

### Extra tests outside the 900

```bash
python3 sitl/lidar55.py --count 240 > "$OUT/lidar.jsonl"
python3 sitl/replay55.py "$OUT/scenes" --model /trusted/yolo11n.pt --frames 24
python3 sitl/replay55.py "$OUT/views" --model /trusted/yolo11n.pt --sweep "$OUT/expanded" --frames 12
python3 sitl/approach55.py sitl/wind54.json "$OUT/regression/report.json" --surfaces "$OUT/expanded" --markdown
python3 sitl/parts55.py --html "$OUT/parts.html"
```

**What remains physical** is detailed in the [field checklist](../FIELD_VALIDATION.md). Flight results on this generic model cannot specify the finished aircraft, prove silent operation, establish wildlife response or validate an unsupervised field mission.

### Comparing grid effects separately

The [optional sensitivity test](sensitivity55.py) reruns a camera case with and without a more precise bound for an occupied grid cell intersecting the straight response segment common to all tested paths. Both versions use all stored endpoints, uncertainty, time padding, route checks and height vetoes. Field operation and the original campaign keep the default geometry. The [six additional flights](sensitivity55.json) all passed, and none used the new refinement. The original failure in case 246 was not reproduced. These extra flights establish no improvement and are excluded from the campaign total.

```bash
python3 sitl/sensitivity55.py "$OUT/response" --build "$BUILD" --instance 61 --ids 246 --repeat 3
```

The review also counts sustained airspeed shortfalls. A period qualifies when a tracked bird is beyond the upper review band and the airplane reports at least 2 m/s less airspeed than requested throughout two or more continuous seconds of following. It is an indicator of a possible performance limitation, not an estimate of motor output. In weather case 46, 22.48 of 25.14 follow seconds qualified. The 23.03 m mean absolute distance error makes this a poor study interval even though it passed the flight checks.

### Saving and checking a campaign

During the first 5.5 run, temporary storage was cleared after 840 cases. The running counter showed 759 accepted and 81 failed. Only the [original regression set](wind55.json) and separate published experiments survived with detailed evidence. The first run's counters cannot establish a full campaign result. The replacement campaign starts all 900 cases again on a single rebuilt binary. Earlier results and reruns stay out of its total.

Use `--compact --keep-failures` with the expansion runner to keep failed trials locally and remove bulky log streams from successful trials after scoring. Supply `--watch 10` to the flight replay when running it in parallel. Each replay waits for the atomic record of its own trial. The [checkpoint tool](ledger55.py) saves complete batches of 25, with a smaller batch of five at the end of the extended group. Run it repeatedly using the same evidence directory. It refuses to overwrite a changed batch.

```bash
python3 sitl/ledger55.py save "$OUT/records" "$OUT/expanded" "$OUT/views" "$OUT/scenes"
python3 sitl/ledger55.py restore "$OUT/records" "$OUT/restored"
```

Add `--partial` to inspect a checkpoint before completion. Restoration creates a new directory. Each line contains a case audit including the outcome, available hashes, the post-flight physics record when available, and camera replay scores and sampled coordinates when applicable. It does not contain a raw ULog, full camera stream, model weights or control log. The 100 generated clips have their own score records. Regression and speed records use their existing separate JSON formats. To check a full archive's images against the saved pixel digests, use the same rendering environment and run

```bash
python3 sitl/replay55.py "$OUT/checked" --model /trusted/yolo11n.pt --sweep "$OUT/restored/expanded" --archived
```

### Reading a failed trial

For a local sweep that retained every failed ULog, run the following command before freeing disk space.

```bash
python3 sitl/duplicates55.py "$OUT/expanded" --all-failures > "$OUT/timestamps.json"
```

The check compares each file's hash with the original audit, then examines adjacent samples for exact repeats, different values at one timestamp and reversed time. It checks all parsed columns of the listed topics for the first instance. Omit `--all-failures` to examine ground tests only. A nonzero exit indicates missing records or a failed inspection. A repeated row can explain a strict timestamp check and can also occur alongside an unrelated failure. This analysis never changes mission scores. It requires the raw logs, which are absent from restored checkpoints.

The separate coverage chart counts only expanded flight passes with complete timing evidence. During a qualifying interval both reported distances and their uncertainty bounds must fit the 50–60 m study band. The denominator is eligible FOLLOW time, not total time airborne. A zero is retained. Missing records are counted separately. The camera report pools detections by scene conditions and separates the error of stereo matching on known crops from the detector's ability to locate a bird.
