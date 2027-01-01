# Raptor Bench 5.8 flight study

[Flight dashboard](Flight_study58.html) · [Attempt archive](qualification58.json) · [Wind study](wind_study58.json) · [Development plan](../ROADMAP.md)

**79 of 80 main flight scenarios passed. All 80 landed and disarmed.** One flight failed its log audit. In a separate repeat the aircraft ran out of acceptable turns after a gap in observations. The new controller improved observation time in the new scenarios but lost time on the standard wind tests. Keep this revision experimental.

These tests used the same PX4 v1.17.0 SIH generic airplane build as [5.7 B](https://github.com/hyvvs/RaptorBench/commit/34f3903b138fe2d8b01645b49c6a7ecc7c10a9ec). The simulator adapter used synthetic observations and clearance measurements. It did not test a V-tail, a physical camera, a Livox scanner, an installed ROS 2 link or real birds. The camera and YOLO software were unchanged. The 55 m goal, 12 m exclusion distance and other test inputs are simulator settings. The researcher still sets the distances.

## Main flights

| Scenario group | 5.7 B passes | 5.8 B passes | 5.8 landed and disarmed |
| --- | ---: | ---: | ---: |
| Difficult cases | 37/38 | 38/38 | 38 |
| Separate checks | 11/12 | 11/12 | 12 |
| Standard wind and return tests | 15/15 | 15/15 | 15 |
| New scenarios with three seeds across five winds | 15/15 | 15/15 | 15 |

The first 65 were already in the [5.7 study](RESULTS57.md). That comparison changed from 63/65 to 64/65. Cases 59 and 767 passed this time. Case 695 failed. The last 15 are new paired runs on both versions. Small numbers of runs, repeated seeds across winds and variation in scheduling limit what can be inferred from these differences.

## Did observation quality improve?

Distance error is the mean absolute deviation of the simulated reference range from 55 m during following, averaged equally across flights. A qualifying clip needs five continuous seconds meeting the [tracking, timing and distance criteria](../app/OBSERVATION60.md), including the entire reported range uncertainty inside 50–60 m. Clip share uses all active survey time, counting loss of view and diversions against it. These are potential observation windows. No video quality was scored.

| Paired passes | Mean error, 5.7 → 5.8 | Qualifying seconds, 5.7 → 5.8 | Clip share, 5.7 → 5.8 | Mean peak height loss, 5.7 → 5.8 |
| --- | ---: | ---: | ---: | ---: |
| New scenarios (15) | 3.314 → 3.269 m | 391.485 → 415.390 | 37.34% → 39.61% | 1.95 → 2.41 m |
| Standard tracking and vertical avoidance (10) | 2.787 → 2.907 m | 737.280 → 714.665 | 61.49% → 59.61% | 4.23 → 3.79 m |

Nine of the 15 new pairs improved in mean error, but their median error rose from 2.40 to 2.64 m. The standard tracking runs spent 225.01 s too far away with a sustained airspeed shortfall, up from 208.07 s. All 15 standard flights passed the calibrated airspeed audit. The five blocked-return searches have no observation target and contribute no clip time.

### Results by wind on 5.8

All flights in these rows passed. The new scenarios have three tracking flights per wind, with 60, 60 and 90 planned survey seconds. Standard tracking has two 120-second flights per wind. Height loss is averaged over flights. Minimum speed is the lowest recorded survey calibrated airspeed in the group. The [dashboard](Flight_study58.html) compares both versions by wind.

| Set | Wind | Mean error (m) | Clip time (s) | Clip share | Height loss (m) | Min speed (m/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| New | Calm | 2.11 | 93.60 | 44.61% | 1.15 | 10.09 |
| New | Head | 2.44 | 121.35 | 57.85% | 1.31 | 9.58 |
| New | Cross | 3.61 | 75.40 | 35.96% | 3.71 | 9.64 |
| New | Tail | 5.17 | 32.99 | 15.73% | 4.13 | 10.69 |
| New | Gusts | 3.02 | 92.07 | 43.91% | 1.73 | 9.42 |
| Standard | Calm | 0.88 | 212.76 | 88.73% | 1.75 | 10.54 |
| Standard | Head | 2.90 | 146.07 | 60.93% | 4.59 | 9.41 |
| Standard | Cross | 4.42 | 91.21 | 38.04% | 5.45 | 9.87 |
| Standard | Tail | 2.80 | 150.97 | 62.96% | 2.63 | 10.34 |
| Standard | Gusts | 3.54 | 113.66 | 47.39% | 4.55 | 9.80 |

For the original 50 there were 47 paired passes, excluding 59, 695 and 767. Mean error fell in 28, yet the overall mean rose from 8.245 to 8.272 m. The 37 difficult pairs increased from 9.461 to 9.572 m and the ten separate pairs improved from 3.744 to 3.463 m. Time supported within the distance band rose from 48.79% to 48.94% of following. This last measure includes brief intervals and excludes other survey phases, so it cannot be compared directly to clip share.

## Recovery after an interruption

[Turn replay](replay58.py) · [Five traces](replay58.json) · [Controller](../app/local_guidance.py) · [Velocity and turn estimates](../app/flight_dynamics.py)

In five older failures of case 767 the survey ran out of paths during a brief ambiguous sighting. The replay uses the final 33 records of each trace, the original aircraft poses, matched synthetic camera measurements and the recorded 41 m scan horizon. In the 5.8 replay all 425 final turns were still rejected. The last known position ruled out 355 and the current position ruled out 70. Each turn reports only the first failed condition. The aircraft cannot change course retrospectively in these traces.

Revision A leaves more lateral room near a previous position and discourages reversing a diversion during roll-in. A new velocity fit alone cannot end the hold. After the test interruption the fit was ready on frame five, but the hold delayed following by a further two or three frames in the stress exercises. Revision B also uses the whole-window velocity fit and a longer history to avoid switching turn direction on noisy samples. Neither revision reduces the separation checks, changes the configured speed limits or permits guidance after every turn fails.

- In exploratory runs A passed one of four 767 flights and B passed four of four. Both passed two of two 662 flights.
- In separate confirmation runs on 767, 5.7 B passed zero of three and 5.8 B passed two of three. In the remaining failure 62 turns conflicted with the previous sighting and 23 with the current one. Automatic Return also lacked clearance. This remains unresolved.
- The [regression tests](../app/test_recovery58.py) check for continued restraint when another or unidentified bird appears and for a silent command socket on plan refusal. Synthetic identity tokens cannot establish real reidentification accuracy.

## Two different timing problems

**Case 59, before sending a request.** The [telemetry tests](DEADLINE58.md) reproduced a rounding error exactly at the inclusive 20 ms deadline. Integer nanosecond comparisons accept the boundary and reject a one-nanosecond overrun. The original trace is too coarse to prove this caused the 5.7 failure. A single worker sent 306 requests with a longest review of zero simulated ticks. Under concurrent load 304 requests had a longest review of one 5 ms tick. Peak backlogs were 169 and 185 bytes. These timings cannot measure latency on a physical companion computer.

**Case 695, after flight.** Two different local position samples from 0.390 and 0.405 s had the same publication time of 0.405 s. The conflict precedes the arming review at 7.24 s. The full log failed validation. An independent [diagnostic](clock58.json) checked the unambiguous approach from 195.355 s, including 2,213 valid range samples. Ground contact was 2.12 m from the test point. Three repeats passed. The failed attempt stays in the score and no log was repaired.

## Sensor coverage and aircraft fit

The [software regression](grid58.py) passed 4,416 of 4,500 exercises, including 878 of 900 reserved ones. The same three distance, three obstacle and 78 combined exercises failed on both revisions. Eight identical CSVs are reused from the [5.7 archive](grid57). The changed [bird](grid58/bird.csv) and [combined](grid58/combined.csv) records retain all outcomes.

In [162 additional sensor exercises](SENSING58.md), 71 completed, 47 ran out of routes and 44 lost tracking. None of the 72 late crossings finished with tracking. Four occupied sectors appeared clear, all excluded by the planner's combined visibility boundary. Further work needs to distinguish blind regions and moving contacts from loss of camera view. These exercises do not simulate the remaining flight after a refusal.

The [lift comparison](LIFT59.md) used the earlier 5.7 wind recordings. Even the optimistic 0.70 m, 2.48 kg example met the assumed lift requirement during only 8.62% of measured tracking survey time. This is a reason to revisit aircraft sizing. A measured airframe, control response, propulsion, power, camera calibration and scanner timing remain necessary for the [hardware work](../FIELD_VALIDATION.md).

## What the archive includes

The archive counts **118 PX4 flight attempts and five PX4 ground checks**. The flights include 80 main scenarios, 15 new baseline runs, 12 exploratory runs, six confirmation runs, two case 59 timing runs and three case 695 repeats. All five ground faults prevented takeoff. Five earlier configurations requested two vertical obstacles in only 60 seconds and were refused before PX4 started. They are recorded separately. Both versions used 90 seconds for those five cases. No repeat replaces a failure. The [5.5 study](RESULTS55.md) remains the last complete 900-case PX4 run.

The archive contains measurements and hashes, selected replay data and the comparison summaries. Raw ULogs and full traces are outside Git. The source check covers the controller and fixture files listed in the archive. It cannot verify the simulator build or recreate every measurement from hashes alone.

### Verify published results

Run from the repository root in the simulator Python environment.

```bash
python3 sitl/qualification58.py --check-source
python3 sitl/brief58.py --check
python3 sitl/study58.py --verify sitl/wind_study58.json
python3 sitl/replay58.py
python3 sitl/deadline58.py | diff -u sitl/deadline58.json -
python3 sitl/grid58.py
python3 sitl/sensing58.py
python3 -m unittest discover -s sitl -p test_qualification58.py
```

### Run the main scenarios again

Use the [local SIH test setup](README.md) with an absolute PX4 build directory in `BUILD`, an empty parent directory in `OUT` and unused simulator instances. Each command writes its own output. Omit compaction to keep the raw logs. The original 50 ran with 11 workers and compacted successful logs. Fewer workers reduce resource demand. Repeats can differ with scheduling.

```bash
ids=$(python3 sitl/review56.py --ids)
python3 sitl/sweep55.py "$OUT/main58" --build "$BUILD" --instance 11 --jobs 3 \
    --only $ids 59 127 195 286 532 611 671 695 723 746 821 877
python3 sitl/campaign.py "$OUT/wind58" --build "$BUILD" --instance 31 --jobs 5 \
    --modes weak_track vertical blocked_return --sim-speed 4
python3 sitl/fresh58.py "$OUT/new58" --build "$BUILD" --instance 61 --jobs 5
python3 sitl/sweep55.py "$OUT/ground58" --build "$BUILD" --instance 11 --jobs 3 \
    --only 381 385 388 421 471
python3 sitl/study58.py "$OUT/wind58" > "$OUT/wind-study.json"
```

To compare new seeds on the baseline, copy only [fresh58.py](fresh58.py) into the 5.7 B checkout's sitl directory and run it there with a new output directory. The archive collector's `--root` mode expects the original study layout, including the exploratory versions, failures and repeat directories. Use the commands above for independent repeat flights.
