# Raptor Bench 6.0 flight study

[Interactive flight replay](Flight_study60.html) · [All scheduled cases](records60/results60.csv) · [Summary and hashes](records60/summary.json) · [Direct crossings](CROSSING60.md) · [Reproduction](CAMPAIGN60.md)

**890/900 scheduled PX4 cases passed.** The simulator recorded 715 passing flights out of 725 attempts and all 175 ground checks passed. All 19 previous failures passed this time. Ten other cases failed. The [5.9 campaign](RESULTS59.md) passed 881/900.

**18/30 direct crossings verified.** In three fresh sets of ten, the same controller passed 7, 7 and 4 attempts. The eight route refusals and four unresolved bird separation checks remain open. The 900-case campaign uses a stationary post for lateral avoidance. These moving crossings are separate.

All trials used the generic fixed-wing PX4 v1.17.0 SIH simulator with synthetic camera, wind, obstacle and Livox data. No physical aircraft, scanner or bird was involved. The [controller under test](https://github.com/hyvvs/RaptorBench/commit/4c9731c2b1822637a1ab09d7740ff6d460767ecf) stayed fixed for the campaign and crossing repeats. The PX4 executable and the scoring rules match 5.9.

## Flight results

| Group | Cases | 5.9 passed | 6.0 passed | Landed and disarmed |
| --- | --- | --- | --- | --- |
| Standard flights | 45 | 45 | 44 | 45 |
| Weather | 100 | 93 | 97 | 99 |
| Landing surfaces | 100 | 99 | 100 | 100 |
| Camera geometry | 100 | 99 | 100 | 100 |
| Sensor faults | 75 | 75 | 75 | — |
| Power faults | 50 | 50 | 50 | — |
| Link faults | 50 | 50 | 50 | — |
| Airframe variation | 100 | 97 | 100 | 100 |
| Extended surveys | 30 | 28 | 30 | 30 |
| Combined conditions | 250 | 245 | 244 | 249 |

Of the 723 flights that landed and disarmed, eight failed another check. Two flights stopped earlier. The standard group includes 15 search and Return flights without tracking. The other standard flights exercise visual interruptions and an obstacle, with vertical manoeuvres on selected flights.

## The original 19 failures

All 19 passed a separate repeat on **unchanged 5.9**, and all 19 passed one separate repeat with the 6.0 changes. The table shows the later, independently scored attempt in the full campaign. The earlier attempts are in the [development records](development60.json). A repeat pass alone cannot show that a fault is eliminated. Timing and actual simulated flight paths vary even when the settings and seed are unchanged.

| ID | 5.9 issue | 6.0 result |
| --- | --- | --- |
| 75 | Contact or stop outside 10 m | PASS |
| 79 | Invalid vehicle_local_position clock | PASS |
| 84 | Missing flown leftward diversion before pass | PASS |
| 96 | Conflicting position_setpoint_triplet timestamp in current.alt | PASS |
| 102 | Conflicting position_setpoint_triplet timestamp in current.alt | PASS |
| 104 | Contact or stop outside 10 m | PASS |
| 122 | Invalid vehicle_local_position clock | PASS |
| 218 | Missing lateral post observation | PASS |
| 339 | Missing flown leftward diversion before pass | PASS |
| 543 | Bird separation unresolved after visual loss | PASS |
| 559 | Conflicting position_setpoint_triplet timestamp in current.alt | PASS |
| 574 | Invalid vehicle_local_position clock | PASS |
| 639 | Missing flown leftward diversion before pass | PASS |
| 647 | PX4 pose timed out | PASS |
| 790 | Missing or interrupted PX4 vehicle_air_data across arming | PASS |
| 796 | PX4 pose timed out | PASS |
| 812 | Conflicting actuator_servos timestamp in timestamp_sample | PASS |
| 827 | Bird separation unresolved after visual loss | PASS |
| 833 | Missing flown leftward diversion before pass | PASS |

## Failures in this campaign

| ID | Group | 5.9 | Landed | First failed check |
| --- | --- | --- | --- | --- |
| 20 | Standard flights | PASS | Yes | Missing flown leftward diversion before pass |
| 66 | Weather | PASS | Yes | Missing flown leftward diversion before pass |
| 69 | Weather | PASS | Yes | No measured distinction from still air |
| 91 | Weather | PASS | No | Telemetry review took 25 ms against a 20 ms limit |
| 686 | Combined conditions | PASS | Yes | Missing flown leftward diversion before pass |
| 738 | Combined conditions | PASS | Yes | Missing flown leftward diversion before pass |
| 769 | Combined conditions | PASS | No | Global position missing or stale after launch |
| 797 | Combined conditions | PASS | Yes | Two different altitude setpoints at 103.235 s |
| 848 | Combined conditions | PASS | Yes | 435 ms gap in validated airspeed exceeded 350 ms limit |
| 873 | Combined conditions | PASS | Yes | Missing lateral post observation |

Four flights fell short of the required sideways movement. A fifth missed the deadline for a matching post observation. The [telemetry review](TELEMETRY60.md) explains the four timing and data failures. One weather trial lacked a measurable wind effect.

### Steering at the fixed post

The [independent review](post60.py) reads retained failed-flight logs. Positive displacement means left of the incoming ground track. The original scorer requires more than 0.25 m of leftward travel measured from both the post's appearance and the first matched leftward command. The post sits 6 m to the right of the unturned line. A straight flight could miss the 4 m margin without any active avoidance.

| ID | Clearance (m) | Matched commands | Left since appearance (m) | Left since command (m) |
| --- | --- | --- | --- | --- |
| 20 | 5.656 | 24 | 0.2267 | 0.2486 |
| 66 | 5.321 | 25 | -0.1874 | -0.0493 |
| 686 | 5.593 | 21 | 0.1001 | 0.3678 |
| 738 | 5.412 | 19 | 0.1905 | 0.5311 |
| 873 | 8.855 | 16 | 2.7902 | 2.7569 |

Case 20 cleared the post by 5.66 m but moved only 0.2267 m left. In case 66 the aircraft had moved 0.1874 m right by closest approach despite 25 matching leftward course requests. Retain the actual movement check when testing improvements to roll response.

Case 873 cleared the post by 8.855 m. The [original echo check](lateral_exercise.py) requires exactly zero centimetres of vertical offset within 0.35 s. The first four levelled returns had offsets of −5, −2, −1 and +4 cm. The [diagnostic height-band check](turn_room59.py) matched the post on the first scan at 0.010 s, while the first return matching the scoring rule arrived at 0.415 s. This explains the observation failure without changing the grade.

### Wind evidence

In case 69 the predicted RMS airspeed difference from still air was 0.2878 m/s on survey and 0.2474 m/s on approach. Both fell short of the required 0.30 m/s signal. The wind-aware prediction agreed with measured pitot airspeed to 0.198 and 0.203 m/s RMS respectively. This flight landed but did not demonstrate the required wind effect. Reproduce these diagnostics from the original retained logs using `python3 sitl/post60.py "$OUT"`.

## Direct moving obstacles

The [crossing report](CROSSING60.md) and [track data](paths60.json) show all 30 responses. Minimum separation among verified passes ranged from 9.56 to 13.23 m. Verified passes rose from 0/10 on 5.9 to 18/30 on 6.0 with the same 1 m nominal scanner error. The aircraft passed 13/15 when the point moved right to left and 5/15 when it moved left to right. Tailwind trials passed 1/6. Early stops are failures and cannot establish subsequent clearance. In the [separate geometric tests](SENSING60.md), none of the 258 case outcomes changed.

## Distance and tracking recovery

The speed controller and detector stayed unchanged. Course selection now accounts for how the aircraft's bank can carry the bird toward the edge of the camera view. It can also give persistent obstacles more turning room. After an avoidance turn it can briefly favour an intercept of the aircraft's incoming line. The [timing changes](TELEMETRY60.md) retain the 50 ms pose deadline.

On 681 tracking flights that passed in both versions, mean per-flight absolute deviation from 55 m changed from **3.459 to 3.443 m**. Of these, 339 improved, one was unchanged at recorded precision and 341 worsened. In the 652 pairs with follow-time measurements, the share of following time supported in the 50–60 m band went from 67.83% to 68.61%. Both ends of the reported interval must fit. Brief intervals count. The standard flights have no supported-time measurements.

| Wind | 6.0 passed | Pairs | 5.9 error (m) | 6.0 error (m) | 5.9 in band (%) | 6.0 in band (%) | 5.9 p95 (s) | 6.0 p95 (s) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Calm | 235/235 | 230 | 1.662 | 1.676 | 93.71 | 94.74 | 0.945 | 0.945 |
| Crosswind | 35/35 | 31 | 2.163 | 2.082 | 68.74 | 70.94 | 0.965 | 0.960 |
| Seeded combined | 46/49 | 44 | 4.126 | 3.987 | 58.48 | 59.99 | 0.930 | 0.930 |
| Seeded downdraft | 50/50 | 49 | 4.771 | 4.697 | 54.49 | 55.95 | 0.920 | 0.925 |
| Seeded gust | 48/50 | 47 | 4.885 | 4.961 | 52.09 | 51.64 | 0.925 | 0.930 |
| Seeded shear | 51/51 | 50 | 8.871 | 8.847 | 42.80 | 43.00 | 0.930 | 0.925 |
| Seeded steady | 49/50 | 48 | 4.120 | 4.000 | 59.14 | 60.12 | 0.930 | 0.930 |
| Seeded turbulence | 49/50 | 46 | 3.936 | 4.000 | 62.58 | 62.78 | 0.930 | 0.930 |
| Seeded updraft | 48/50 | 45 | 3.683 | 3.790 | 60.36 | 61.13 | 0.925 | 0.930 |
| Gusts | 35/35 | 32 | 1.852 | 1.835 | 83.46 | 83.91 | 0.955 | 0.955 |
| Headwind | 34/35 | 30 | 2.123 | 1.950 | 74.98 | 75.42 | 0.960 | 0.955 |
| Tailwind | 35/35 | 29 | 5.174 | 5.154 | 56.27 | 56.13 | 0.965 | 0.960 |
| All flights | 715/725 | 681 | 3.459 | 3.443 | 67.83 | 68.61 | 0.945 | 0.945 |

Recovery p95 is the nearest-rank 95th percentile in seconds from a request with ambiguous observations to resumed following. The paired mean changed from 0.8728 s to 0.8723 s. Across all 700 passing 6.0 tracking flights, 1,062 recoveries took 0.8727 s on average and at most 0.970 s. Failed flights remain in the outcome totals and do not enter these averages.

## Landing and speed

The [simulator-specific adjustment](LANDING60.md) commands a point 1.4 m earlier along this approach. The reference point and 10 m scoring radii remain fixed. Across matched flights the aircraft stopped 0.98 m closer on average, while the mean error at first contact grew by 1.04 m. These 696 shared flight passes compare the same case IDs. The change applies only to the test mission.

| Measurement | 5.9 mean | 6.0 mean | 5.9 p95 | 6.0 p95 | 5.9 max | 6.0 max |
| --- | --- | --- | --- | --- | --- | --- |
| Contact error (m) | 2.107 | 3.149 | 4.281 | 5.394 | 6.408 | 6.881 |
| Stop error (m) | 4.433 | 3.455 | 7.858 | 6.457 | 9.655 | 7.857 |
| Slide (m) | 5.681 | 5.671 | 8.670 | 8.750 | 10.650 | 10.050 |
| Downward speed at 10 cm (m/s) | 0.770 | 0.774 | 0.943 | 0.973 | 1.229 | 1.160 |

On passing flights the recorded airspeed range was 9.30–14.53 m/s. The longest recorded command interval was 125.0 ms. Standard tests score the contact radius and report stops outside 10 m separately. All passing standard flights stopped within that radius.

## Evidence

The dashboard cross-checks 1,029 distinct log fingerprints from 900 scheduled trials, 99 development trials and 30 subsequent crossing flights. Each scheduled case gets one attempt. A later pass never replaces a failure. The [verification guide](CAMPAIGN60.md) explains the retained evidence, file hashes and original test definitions. The public compact records do not include the full binary logs. The replay uses the recorded ground-truth samples for each crossing up to the end of the available interval.
