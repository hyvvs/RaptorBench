# Raptor Bench 6.1 · PX4 flight study

[Offline flight replay](Flight_study61.html) · [All 900 cases](records61/results61.csv) · [Summary](records61/summary.json) · [Moving crossings](CROSSING61.md) · [Reproduction](CAMPAIGN61.md)

| Study | 6.0 | 6.1 |
| --- | ---: | ---: |
| Scheduled campaign | 890/900 | 888/900 |
| Flight attempts within the campaign | 715/725 | 715/725 |
| Ground challenges within the campaign | 175/175 | 173/175 |
| Separate direct crossings | 18/30 | 28/30 |
| Tailwind subset of direct crossings | 1/6 | 5/6 |

**Nine of the ten previously failed cases passed this time.** Eleven previously passing cases failed. Of the 725 scheduled flight attempts, 720 landed and disarmed, including 5 that failed other checks. These are fresh results on the 6.0 schedule. The simulator can give different outcomes on repeats.

Flight passes held at 715. The two fewer ground passes account for the overall drop. Among the ten failed flight attempts, five landed but failed a data check, three stopped on telemetry timing and two stopped after losing visual contact.

The controller ran on a generic PX4 fixed-wing simulator with synthetic camera and Livox measurements. It used the same PX4 binary, 45 m scan limit, 1 m nominal scanner uncertainty and 4 m crossing threshold as 6.0. No physical scanner or aircraft was tested.

## Late moving obstacles

The 900-case campaign uses a stationary post for lateral avoidance. The separate [30 crossing flights](crossings61.json) add a moving point 43 m ahead. The aircraft changed course, cleared the point, resumed following and passed the mission on 28 flights. The smallest measured separation on those passes was 13.83 m. Ten of the twelve previously failed slots passed. No previous pass became a failure.

Two left-to-right attempts stopped early. In tailwind case 1008, run 2, the planner ran out of admissible turns. In headwind case 1004, run 1, the bird separation check stopped the flight after visual loss. The [crossing report](CROSSING61.md) includes the command timeline, turn vetoes and the experimental speed model. Travel fell short of its lower estimate in 18 of 1,358 overlapping windows, by at most 0.316 m.

Open **Flight_study61.html** locally to replay all 30 PX4 recordings. Failed encounters stop at the last measured position. The viewer does not extrapolate the missing portion.

## Scheduled results

| Campaign group | Attempts | 6.0 passed | 6.1 passed | Gained | Lost |
| --- | --- | --- | --- | --- | --- |
| Regression | 45 | 44 | 45 | 1 | 0 |
| Weather | 100 | 97 | 100 | 3 | 0 |
| Surface | 100 | 100 | 99 | 0 | 1 |
| Camera | 100 | 100 | 98 | 0 | 2 |
| Sensor | 75 | 75 | 73 | 0 | 2 |
| Power | 50 | 50 | 50 | 0 | 0 |
| Link | 50 | 50 | 50 | 0 | 0 |
| Airframe | 100 | 100 | 100 | 0 | 0 |
| Extended | 30 | 30 | 29 | 0 | 1 |
| Mixed | 250 | 244 | 244 | 5 | 5 |

### The previous ten failures

| Case | 6.0 failed check | 6.1 outcome |
| --- | --- | --- |
| 20 | Fixed post | PASS |
| 66 | Fixed post | PASS |
| 69 | Wind evidence | PASS |
| 91 | Telemetry deadline | PASS |
| 686 | Fixed post | PASS |
| 738 | Fixed post | FAIL |
| 769 | Position freshness | PASS |
| 797 | Conflicting landing altitudes | PASS |
| 848 | Validated airspeed gap | PASS |
| 873 | Late scored echo | PASS |

The [fixed-post preferences](STATIONARY61.md) account for bank and lateral drift. On case 738, leftward movement to the pass increased from 0.1905 m in 6.0 to 1.374 m, with 7.009 m clearance. The flight stopped about 43 s after the post appeared, during a later loss of visual contact. Its grade remains FAIL.

### All 12 failures in this run

| Case | Group | Landed and disarmed | Reason |
| --- | --- | --- | --- |
| 207 | surface | No | Global position was 355 ms old at the launch check. The limit was 350 ms. |
| 301 | camera | Yes | Validated airspeed had a 510 ms sample gap. |
| 319 | camera | Yes | Air data had a 420 ms gap in the arming window. |
| 365 | sensor | Ground test | The pilot link rejected an unexpected PX4 state during GPS dropout. The failsafe flag was set from 18.02 to 20.83 s. |
| 390 | sensor | Ground test | During barometer dropout the magnetometer stream had a 530 ms gap in the arming check. |
| 650 | extended | Yes | Two position messages at 280 ms had different sample times of 265 and 280 ms. |
| 738 | mixed | No | Bird separation remained unresolved after visual loss. |
| 744 | mixed | No | Global position was 355 ms old in the ground check. The limit was 350 ms. |
| 773 | mixed | Yes | At 102.32 s PX4 logged conflicting altitude setpoints of 528.493 and 534.345 m. |
| 809 | mixed | Yes | One validated airspeed timestamp did not increase. |
| 830 | mixed | No | Bird separation remained unresolved after visual loss. |
| 883 | mixed | No | After a 50 ms wait, the pose lagged the scan by 186 ms and the camera by 135 ms. |

Both failed sensor challenges stayed on the ground and disarmed. See the [failure records](failures61.json) for timing and post measurements. The [telemetry changes](TELEMETRY61.md) preserve the deadlines and reject contradictory records. A successful repeat of an earlier case cannot establish that the underlying intermittent failure has been eliminated.

## Tracking, recovery and landing

| Wind | Pairs | 6.0 error (m) | 6.1 error (m) | 6.0 in band | 6.1 in band | 6.0 p95 (s) | 6.1 p95 (s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Calm | 229 | 1.671 | 1.633 | 94.83% | 95.43% | 0.945 | 0.945 |
| Crosswind | 32 | 2.044 | 2.259 | 71.41% | 69.29% | 0.960 | 0.960 |
| Seeded combined | 46 | 4.198 | 4.186 | 59.51% | 61.13% | 0.930 | 0.925 |
| Seeded downdraft | 49 | 4.715 | 4.727 | 55.57% | 55.05% | 0.925 | 0.925 |
| Seeded gust | 47 | 5.082 | 5.100 | 51.48% | 51.42% | 0.930 | 0.925 |
| Seeded shear | 49 | 8.982 | 8.894 | 41.94% | 44.05% | 0.925 | 0.935 |
| Seeded steady | 48 | 4.075 | 4.351 | 58.84% | 56.97% | 0.930 | 0.925 |
| Seeded turbulence | 49 | 4.264 | 4.240 | 62.25% | 62.95% | 0.930 | 0.930 |
| Seeded updraft | 48 | 3.706 | 3.561 | 62.61% | 65.00% | 0.930 | 0.925 |
| Gusts | 31 | 1.802 | 1.836 | 84.96% | 84.33% | 0.955 | 0.955 |
| Headwind | 31 | 2.011 | 2.054 | 73.99% | 73.60% | 0.955 | 0.955 |
| Tailwind | 32 | 5.126 | 5.213 | 57.57% | 57.80% | 0.960 | 0.960 |
| All | 691 | 3.496 | 3.503 | 68.37% | 68.71% | 0.945 | 0.945 |

The table compares only passing tracking flights shared by both versions. Error is the mean across flights of the average absolute deviation from the 55 m goal. In-band time requires the full distance interval inside 50–60 m and is measured on 662 matched expansion flights. Recovery p95 is the 95th percentile of time to resume following after visual ambiguity. Across all qualifying 6.1 passes, 1,062 recoveries took 0.872 s on average and at most 0.980 s.

The 706 shared landing passes used the same approach adjustment and original landing mark. Mean contact error changed from 3.160 to 3.216 m. Mean final stop error changed from 3.498 to 3.538 m. The 6.1 mean slide was 5.718 m.

## What was counted

The [flight controller revision](https://github.com/hyvvs/RaptorBench/commit/e6304fae3fd0bac0a726196f42f795c59827b7eb) stayed fixed throughout the scored run. The two scored studies have 930 distinct PX4 log identifiers. The public files contain compact measurements and fingerprints. Repeating the raw analysis requires the original logs.

A workspace restart [interrupted](interrupted61.json) 14 campaign flights and one crossing. We retained the partial identifiers where available and flew those slots again. Five other flights had already landed and disarmed and were assessed from their original recordings. No completed outcome was replaced.

The separate [254 development attempts](development61.json) include 66 crossing trials, ten initial failure replays, three additional post replays and 175 ground trials. The initial focused replay passed 9/10. After the early roll change all three focused post trials passed. During development a changed error message broke the matching check on all 50 link trials. We restored the original message, retained the age diagnostic and repeated the full 175 ground challenges before scoring. Development results are excluded from both scores.
