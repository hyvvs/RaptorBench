# Raptor Bench 6.2 · PX4 flight study

[Offline flight replay](Flight_study62.html) · [All 900 cases](records62/results62.csv) · [Summary](records62/summary.json) · [Moving crossings](CROSSING62.md) · [Reproduction](CAMPAIGN62.md)

| Study | 6.1 | 6.2 |
| --- | ---: | ---: |
| Scheduled campaign | 888/900 | 894/900 |
| Flights within the campaign | 715/725 | 719/725 |
| Ground challenges within the campaign | 173/175 | 175/175 |
| Separate direct crossings | 28/30 | 29/30 |
| Tailwind crossings | 5/6 | 6/6 |
| Headwind crossings | 5/6 | 5/6 |

**11 of the 12 previously failed cases passed this time.** Five previously passing cases failed. Of the 725 scheduled flight attempts, 722 landed and disarmed, including 3 that failed other checks.

The [flight controller revision](https://github.com/hyvvs/RaptorBench/commit/ff6dcefe041ae64ef149907022d6815bfc40990d) stayed fixed throughout both scored studies. The PX4 fixed-wing simulator used synthetic Livox Mid-360L and camera observations. It used the same PX4 binary, schedule, 45 m scan limit, 1 m nominal scanner uncertainty and 4 m crossing threshold as 6.1. No physical scanner or aircraft was tested.

## Late moving obstacles

The 900-case campaign uses a stationary post for lateral avoidance. In the separate [30 crossing flights](crossings62.json), a point moves across the incoming course 43 m ahead. The aircraft changed course, cleared the point, resumed following and passed the mission on 29 flights. The smallest measured separation on those passes was 13.58 m.

Both previously failed slots passed. The second left-to-right headwind repeat of case 1004 stopped after losing visual contact. The bird came back into view for only 305 ms before the separation check stopped guidance. Confirmation requires 350 ms. The [crossing report](CROSSING62.md) compares all three repeats. The aircraft did not use the experimental shorter response allowance on any scored crossing. Observed travel fell below the speed model's lower estimate in 23 of 1,407 overlapping windows, by up to 0.755 m.

Open **Flight_study62.html** locally to replay all 30 PX4 recordings. The interrupted flight stops at its last measured position.

The [longer turn candidate](FOLLOWUP62.md) verified 30/30 on an additional set of fresh flights. It was never used for the 900 cases or the original 30 crossings.

## Scheduled results

| Campaign group | Attempts | 6.1 passed | 6.2 passed | Gained | Lost |
| --- | --- | --- | --- | --- | --- |
| Regression | 45 | 45 | 45 | 0 | 0 |
| Weather | 100 | 100 | 100 | 0 | 0 |
| Surface | 100 | 99 | 100 | 1 | 0 |
| Camera | 100 | 98 | 99 | 2 | 1 |
| Sensor | 75 | 73 | 75 | 2 | 0 |
| Power | 50 | 50 | 50 | 0 | 0 |
| Link | 50 | 50 | 50 | 0 | 0 |
| Airframe | 100 | 100 | 98 | 0 | 2 |
| Extended | 30 | 29 | 30 | 1 | 0 |
| Mixed | 250 | 244 | 247 | 5 | 2 |

### The previous 12 failures

| Case | 6.1 failed check | 6.2 outcome |
| --- | --- | --- |
| 207 | Stale global position | PASS |
| 301 | Validated airspeed gap | PASS |
| 319 | Air data gap | PASS |
| 365 | GPS dropout response | PASS |
| 390 | Magnetometer gap during barometer dropout | PASS |
| 650 | Conflicting position timestamps | PASS |
| 738 | Separation after visual loss | PASS |
| 744 | Stale global position | PASS |
| 773 | Conflicting altitude setpoints | PASS |
| 809 | Conflicting validated airspeed data | FAIL |
| 830 | Separation after visual loss | PASS |
| 883 | Pose lag at sensor alignment | PASS |

### All 6 failures in this run

| Case | Group | Landed and disarmed | Reason |
| --- | --- | --- | --- |
| 294 | camera | Yes | Different navigation commands at the same time (75.650 s) |
| 532 | airframe | Yes | Different navigation commands at the same time (75.245 s) |
| 533 | airframe | Yes | Different navigation commands at the same time (72.720 s) |
| 691 | mixed | No | Airspeed 8.898 m/s outside the approved 9.1 to 20 m/s range. |
| 809 | mixed | No | Guidance stopped after visual loss because bird separation was unresolved. |
| 872 | mixed | No | Guidance stopped after visual loss because bird separation was unresolved. |

The [failure records](failures62.json) link the diagnoses to PX4 log identifiers. The [timing changes](TELEMETRY62.md) preserve the deadlines and reject contradictory records. A successful repeat cannot establish that an intermittent failure is eliminated.

- **294, 532 and 533** landed and disarmed. Two different navigation setpoints were stamped within the same 5 ms simulator tick as the transition from mission item 2 to item 3. The [marker experiment](FOLLOWUP62.md#landing-marker) tested a separate PX4 build on cases 532, 533 and 773. It did not retest 294.
- **691** stopped on an airspeed of 8.898 m/s, below the 9.1 m/s minimum. The controller had been requesting 9.89 m/s. The observed speed triggered the check.
- **809 and 872** stopped after losing visual contact. Case 809 was the only repeat failure from the previous 12. Its earlier failure involved an airspeed timestamp. The 6.2 trace entered search at 92.095 s and stopped at 93.780 s. Case 872 briefly regained the bird twice before the final loss at 95.125 s and stop at 97.220 s. The [additional 809 trials](FOLLOWUP62.md#mixed-case-809) showed mixed outcomes.

These six flights cleared the fixed post by 7.52–10.78 m. Their failures occurred at other checks.

## Tracking, recovery and landing

| Wind | Pairs | 6.1 error (m) | 6.2 error (m) | 6.1 in band | 6.2 in band | 6.1 p95 (s) | 6.2 p95 (s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Calm | 228 | 1.633 | 1.604 | 95.47% | 95.37% | 0.945 | 0.950 |
| Crosswind | 31 | 2.286 | 2.192 | 68.77% | 65.98% | 0.960 | 0.960 |
| Seeded combined | 49 | 4.166 | 4.239 | 60.65% | 58.19% | 0.925 | 0.925 |
| Seeded downdraft | 49 | 4.727 | 4.845 | 55.05% | 52.05% | 0.925 | 0.920 |
| Seeded gust | 48 | 5.082 | 5.137 | 51.49% | 50.82% | 0.925 | 0.925 |
| Seeded shear | 48 | 9.010 | 9.095 | 43.17% | 40.33% | 0.935 | 0.925 |
| Seeded steady | 49 | 4.342 | 4.276 | 56.98% | 56.09% | 0.925 | 0.925 |
| Seeded turbulence | 49 | 4.245 | 4.258 | 62.66% | 62.97% | 0.930 | 0.930 |
| Seeded updraft | 50 | 3.580 | 3.626 | 65.01% | 63.48% | 0.930 | 0.925 |
| Gusts | 31 | 1.836 | 1.740 | 84.33% | 85.16% | 0.955 | 0.955 |
| Headwind | 31 | 2.132 | 2.067 | 73.16% | 73.40% | 0.955 | 0.960 |
| Tailwind | 32 | 5.213 | 5.187 | 57.80% | 57.37% | 0.960 | 0.960 |
| All | 695 | 3.518 | 3.519 | 68.48% | 67.45% | 0.945 | 0.945 |

On matched flights, average distance error was almost unchanged. In-band time fell by 1.03 percentage points. The table compares passing tracking flights shared by both versions. Error is the mean across flights of the average absolute deviation from the 55 m goal. In-band time requires the full distance interval inside 50–60 m and is measured on 665 matched expansion flights. Recovery p95 is the 95th percentile of time to resume following after visual ambiguity. Across all qualifying 6.2 passes, 1,071 recoveries took 0.872 s on average and at most 0.970 s.

The 710 shared landing passes used the same approach adjustment and original landing mark. Mean contact error changed from 3.212 to 3.292 m. Mean final stop error changed from 3.538 to 3.449 m. The 6.2 mean slide was 5.707 m.

## What was counted

The two scored studies have 930 distinct PX4 log identifiers. The public files contain compact measurements and fingerprints. Repeating the raw analysis requires the original PX4 logs.

The [38 development attempts](development62.json) comprise 12 focused repeats of the earlier campaign failures and 26 exploratory crossings across several controllers. The focused set passed 12/12 and the exploratory set verified 16/26. These runs and the [supplementary experiments](FOLLOWUP62.md) are excluded from both scores. Every completed scored result was retained.
