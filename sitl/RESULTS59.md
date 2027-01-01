# Raptor Bench 5.9 flight study

[Flight dashboard](Flight_study59.html) · [All 900 results](records59/results59.csv) · [Evidence and source hashes](records59/summary.json) · [Reproduction](CAMPAIGN59.md) · [Development plan](../ROADMAP.md)

**881/900 scheduled cases passed.** The previous full campaign passed 834. This time 706/725 flight attempts passed and all 175 ground faults prevented launch as intended. All 45 standard missions passed. Of the 725 attempts scheduled to fly, 721 reached confirmed landing and disarm. The tables retain every failure.

**Direct moving crossings remain unresolved.** In a separate [PX4 crossing challenge](CROSSING59.md), none of ten direct encounters verified passage at the original 1 m scanner uncertainty. The main campaign checks a stationary post, selected vertical obstacles and blocked routes. It cannot establish performance against a moving point.

## What changed

- [Obstacle recovery](SENSING59.md) can briefly favour the original survey course after a moving obstruction disrupts the view. Search waits for previous sightings to clear. Resuming following requires a fresh track. All proposed turns still need the existing clearance checks.
- [Close-range tracking](../app/INTEGRATED.md#flight-behaviour-in-59) favours the established turn direction when slowing down further is limited and the measured and requested directions agree. This leaves more space for a later tracking interruption.
- [Wind response](../app/WIND59.md) accounts for sustained airspeed lag beyond the target range and reduces acceleration when already closing. The configured distance, separation, speed, height and turn limits remain in force. Vision and YOLO are unchanged.

## Full PX4 campaign

| Group | Attempts | 5.5 passed | 5.9 passed | 5.9 landed and disarmed |
| --- | ---: | ---: | ---: | ---: |
| Standard flights | 45 | 45 | 45 | 45 |
| Changing weather | 100 | 92 | 93 | 100 |
| Landing surfaces | 100 | 94 | 99 | 100 |
| Camera geometry and delay | 100 | 94 | 99 | 100 |
| Sensor faults on ground | 75 | 72 | 75 | — |
| Power faults on ground | 50 | 50 | 50 | — |
| Link faults on ground | 50 | 50 | 50 | — |
| Airframe variation | 100 | 92 | 97 | 99 |
| Extended surveys | 30 | 26 | 28 | 29 |
| Combined conditions | 250 | 219 | 245 | 248 |
| Total | 900 | 834 | 881 | 721 |

The comparison uses the [completed 5.5 campaign](RESULTS55.md), the last time the whole matrix ran. 64 prior failures passed this time. 17 previous passes failed. Changes since 5.5 include telemetry handling and audit fixes. Scheduling, simulated noise and earlier development on some cases also affect these numbers.

## Obstacle avoidance and recovery

The 15 blocked-route searches ended with automatic Return and no further survey guidance. On the 691 passing flights that tracked the simulated bird, the closest measured horizontal clearance from the fixed post was 5.559 m. Each of these flights required a matching PX4 course request and evidence of the flown diversion.

The same flights resumed following after **1,052 scripted interruptions**. From the first ambiguous observation to resumed following, the mean was 0.873 s, the median 0.845 s, the 95th percentile 0.945 s and the longest 0.970 s. Only passing flights contribute times. A scripted interruption differs from losing the bird after a sharp turn. These tests cannot establish the identity of a real bird after a loss of view.

In the campaign, case 767 recovered twice in 0.830 and 0.835 s and landed. Five preliminary trials of that case passed. On the final controller **four of five** additional confirmations passed, compared with two of three on 5.8. In the failed confirmation the view recovered and was lost again. Separation could no longer be verified. These few repeats do not establish a reliable recovery rate.

In the [geometric exercises](SENSING59.md), late crossings ending in tracking went from 0/72 to 42/72. All 44 losses of view still occurred, and 42 recovered. The 28 late route refusals remained. At different speeds and times, 70/96 finished compared with 22/96. These exercises use a simplified turn response.

In the ten direct PX4 encounters, a return appeared about 0.1 s after the point was introduced. The first recorded rejection for projected motion coincided with the loss of all routes. Three earlier avoidance requests had corresponding PX4 course setpoints. In nine cases the projected clearance area covered every allowed turn at the last measured pose. The simulator stopped without a verified route or a verified Return. Final clearance is unknown. A separate, longer encounter with an idealized earlier sensor stream passed 4/10 compared with 1/10 without it. All passes were in one crossing direction. That stream exists only in the [experiment](early59.py).

## Distance and speed

Each flight contributes its mean absolute deviation from the requested 55 m, using simulator position truth during following. In a pair, both versions must pass with a range measurement. Negative deltas in the [case table](records59/results59.csv) mean less error in 5.9. Only expansion flights have comparable interval data. Time in band includes brief periods of following when the reported distance and uncertainty fit entirely inside 50–60 m.

| Reference → 5.9 | Passed | Distance pairs | Mean error | Time pairs | Follow time in band |
| --- | ---: | ---: | ---: | ---: | ---: |
| Last full campaign, 5.5 | 834 → 881 of 900 | 630 | 3.589 → 3.353 m | 600 | 64.94% → 68.18% |
| Difficult and separate flights, 5.8 | 49 → 49 of 50 | 48 | 8.315 → 8.184 m | 48 | 47.87% → 49.70% |

Among the 630 tracking pairs with 5.5, 392 had less error, 0 were unchanged and 238 had more error. Sustained airspeed shortfalls beyond the band accounted for 4,782.3 s in 24,568.2 s of following on 5.5 and 4,380.3 s in 24,533.7 s on 5.9. This includes the time spent more than 60 m away while measured speed trailed the request by at least 2 m/s for at least two seconds.

Across **all** 691 passing 5.9 tracking flights, mean error was 3.46 m. The worst flight averaged 26.56 m error in case 774. Closest sampled separation was 37.90 m in case 830. Of 661 tracking passes with interval data, 5 had no supported time in band. Passing the flight checks alone does not guarantee useful observations.

Across 354,660 calibrated airspeed samples from passing flights, recorded speed ranged from 9.195 to 14.675 m/s. The largest airspeed sample gap was 315 ms. The longest interval between active guidance requests was 145 ms. These measurements exclude failures.

### Different winds on 5.8 and 5.9

A study clip requires at least five uninterrupted seconds of usable tracking, with the whole reported uncertainty interval inside the band. Clip share uses all active survey time, counting gaps, diversions and search against it. Wind names describe the eastbound approach. Relative wind changes as the survey turns.

| Wind | Standard mean error (m) | Standard clip share | Additional mean error (m) | Additional clip share |
| --- | ---: | ---: | ---: | ---: |
| Calm | 0.875 → 0.910 | 88.73% → 88.50% | 2.108 → 1.998 | 44.61% → 47.21% |
| Headwind | 2.897 → 2.978 | 60.93% → 62.38% | 2.440 → 2.389 | 57.85% → 65.94% |
| Crosswind | 4.424 → 4.347 | 38.04% → 38.06% | 3.613 → 3.602 | 35.96% → 35.52% |
| Tailwind | 2.797 → 2.983 | 62.96% → 64.22% | 5.166 → 5.044 | 15.73% → 17.25% |
| Gusts | 3.541 → 3.329 | 47.39% → 47.77% | 3.017 → 3.001 | 43.91% → 45.52% |
| All five | 2.907 → 2.909 | 59.61% → 60.19% | 3.269 → 3.207 | 39.61% → 42.28% |

- **Standard flights.** Each of the 30 tracking or vertical avoidance runs compares with its corresponding 5.8 reference. The ten reference flights are each used three times. Mean error was almost unchanged. Gusts and crosswind improved, while calm, headwind and tailwind worsened. Mean peak height loss rose from 3.79 to 4.07 m.
- **Additional flights.** All 15 same-seed comparisons passed. Nine improved in mean error. Qualifying observation time rose from 415.39 to 443.31 s. Mean peak height loss fell from 2.41 to 1.81 m. Tailwind still gave the largest errors on these scenarios.

### Seeded weather on 5.5 and 5.9

The 350 weather and combined cases use seven simulated wind fields. They include aircraft and measurement variations. The seeded gusts differ from the standard gust profile. The two sets have separate entries in the [summary](records59/summary.json).

| Wind field | 5.9 passed | Shared tracking passes | Mean error (m) | Follow time in band |
| --- | ---: | ---: | ---: | ---: |
| Combined | 47/49 | 41 | 4.20 → 3.95 | 58.14% → 59.63% |
| Downdraft | 49/50 | 44 | 5.21 → 4.75 | 50.30% → 54.79% |
| Gust | 49/50 | 42 | 5.35 → 4.98 | 45.95% → 51.24% |
| Shear | 50/51 | 39 | 9.08 → 8.76 | 37.62% → 41.43% |
| Steady | 49/50 | 46 | 4.59 → 4.07 | 53.00% → 59.10% |
| Turbulence | 47/50 | 45 | 4.32 → 3.92 | 58.99% → 63.28% |
| Updraft | 47/50 | 43 | 3.93 → 3.65 | 58.34% → 60.44% |

### Other software checks

[4,500 software exercises](grid59/summary.json) gave 4,416 passes, including 878/900 reserved cases. The same 84 failed on 5.8. In the five groups where the measurements changed, mean errors on passing tracks increased slightly. The wind group went from 1.998 to 2.027 m. In a separate [speed loss experiment](../app/WIND59.md) a larger simulated loss also produced one additional minimum speed violation. The corrections did not improve every test.

## Failed checks and landing

**19 failures** include 15 with a confirmed landing and disarm. The remaining 4 ended before confirmation. The table uses the recorded failure reason. Missing or conflicting evidence can prevent a verdict on the actual manoeuvre.

| First recorded failure | Count | Landed | Case IDs |
| --- | ---: | ---: | --- |
| Insufficient measured leftward displacement before passing the post | 4 | 4 | 84, 339, 639, 833 |
| Invalid timestamp in PX4 local position data | 3 | 3 | 79, 122, 574 |
| Conflicting landing setpoints with the same timestamp | 3 | 3 | 96, 102, 559 |
| Contact or stop outside 10 m | 2 | 2 | 75, 104 |
| Could not verify bird separation after losing sight | 2 | 0 | 543, 827 |
| Aircraft pose outside scan and camera alignment deadline | 2 | 0 | 647, 796 |
| No timely matching observation of the post | 1 | 1 | 218 |
| Missing or interrupted PX4 air data at arming | 1 | 1 | 790 |
| Conflicting servo sample times in the energy replay | 1 | 1 | 812 |

The five failed post checks reached the clearance check and passed it before failing a later requirement. In four, the aircraft had a matching course change but the measured leftward displacement fell short. In case 218 the audit could not match the post to a return within 0.35 s. These results come from the [order of checks](lateral_exercise.py). The compact records cannot show why the response fell short.

On passing flight attempts, mean error at first contact was 2.11 m and mean stopping error was 4.43 m. Mean slide length was 5.68 m. Regression checks use contact within 10 m. Expansion checks require both contact and stop within 10 m. All 45 regression flights also stopped within 10 m.

## Evidence and limits

The [frozen controller](https://github.com/hyvvs/RaptorBench/commit/fee5d7d27123dddd441f32f05f24f10f670ef7f9) ran on a generic PX4 v1.17.0 SIH airplane with a native simulator adapter. The camera, bird, obstacle and weather inputs were synthetic. The test did not cover the physical V-tail, real Livox returns, YOLO accuracy or installed ROS 2 link. The 55 m goal, 12 m lower guard and wind magnitudes are test inputs. The researcher still sets the distances.

All 900 scheduled records have distinct PX4 log digests. The [extra study](extra59.json) rechecks the 45 standard runs and adds 15 wind runs, ten case 767 repeats including five preliminary trials, and 40 direct crossing trials. The [advance warning study](warning_review59.json) adds 20 more trials. The dashboard checks 985 distinct log digests across these sets. No repeat replaced a failure. The archive contains compact evidence and hashes. The 855 expansion trials used compact logging, which removes raw logs and per-command streams after scoring.

Follow the [reproduction guide](CAMPAIGN59.md) to repeat the campaign. To check the saved data locally from this checkout, run the following from the repository root with the [simulator Python dependencies](TEST_PLAN.md).

```bash
python3 sitl/campaign59.py --check-source
python3 sitl/extra59.py --check-source
python3 sitl/warning_review59.py
python3 sitl/sensing59.py --check-source
python3 sitl/grid59.py
python3 sitl/brief59.py --check
python3 -m unittest discover -s sitl -p 'test_*59.py'
```

Open [Flight_study59.html](Flight_study59.html) locally to review the tables and failure details. See the [next development priorities](../ROADMAP.md).
