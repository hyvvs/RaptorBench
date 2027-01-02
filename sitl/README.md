# Fixed-wing PX4 software-in-the-loop test

This harness runs a local build of **PX4-Autopilot v1.17.0** with the SIH airplane dynamics (airframe 10041). It checks the hand-launch workflow using a simulated external force, synthetic point obstacles and a synthetic moving bird. An additional search-only scenario tests early recovery. All coordinates, geometry, settings, dynamics, clearances and sensor evidence in this folder are test fixtures. They have no application to a field aircraft.

## Flight study in 6.2

**[Results](RESULTS62.md)** · [Flight replay](Flight_study62.html) · [All 900 cases](records62/results62.csv) · [Moving obstacles](CROSSING62.md) · [Reproduction](CAMPAIGN62.md)

**29/30 direct crossings verified, up from 28/30.** Both previously failed slots passed. The tailwind score rose from 5/6 to 6/6. Headwinds stayed at 5/6. In a different repeat, guidance stopped when the controller could no longer confirm bird separation after visual loss. Open the flight replay locally to see the PX4 paths, including the interrupted encounter.

**894/900 scheduled cases passed, compared with 888/900 in 6.1.** Of the 12 previous failures, 11 passed. Five previously passing cases failed. The campaign includes 719/725 flight passes and 175/175 ground passes. The only repeat failure, case 809, stopped after losing visual contact. The moving crossings are separate.

A generic PX4 fixed-wing simulator used synthetic Livox Mid-360L and camera measurements. The [speed check](CROSSING62.md#what-the-simulation-measures) found 23 deviations in 1,407 overlapping windows. No scored crossing used the shorter continuing-turn response allowance. In [supplementary tests](FOLLOWUP62.md), a [longer turn preference](rollout62.patch) verified 30/30 fresh crossings. The full 900-case run used the default controller. Aircraft and scanner performance remain unverified on hardware.

## Flight study in 6.1

**[Results](RESULTS61.md)** · [Flight replay](Flight_study61.html) · [All 900 cases](records61/results61.csv) · [Moving obstacles](CROSSING61.md) · [Reproduction](CAMPAIGN61.md)

**28/30 direct crossings verified, up from 18/30.** Tailwind crossings improved from 1/6 to 5/6. A tailwind route refusal and a headwind visual-loss stop remain. Open the flight replay locally to see the recorded PX4 paths, including where both attempts stopped.

**888/900 scheduled cases passed, down from 890/900.** Of the ten previous failures, nine passed. Case 738 cleared the fixed post but later lost visual contact. 11 previously passing cases failed. The campaign includes 715/725 flight passes and 173/175 ground passes. The moving crossings are separate.

The generic fixed-wing simulator used synthetic Livox and camera data. The [arrival-time check](CROSSING61.md#testing-the-speed-assumption) found 18 speed-model deviations in 1,358 overlapping windows. Aircraft and scanner performance remain unverified on hardware.

## Flight study in 6.0

**[Results](RESULTS60.md)** · [Flight replay](Flight_study60.html) · [All 900 cases](records60/results60.csv) · [Moving obstacles](CROSSING60.md) · [Reproduction](CAMPAIGN60.md)

**890/900 scheduled PX4 cases passed.** The simulator recorded 715 passing flights out of 725 attempts and all 175 ground checks passed. All 19 previous failures passed this time. Ten other cases failed. The [5.9 campaign](RESULTS59.md) passed 881/900.

**18/30 direct crossings verified.** In three fresh sets of ten, the same controller passed 7, 7 and 4 attempts. The eight route refusals and four unresolved bird separation checks remain open. The 900-case campaign uses a stationary post for lateral avoidance. These moving crossings are separate.

The flight replay opens locally. Choose a crossing and move the time slider to inspect the measured PX4 path. These tests use a generic simulator with synthetic inputs. The proposed airframe and physical Livox have not been tested.

## Flight study in 5.9

**[Results](RESULTS59.md)** · [Flight dashboard](Flight_study59.html) · [Case table](records59/results59.csv) · [Reproduction](CAMPAIGN59.md) · [Moving obstacles](CROSSING59.md)

The full campaign passed 881/900 checks. These include 706/725 flights and 175/175 withheld launches. In 85 additional PX4 attempts we checked wind response, tracking recovery, direct crossings and earlier warning. None of ten direct crossing trials at the original uncertainty produced a verified pass. Open the dashboard locally for matched wind comparisons and individual failures. Use `python3 sitl/campaign59.py` and `python3 sitl/brief59.py --check` for the archived results. Run the 5.9 source check only in the [5.9 checkout](https://github.com/hyvvs/RaptorBench/commit/0040a06cad2cf05f141f7375dbe1bd351acddf7e).

## Flight study in 5.8

**[Results and reproduction](RESULTS58.md)** · [Flight dashboard](Flight_study58.html) · [Attempt records](qualification58.json) · [Telemetry](DEADLINE58.md) · [Combined sensor tests](SENSING58.md) · [Aircraft lift](LIFT59.md)

The main set passed 79 of 80 flights. The full archive counts 118 flight attempts including comparisons and repeats, plus five ground checks. Download the HTML and open it locally to compare observation time and distance by wind. From the repository root, run `python3 sitl/qualification58.py` and `python3 sitl/brief58.py --check`. Use `--check-source` only in the [5.8 checkout](https://github.com/hyvvs/RaptorBench/commit/d9674f6a53d1fc362f1e940c831c0c6bd1a14353).

## Flight study in 5.7

**[Results and reproduction](RESULTS57.md)** · [Flight dashboard](Flight_study57.html) · [Attempt records](qualification57.json) · [Throttle analysis](THRUST57.md) · [Aircraft estimates](AIRFRAME59.md)

The final 5.7 B test passed 63 of 65 flight scenarios and five separate ground checks. The larger archive keeps all 162 flight attempts across revisions and repeats plus the five ground checks. Run `python3 sitl/qualification57.py` to validate the comparison (add `--check-source` only in the [5.7 checkout](https://github.com/hyvvs/RaptorBench/commit/34f3903b138fe2d8b01645b49c6a7ecc7c10a9ec)) and `python3 sitl/brief57.py --check` to verify the dashboard. Download the HTML and open it locally to inspect individual cases. The [4,500 component and geometric exercises](GRID57.md) are separate.

## Focused tests in 5.6

**[PX4 flight comparison](RESULTS56.md)** · [Per-attempt evidence](comparison56.json) · [Telemetry review](TELEMETRY56.md) · [Scanner tests](LIDAR56.md) · [Distance controller](../app/DISTANCE56.md)

Run `python3 sitl/review56.py` to verify the historical comparison. Only use its `--check-source` option in the [5.6 checkout](https://github.com/hyvvs/RaptorBench/commit/7670b5e657a917be41271965f105b6be671d51a0).

## Flight tests in 5.5

**[Full results](RESULTS55.md)** · [900-case map](overview55.svg) · [Study time](coverage55.svg) · [Camera results](Camera55.md) · [Landing analysis](Landing55.md) · [Test instructions](CAMPAIGN55.md)

The completed campaign produced 662 flight passes from 725 attempts and 172 verified ground responses from 175 challenges. The [case table](results55.csv) retains all 66 failures, including the 47 flights that landed and disarmed but failed another check. Download [Flight_study55.html](Flight_study55.html) and open it locally to explore the results by ID, outcome, group or measurement. Run `python3 sitl/verify55.py` from the repository root to verify the published reports.

### Replacement campaign regression

[45-case matrix](wind55repeat.svg) · [Flight audit](wind55repeat.json) · [Airspeed audit](speed55repeat.json)

All 45 missions in the replacement run passed, landed and disarmed, including all nine headwind cases. The logged surveys contained 42,622 calibrated speed samples between 9.394 and 14.378 m/s. All 90 planned tracking interruptions had confirmed recovery. The 30 following missions averaged 3.166 m absolute distance error at the 55 m goal. Mean contact and stop errors were 1.754 and 7.061 m, respectively. Worst stop error was 9.254 m.

The original and replacement runs used the same PX4 source revision and settings. The rebuilt binary has a different hash, and scheduling and sensor noise vary between runs. Keep both results when interpreting repeatability. Only the replacement run contributes to the complete 900-case study.

### First 5.5 regression comparison

[45-case matrix](wind55.svg) · [Flight audit](wind55.json) · [Airspeed audit](speed55.json) · [Independent Livox replays](lidar55.jsonl)

The first 45 cases produced **38 passes and 39 confirmed landings**. This compares with 44 passes in 5.4. The new build requested 4× pacing under concurrent load. The earlier series requested 1.25×. Ground-state transitions and telemetry timing can vary with CPU load, so a change in score cannot be assigned solely to the planner.

| Check | 5.5 measurement | Scope |
| --- | ---: | --- |
| Minimum logged calibrated airspeed | 9.365 m/s | 36,486 readings from the 38 successful surveys |
| Mean of flight-level absolute distance errors | 3.023 m | The 26 passing flights with synthetic sightings |
| Mean contact / final stop error | 1.906 / 6.923 m | 38 passing flights |
| Largest contact / final stop error | 3.546 / 9.512 m | 38 passing flights |
| Mean slide | 8.002 m | 39 available landing measurements |

Case 7 landed after clearing the test post, but its lateral displacement fell short of the 0.25 m proof threshold. Cases 22, 39 and 40 stopped at the takeoff mode check. Case 30 exceeded the telemetry settling deadline and case 33 lacked a fresh position. In case 34, the planner could not verify a route and an unresolved observation blocked Return. The earlier study did not repeat under identical conditions. The lower distance error on the passing subset cannot establish a general tracking improvement.

## Flight tests in 5.4

[Flight controller test plan](TEST_PLAN.md) · [Reproduce the campaign](#repeat-the-wind-campaign) · [PX4 build](../px4/README.md#build-the-landing-comparison) · [Hardware checks](../FIELD_VALIDATION.md)

**44 of 45 missions passed.** The [full report](wind54.json) records every scheduled attempt, including case 40, which stopped before arming. Every flight that launched landed and disarmed. All 44 contacts were within the additional 10 m goal. Three [separate repeats](tail54.json) passed after the [startup change](#startup-follow-up). The full grid predates that final change. The campaign and speed audit both return a nonzero exit code for the incomplete original grid.

The campaign ran each combination of three missions and five wind profiles three times. Each process started independently. PX4 v1.17.0 ran the estimator, flight control, Return and landing. A simulator-only uORB adapter carried steering requests. The synthetic release, bird positions and lidar points bypass the real launch mechanism, camera inference and scanner hardware. These are experiments on SIH airplane 10041, a generic aircraft on a level plane. The mild horizontal winds taper to zero below 2 m. The runs do not establish flight limits for the proposed V-tail aircraft.

![Results for all three attempts in each wind and mission, with landing measurements](wind54.svg)

### Flight measurements

There were 45 distinct PX4 logs with the same executable SHA-256, `38349173eabecf2bf844b62265772d753e99416a26b3aca40fbba93c3578afde`. The 44 completed flights totalled 10,299.475 simulated seconds from start through disarm. Rechecking the raw logs with the additional frame and scan age checks preserved every original score and measurement.

| Wind relative to final | Full passes | Lowest logged survey airspeed | Mean absolute distance error in FOLLOW |
| --- | ---: | ---: | ---: |
| Calm | 9/9 | 10.77 m/s | 0.92 m |
| Headwind | 9/9 | 9.13 m/s | 3.75 m |
| Crosswind | 9/9 | 9.99 m/s | 5.33 m |
| Tailwind | 8/9 | 10.12 m/s | 3.21 m |
| Varying | 9/9 | 9.43 m/s | 3.52 m |

**Speed.** The [independent airspeed audit](speed54.json) found 41,426 logged calibrated airspeed samples from survey confirmation to Return request, all within 9.1–20 m/s. Case 35 reached **9.12839 m/s** during the headwind vertical exercise, just 0.02839 m/s above the lower limit. The lowest airspeed in the poses used at steering requests was 9.337 m/s. Inspecting only command records would miss the deeper dip. The reserve limited 1,257 requests in 21 flights. These results leave little margin in the tested headwind and cannot establish speed between samples.

**Tracking.** The 29 missions with synthetic sightings verified 87 of 87 reacquisitions. Eight included obstacle avoidance throughout acquisition. The longest interval from the first new frame to a verified motion fit was 0.430 s, and to FOLLOW was 0.640 s. Those durations exclude the blackout. The course preference changed on 1,033 requests across 17 flights. Across 30,724 FOLLOW samples, simulated separation ranged from 47.13 to 66.55 m for a 55 m goal. The sample-weighted mean absolute error was 3.35 m. Crosswind was the least accurate profile. Search-only returns have no bird range score.

**Avoidance.** All 29 tracking flights demonstrated a lateral diversion. The closest recorded horizontal distance from the test post was 6.19 m against the fixture's 4 m padded radius. All 15 vertical flights demonstrated both climb and descent. All 15 blocked-route flights returned early. No flight in this grid needed the new close-column calculation. [Dedicated tests](../app/test_vertical_guidance.py) exercise the overlap, retained history, uncertainty and veto cases. The campaign cannot establish performance in an arbitrary obstacle field.

**Timing.** Across 40,288 active requests, the longest command interval was 120 ms against a 250 ms deadline. Maximum pose age was 125 ms, camera age 15 ms, sweep midpoint age 64 ms and pose-to-sweep skew 66 ms. The 50 ms pose wait did not activate in this grid. [Application tests](../app/test_integrated_session.py) exercise delayed poses and timeouts. Separately, the PX4 airspeed stream had two gaps over 150 ms, 180 ms in case 8 and 165 ms in case 11. Both were within the existing 350 ms limit for that stream. Peak logged home-height error was 0.642 m. Two level searches needed the additional altitude-response evidence during Return.

### First contact, slide and stop

| Metric | 5.3 wind grid, 12 landings | 5.4 full grid, 44 landings | 5.4 worst |
| --- | ---: | ---: | ---: |
| First contact from aim point | 1.16 m | 1.74 m | 5.05 m |
| Travel after contact | 9.05 m | 7.92 m | 8.91 m |
| Stopped position from aim point | 8.76 m | 6.87 m | 8.46 m |
| Downward speed at 10 cm | 0.77 m/s | 0.72 m/s | 0.84 m/s |

The first two columns are means over every measured landing in each grid, including earlier landings with unrelated failed checks. The plane slid less and stopped closer, but touched down farther from the original point on average. Slide measures horizontal path length after first contact. The two aim-point errors are straight-line distances.

The [matched comparison](slide54.json) gives equal weight to each of 12 mission and wind combinations with landings in both grids. Mean slide fell from 9.045 m to 7.932 m, **1.113 m shorter (12.3%)**. An independent interpolation through the local ground plane measured 9.259 m and 8.136 m. Both measures improved in all 12 matched combinations on average. [The comparison script](slide_comparison.py) verifies the original logs by digest and checks the local path against integrated velocity. SIH's simplified contact response does not model real belly friction or airframe loads. Several settings changed between versions, so the comparison cannot isolate the effect of flare pitch alone.

### Changes tested

- **Headwind speed control.** The previous airspeed reserve followed short drops in the measurement downwards. The [new reference](../app/local_guidance.py) limits the next reduction relative to the previous request. In this fixture the normal threshold is 10.15 m/s, 1.05 m/s above the unchanged 9.1 m/s minimum. The controller can give back at most a quarter of that margin with a continuous close track and spare measured speed. It also smooths the bird height request independently of obstacle clearance. A minimum on requests cannot guarantee a minimum on actual speed.
- **Tracking recovery.** When a trusted track is visible, the controller can compensate for up to 8° of the difference between aircraft heading and ground course before checking any path. It stops steering from the bird during visual loss. The [independent audit](validate.py) now verifies a new track generation, matching encounter, increasing frame timestamps, no motion estimate during the interruption and a fresh motion fit before FOLLOW. It requires at least four new observations over at least 0.35 s. This corrects a separate test error where a verified AVOID maneuver hid the ACQUIRE label. The old reports keep their original scores.
- **Telemetry.** [The survey loop](../app/integrated_session.py) can retain the original camera frame and scanner sweep for up to 50 ms while waiting for aircraft data. It defers a second sweep in the same planning interval. [Command review](../app/runway_link.py) rechecks new packets before sending. A command already written is never retried. The C++ socket bridge samples its clock again after receipt. The simulator uses a separate uORB adapter. The live socket tests cover timing and packet handling independently.
- **Altitude.** The [SIH home filter](home_filter.hpp) pairs GPS and pressure samples and removes common vertical movement before smoothing. It preserves the 3 m home-height check. The [altitude response audit](glide_feedback.py) now handles an almost level blocked-route search. When there is too little change to measure the gain, it checks the level residuals and requires an independent changing interval during confirmed Return before LAND. Descent still needs its own gain evidence.
- **Clearance.** The [3D obstacle map](../app/AVOIDANCE.md#close-contacts-in-the-3d-map) retains all observed horizontal extents within each height column to resolve false overlaps from rounding. It preserves the largest timing and measurement allowances, prohibits acceleration during the check and keeps the full map for Return.
- **PX4 process stability.** A [bounds check](../px4/airspeed-sector.patch) handles a course angle that rounds up to a full turn. The [native regression](test_airspeed_sector.py) reproduces the old invalid index and checks the boundary, 200,001 angles and invalid inputs. A PX4 assertion in the third campaign was consistent with this defect. The exact triggering sample was absent from the log.
- **Belly landing.** The simulator starts the flare with a 0.6 m minimum height and 4° minimum pitch, previously 0.5 m and 2.5°. Flare time stays at 0.3 s and the speed weight stays at 0.4. The aim point, 35 m touchdown radius, 10 m precision goal and 65 m slide limit are unchanged. The application does not write these simulator parameters to a flight board.

### Development record

Each row represents a different trial series. The cases below include failed and unscored attempts. Software, settings and host load changed between series, so a pooled success rate would be misleading. A mission pass requires both the flight and its evidence checks. Interrupted runs have no presumed landing.

| Series | Attempts | Landed and disarmed | Passed | Result or change for the next test |
| --- | ---: | ---: | ---: | --- |
| [Speed and flare experiments](development54.json) | 8 | 6 | Unscored | The first two headwind attempts lost a viable path near a visual interruption. Compared lower speed reserves and flare settings. |
| [Initial trials](initial54.json) | 9 | 8 | 8 | Paused new launches after a pose and frame timing mismatch. |
| [First full campaign](stress54.json) | 45 | 40 | 40 | At 2.25× requested pace, two home altitude mismatches, one pose alignment error, one planning interval error and a loss of separation evidence in headwind. |
| [Headwind checks](confirmation54.json) | 2 | 2 | 2 | Repeated tracking and vertical avoidance with revised timing, home filter and speed reserve. |
| [Second full campaign](revision54.json) | 45 | 44 | 37 | One crosswind loss during avoidance. Seven other flights landed but had gaps in the PX4 log. Increased the logger buffer from 800 to 4,096 KiB. |
| [Crosswind checks](cross54.json) | 3 | 3 | 3 | Three vertical missions with the new course preference. |
| [Third full campaign](prerelease54.json) | 45 | 43 | 43 | Tailwind case 11 stopped near a post. Crosswind case 37 ended on a PX4 assertion on approach. |

The [fourth full campaign](wind54.json) added the map and PX4 corrections and passed 44 of 45. The [three tailwind repeats](tail54.json) that followed added the preflight wait. That brings the record to 205 development and mission attempts across all series, separate from the ground tests.

The second, third and final full campaigns each used seven isolated instances at 1.25× requested pace. Elapsed host time varies with the available CPU. The repository includes summary files and log digests. Retain the original ULogs and app events for independent replay.

### Startup follow-up

Case 40 stopped **before arming**. Its last logged vehicle status was disarmed in position mode with preflight checks pending. A later PX4 console message showed readiness. The internal ground indication and MAVLink status travel independently. The final offending heartbeat was not recorded. The [startup check](startup_health.py) now waits only when the simulator reports GROUND and the disarmed heartbeat is still initializing. It requires the same mode, a new STANDBY heartbeat within five seconds and the original overall deadline. An armed, stale, unexpected or missing state still prevents review. No launch request is repeated.

In [three separate ground probes](standby54.json), a [test injection](standby_probe.py) placed UNINIT in one cached heartbeat before review without changing the original PX4 stream or timestamp. The ground validator rejected that message in all three tests. Review then proceeded after a genuine STANDBY heartbeat 185, 425 and 190 ms later respectively. The ULogs confirmed that all three aircraft stayed disarmed. The probes reproduce a plausible timing sequence. They do not prove the missing packet's contents.

All [three independent repeat missions](tail54.json) for the interrupted tailwind tracking case landed, disarmed and passed all checks. The aircraft reacquired the synthetic bird after nine interruptions. [All 3,591 logged airspeed samples](tail_speed54.json) were in range. The ground state and heartbeat already agreed at review in each repeat. These are new attempts after the startup correction, separate from the 45-case score.

### Sensor dropouts and software checks

Each of three separate ground series stopped the pressure, GPS, magnetometer and validated airspeed streams in turn after arming. All four tests in the [first series](dropouts54.json), [second series](release54.json) and [final build](verified_dropouts54.json) withheld the simulated throw and confirmed automatic preflight disarm. The final four remained armed for 13.010–13.020 seconds. The GPS loss also raised a failsafe. These checks cover release before flight. They do not establish recovery from an in-flight sensor failure.

The 5.4 software checks included 854 Python application tests, 140 simulation and audit tests with the PX4 source checks enabled, two socket integration tests, the standalone C++ guidance test and 216 JavaScript trials over 41,939 frames. See the [test plan](TEST_PLAN.md) for the commands. A ROS 2 installation and physical sensor feeds were outside this test.

## Wind and sensor tests in 5.3

**Status is experimental.** The new [flight controller test plan](TEST_PLAN.md) links the software checks, wind campaign, sensor faults and remaining equipment tests. PX4 runs its estimator, fixed-wing control, mode changes, Return and landing in a local process. SIH supplies the simulated airplane. A private uORB adapter substitutes for the field bridge. A synthetic force represents a throw. Simulated bird positions and points stand in for camera and scanner observations.

### All 5.3 attempts

The five series below cover different software and settings. The counts include early experiments, stopped flights, failed checks and repeats. They do not estimate the success probability of one configuration. The four sensor-loss tests were separate ground exercises.

| Series | Attempts | Armed | Landed and disarmed | Full passes | Mean first-contact error (m) | Mean down at 10 cm (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [Development](development53.json) | 9 | 8 | 5 | 5 | 0.830 | 0.744 |
| [First wind grid](wind53.json) | 15 | 15 | 12 | 9 | 1.161 | 0.773 |
| [Two-interval reserve](repeats53.json) | 17 | 14 | 11 | 8 | 1.402 | 0.730 |
| [Four-interval reserve](candidate53.json) | 10 | 8 | 5 | 4 | 0.892 | 0.736 |
| [Final default checks](confirmation53.json) | 2 | 2 | 2 | 2 | 1.028 | 0.746 |

Across **53 attempts**, 47 showed armed telemetry, **35 landed and disarmed**, and **28 passed every mission check**. Full passes accounted for 108.5 simulated minutes from start to disarm. The landing columns include all independently measurable contacts, including flights that failed another check. Worst first-contact error was 2.53 m. Worst stop error was 10.31 m. The greatest measured descent speed at 10 cm was 0.958 m/s.

Of the full passes, 21 demonstrated the flown lateral diversion, 10 of those also cleared both height challenges, and 7 verified early Return after loss of forward coverage. The closest recorded horizontal separation from the test post across these passes was 7.02 m. These results cover a fixed synthetic post and the programmed geometry only.

### First wind grid

The [15 attempts](wind53.json) pair each mission with each wind once. The tracking and vertical missions request 120 seconds of survey and each include three visual interruptions. The blocked-route mission removes forward coverage after 45 seconds of search and checks for early Return. The program monitors the flight through landing and disarm. The original aim point, approach corridor, 35 m touchdown radius, 65 m slide limit and extra 10 m first-contact goal are unchanged.

| Relative to final | Tracking | Vertical | Blocked route |
| --- | --- | --- | --- |
| Calm | Pass 23 | Pass 31 | Pass 32 |
| Headwind | Pass 33 | Flight limit 34 | Pass 24 |
| Crosswind | Pass 35 | Pass 21 | Gain unverified 27 |
| Tailwind | Pending data 25 | Acquisition check 36 | Gain unverified 37 |
| Varying wind | Flight limit 38 | Pass 26 | Pass 39 |

All 15 armed. **12 landed and disarmed, 9 passed every check.** Mission passes totalled 34.9 simulated minutes. All 12 measured touchdowns were within 10 m. The stricter mission checks remain independent of the landing statistics.

![First contact and descent speed for all landings in the first wind grid](wind53.svg)

| Comparison | Landings | Mean error | Median error | Worst error | Mean down at 10 cm | Worst down | Mean stop error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [5.2 calm](landings52.json) | 12 | 2.319 m | 1.767 m | 5.939 m | 0.86 m/s | 1.09 m/s | 7.845 m |
| 5.3 initial calm subset | 3 | 1.157 m | 1.013 m | 1.835 m | 0.744 m/s | 0.758 m/s | 8.944 m |
| 5.3 initial grid, all measured | 12 | 1.161 m | 1.190 m | 1.835 m | 0.773 m/s | 0.958 m/s | 8.763 m |
| 5.3 initial grid, complete passes only | 9 | 1.230 m | 1.180 m | 1.835 m | 0.782 m/s | 0.958 m/s | 8.783 m |

The average descent speed and touchdown error fell in this sample. Average stopping distance from the aim point rose. SIH models a simplified slide. The simulated aircraft can settle below the nominal ground plane. The log records this for each trial. The runs measure airborne vertical velocity at 10 cm because contact can immediately zero it. There is no verified impact load or structural acceptance limit.

**Failures retained in the grid**

- Trial 25 stopped with queued or partial telemetry. Trials 34 and 38 stopped on a combined airspeed, ground speed or climb check. Their minimum airspeeds at accepted survey requests were 9.27 and 9.22 m/s, close to the 9.1 m/s limit. Independent PX4 airspeed samples around their final requests reached **8.952 and 9.006 m/s**. The ground and vertical speeds remained within the profile in those windows. The final logged telemetry samples need not match the precise packet that triggered the stop. The simulator was stopped without a confirmed landing in these cases.
- Trials 27 and 37 landed but had too little varying altitude reference during search to estimate the TECS height-rate gain. The check still requires ten observations with sufficient change. An accurate touchdown cannot prove that gain.
- Trial 36 showed AVOID for all five samples after the last interruption and before FOLLOW. Six fresh observations through the first FOLLOW spanned 0.525 s. It failed the existing requirement for an explicit ACQUIRE command. A separate [per-gap check](campaign.py) now checks the new track generation, encounter, sample timing and continuity after every loss. It preserves the original failure.

### Repeats and unresolved limits

The [17 follow-up attempts](repeats53.json) include all 15 combinations and two additional headwind attempts. They tested a floor on further reductions in requested airspeed during tracking. The floor is limited to the lower of measured and previously requested speed. Two response intervals in this simulation allow a reserve of up to 1.05 m/s. The change is applied before rate and path checks.

- **Eight full passes and 11 measured landings.** Mean vertical speed was 0.730 m/s at 10 cm across all 11 landings. Mean touchdown error was 1.402 m and the worst was 2.526 m. Mean stop error was 9.006 m.
- Trials 41, 42 and 51 stopped before arming on the state or pending telemetry check. Trial 56 stopped during survey on queued or incomplete data. Trials 47 and 49 stopped with low airspeed. Trial 46 did not provide enough altitude change. Trials 40 and 52 failed the explicit acquisition check after the last interruption.
- When the post was introduced, the controller still had to choose a route from its own sensor inputs. The repeated test never forces an AVOID state or assigns a path.

A [further comparison](candidate53.json) tested four response intervals, up to 2.10 m/s. The SIH participant stopped granting another simulator timestep when draining an existing receive buffer. The application still checks queued data and rejects an unverified transition. Trials 57 and 61 stopped before launch. The headwind flight-limit stops persisted in trials 62 and 63 and with speed weighting restored to 1.0 in trial 64. Traces near the last request reached 9.070, 8.769 and 8.918 m/s respectively. These samples help diagnose the problem but do not identify a safe airspeed for the proposed aircraft.

Trial 58 passed the gust tracking exercise. Trial 59 landed without enough height change to confirm the gain. Trial 60 completed the full tailwind vertical exercise, including both height changes, and trials 65 and 66 passed crosswind vertical and calm tracking respectively. These four passes do not resolve the failures in other profiles.

**5.3 decision.** Neither margin resolved the headwind problem. Both remain optional SIH comparisons using `--slowdown-intervals 2` or `--slowdown-intervals 4`. In 5.3 the app and default simulator used zero to preserve the original speed law. In 5.4 zero selects the new feedback controller. The [telemetry guard](../app/flight_input.py) now names the failing quantity, the measurement and the approved bound. No numerical flight limits were relaxed. The guarded stops ended simulated missions without confirmed recovery. Separate low-speed, control-transfer and recovery tests remain necessary.

### How the tests changed

**Obstacle response.** The earlier [5.2 flight 4](landing52_34.json) saw the post but did not demonstrate an active diversion. That alone did not demonstrate a collision. The new [test post](lateral_exercise.py) appears 39 m ahead and 6 m right of the incoming ground track, instead of 36 m ahead and 10 m right. It stays fixed in the world. The test requires the corresponding echo, rejection of the preferred route, a leftward PX4 course request before the pass, measured leftward displacement of more than 0.25 m, clearance above the 4 m padded radius and resumed tracking. Even a straight path can clear this point, so clearance alone fails. The change improves coverage of the existing planner. No clearance limit was reduced.

In the six tracking and vertical flights that passed the first grid, the closest approach to the post was **7.05–8.77 m**. The three vertical flights also showed both CLIMB and DESCEND. The [vertical audit](vertical_report.py) checks the flown route. These tests use discrete synthetic obstructions and permit combined horizontal and vertical avoidance. Live scanner coverage, moving obstacles, wires and the aircraft's actual response remain unverified. During the 18 reacquisitions in those six runs, the application recovered tracking. The per-flight mean absolute separation error during FOLLOW ranged from 1.34 to 5.27 m for a 55 m goal. A mission pass does not imply a particular tracking accuracy.

**Sensor startup.** The prior two interruptions involved streams freezing around arming. Earlier logging alone did not solve this in development trial 11. The [native regression](test_stable_timer.py) forces a specific POSIX timer interleaving using the pinned PX4 code. It recorded 0 of 40 simulated callbacks with the original rescheduling and 40 of 40 after [keeping the worker period stable](stable_timer.py). Calibration still stops while armed. This reproduces a possible mechanism. It does not establish the precise cause of both historical incidents.

The harness now verifies a growing boot log and repeated fresh health reports before countdown. The simulated person checks current sensor, RC and vehicle status immediately before the single release. [The independent audit](startup_health.py) checks barometer, magnetometer, GPS, validated airspeed and RC from two seconds before arm through five seconds after. The maximum startup publication gap across those streams was 225 ms in the nine first-grid passes.

**Injected faults.** Four additional PX4 processes had a single feed stopped after arming. The simulated release was withheld once, motion remained negligible and each PX4 log and independent heartbeat confirmed automatic preflight disarm after about 13 seconds. The [GPS case](gps_loss53.json) also triggered a failsafe. See [pressure](baro_loss53.json), [magnetometer](mag_loss53.json) and [validated airspeed](airspeed_loss53.json). The airspeed test stops the selector while the simulated pitot continues to operate. These are ground tests. A simulator can withhold the throw. It cannot stop a physical launch.

**Descent and energy.** The simulated comparison uses `FW_LND_FL_TIME=0.3` s with a 0.5 m minimum flare height and a 0.25 m/s requested sink. Changing the blend timing lets PX4 start reducing sink before contact in this fixture. The measured descent speed differs from the requested sink. During [development](development53.json) the original speed weighting of 1.0 coincided with large altitude losses in crosswind tracking. Both crosswind trials 15 and 18 stopped after visual loss. The wind grid uses 0.4 to give altitude more priority. Trials 21 and 22 completed the crosswind vertical exercise with this change. The effect on airspeed needs separate review. Multiple settings and conditions changed, so the comparison cannot isolate one cause. The default field configuration is unchanged.

**Wind.** The [wind model](sih_wind.hpp) changes the relative airflow for the fixed-wing aerodynamics and simulated pitot. It does not add a position offset. The independent [wind audit](wind_report.py) reconstructs airspeed from SIH velocity and the specified flow during survey and final. The root mean square disagreement was 0.196–0.211 m/s across both segments of the first nine full passes, including sensor noise. Only the simulator and audit know the wind profile.

| Profile | Horizontal flow above 2 m |
| --- | --- |
| calm | Zero |
| head | West at 1.5 m/s |
| cross | North at 1.5 m/s |
| tail | East at 1 m/s |
| gust | North at 0.2–1.8 m/s and west at 0–1 m/s, varying smoothly with simulation time |

Directions refer to the eastbound final. SIH has no static friction at rest. Each wind tapers smoothly to zero over the lowest two metres. These are mild test disturbances. The model omits persistent surface wind, realistic turbulence, downdrafts, slopes, vegetation and the proposed airframe's measured dynamics.

### Repeat the wind campaign

Build the [patched PX4 v1.17.0 simulator](../px4/README.md#build-the-landing-comparison) using the current preparation script. Set `PX4_SIM` to the prepared source tree and use the repository root as the working directory. Choose a new output directory for each series. Keep the raw logs locally. The repository publishes summaries with ULog digests.

```bash
build="$PX4_SIM/build/px4_sitl_default"
python3 sitl/campaign.py runs54 --build "$build" --repeat 3 --jobs 7 --instance 30 --sim-speed 1.25
python3 sitl/campaign.py runs54 --recheck
python3 sitl/wind_matrix.py runs54/report.json > runs54/wind.svg
python3 sitl/speed_audit.py runs54 > runs54/airspeed.json
```

The example schedules **45 attempts**, three fresh PX4 processes for each combination. The default is one worker. This example uses seven isolated instances. Each instance runs one mission at a time. Use `--winds cross gust --modes vertical` for a smaller selection. The campaign exits unsuccessfully if any case is incomplete, fails an audit or misses the 10 m precision goal. Use the report even when the command fails. The directory must exist for a recheck. Supply a new directory only for another flight series. A recheck reads the original logs and starts no aircraft process. The matrix needs the complete 45-case manifest. A failed or missing attempt is shown separately. The [test plan](TEST_PLAN.md) covers fault injection and remaining hardware work.

Allow about 2.4 GB of working space per 45-flight series on this configuration. Archive the original files first. A recheck compares the manifest and previous ULog digests if a report exists, then regenerates each trial result and the report in place. The hash comparison detects a changed log relative to that report. Keep a separate trusted copy of the report for external comparison. The [speed audit](speed_audit.py) reads every logged airspeed sample between survey confirmation and the Return request. It checks the simulated source and the same 350 ms publication bound used at startup. It counts gaps above 150 ms separately.

To reproduce the separate ground probe and tailwind follow-up, use the same local build.

```bash
python3 sitl/standby_probe.py "$build" --instance 78
python3 sitl/campaign.py tail54 --build "$build" --winds tail --modes weak_track --repeat 3 --jobs 3 --instance 61 --sim-speed 1.25
```

For a quick check, run the final default cases one at a time. These commands create two new output directories.

```bash
python3 sitl/campaign.py confirm-cross --build "$build" --modes vertical --winds cross
python3 sitl/campaign.py confirm-calm --build "$build" --modes weak_track --winds calm
```

`landing_summary` and `down_at_10cm_mps` include full passes. `measured_landings` also includes independent landing evidence after a separate audit failure. Check `attempt_records` and `all_passed` before using any aggregate. An incomplete flight is never a successful landing. The published attempts were staggered across isolated instances on one host, which can increase scheduling contention. Some telemetry interlocks stopped the run. For a sequential timing comparison, omit `--jobs`.

## Repeated landings in 5.2

The 5.2 comparison contains four complete flights in each of three scenarios. The same landing point, 34 m approach orbit, 35 m touchdown radius, 65 m slide limit and approach corridor were used throughout. We added a **10 m accuracy goal for first contact** to judge improvement. This is a simulator comparison threshold. It does not set field clearance.

| Series | Completed flights | Inside 10 m | Mean touchdown error | Median | Worst | Mean stop error | Worst stop |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [5.1](landing_baseline51.json) | 3 | 2 | 14.37 m | 7.68 m | 32.73 m | 23.73 m | 43.16 m |
| [5.2](landings52.json) | 12 | 12 | 2.32 m | 1.77 m | 5.94 m | 7.84 m | 12.07 m |

The four blocked-route returns, which repeat the scenario that missed by 32.73 m, landed 1.27–2.08 m from the aim point. Across all completed flights the mean signed offset along the approach was -1.21 m. Positive values indicate overshoot. Each run has its own PX4 log. These are small groups with varying estimator errors and simulator timing. They do not predict field accuracy.

![First contact and final stopped position for each flight](landings52.svg)

### Individual flights

All 12 flights completed simulated hand release, climb, hold, survey, Return, landing and disarm. The combined time from launch request through disarm was 46.9 minutes. Tracking and vertical-avoidance trials included three tracking interruptions each, with 24 reacquisitions in total. The blocked-route trials searched until they lost forward scan coverage and requested an early Return. Each flight number links to its full audit.

| Flight | Scenario | Survey (s) | Start to disarm (s) | Contact error (m) | Stop error (m) | Down at 10 cm (m/s) | Full audit |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| [1](landing52_31.json) | Tracking | 119.94 | 224.89 | 3.125 | 4.947 | 1.08 | Pass |
| [2](landing52_32.json) | Blocked route | 45.05 | 254.92 | 2.078 | 8.216 | 0.78 | Pass |
| [3](landing52_33.json) | Vertical avoidance | 119.93 | 220.37 | 5.939 | 2.769 | 1.09 | Pass |
| [4](landing52_34.json) | Tracking | 119.92 | 237.11 | 1.492 | 10.642 | 0.73 | Missed diversion |
| [5](landing52_35.json) | Blocked route | 44.98 | 254.66 | 1.273 | 8.288 | 0.77 | Pass |
| [6](landing52_36.json) | Vertical avoidance | 119.97 | 220.88 | 0.657 | 8.708 | 0.91 | Pass |
| [7](landing52_41.json) | Tracking | 119.93 | 222.76 | 1.999 | 8.386 | 0.78 | Pass |
| [8](landing52_42.json) | Blocked route | 44.98 | 256.36 | 1.269 | 8.925 | 0.82 | Pass |
| [9](landing52_44.json) | Tracking | 119.94 | 223.10 | 1.535 | 9.977 | 0.84 | Pass |
| [10](landing52_46.json) | Vertical avoidance | 119.97 | 219.63 | 4.400 | 3.426 | 1.08 | Pass |
| [11](landing52_47.json) | Vertical avoidance | 119.95 | 222.10 | 2.716 | 12.074 | 0.53 | Pass |
| [12](landing52_48.json) | Blocked route | 45.02 | 254.40 | 1.344 | 7.783 | 0.85 | Pass |

**One flight missed the obstacle test.** Flight 4 recorded a point on 65 consecutive scans. Its closest reported clearance after uncertainty was 7.99 m. The selected path stayed in FOLLOW throughout that encounter. This flight did not demonstrate an avoidance command while the obstacle was within 45 m. It remains in the landing results and fails the full mission check. The other 11 flights passed all checks. The [combined result](landings52.json) therefore has `all_within_precision=true` and `series_passed=false`.

**Two additional attempts never launched.** PX4 armed and then reported simulated barometer and magnetometer timeouts and an airspeed health fault. The harness terminated with the last telemetry still showing armed and on the ground. It did not confirm disarm in those attempts. The [startup records](incomplete52.json) include both failed attempts. We reran their scenarios with unchanged settings. The landing statistics include every completed flight and exclude the two attempts with no touchdown.

### How to read the measurements

- **First contact** is the first global SIH truth sample at or below 1 cm above the reference plane after LAND begins. Both axes count toward the error. The log samples horizontal position about every 0.1 s, so the apparent precision of the arithmetic exceeds the available contact resolution. The individual coordinates in the series file support comparison with the earlier audit.
- **Stop error** is the horizontal distance to the aim point at the final stable position. The series checks for a stable height and speeds at or below 0.5 m/s throughout the last half second. The SIH fixed-wing ground model can arrest descent below its nominal plane without snapping altitude back to zero. In 3 flights the stopped height was more than 1 cm below that plane. The deepest logged excursion was 0.160 m. The reports flag this separately. The simulated slide and stop cannot establish real surface performance.
- **Descent speed** uses local truth velocities interpolated at 10 cm above the plane, before ground contact can zero the vertical velocity. The mean increased from 0.78 to 0.86 m/s and the maximum from 0.91 to 1.09 m/s. Closer touchdowns do not demonstrate softer landings. Impact forces, structural limits and propeller clearance remain unmeasured.
- **Guidance verification** used only logged controller and estimator signals to reconstruct the requested glide. Each run preserved the 0.30 height-rate feedforward and had about 0.42 m maximum correction. The largest per-flight mean absolute difference between the reconstructed corrected path and the logged pre-flare height requests was 0.0008 m. This checks which path the controller requested. Measuring actual altitude accuracy requires a separate height reference.

The simulator used real PX4 fixed-wing control code in a local software-in-the-loop process. The aircraft model, downward sensor, camera observations, bird motion, obstacles and launch were synthetic. It used the native uORB fixture, a flat ground plane and no imposed wind. These runs did not exercise the physical aircraft, actual camera and range hardware, ROS 2 transport, gusts, slopes or loss of downward range.

### Development record

We compared the same three mission types flown for 5.1. The original blocked-route flight touched down 32.732 m from the aim point and stopped 43.156 m away. Its [reconstructed glide](terrain_baseline51.json) showed a LAND reference 1.83 m above the SIH surface. The flare started 26.71 m beyond the target. An accurate lateral path could still leave the aircraft too high at the planned contact point.

Two earlier experiments were rejected before the repeat series.

- Raising height-rate feedforward from 0.3 to 1 throughout the flight did not produce usable missions. One attempt failed a sensor health check at startup, two failed a flight envelope check and one left the screened altitude band. Those checks cannot establish the cause of each failure.
- Applying full feedforward only on final caused [six severe undershoots](rejected_gain52.json), 199.39 to 347.96 m short. All six failed the landing checks. Neither gain change is included in the tested version.

The final build keeps the original gains. [The PX4 change](../px4/README.md#terrain-relative-final) uses the simulated downward range on the straight glide and gradually lowers the requested path to compensate for descent lag. The maximum correction allowed is 0.5 m. The [terrain audit](terrain_report.py) compares PX4's recorded height requests with three predictions covering the original waypoint reference, the terrain reference alone and the corrected glide. The [controller audit](glide_feedback.py) reconstructs the height-rate gain from logged altitude, reference and rate signals during the survey and on final.

### Repeating the landing tests

Build the [patched simulator](../px4/README.md#build-the-landing-comparison) first. Run the following as a Bash script from the repository root with `PX4_SIM` set as in the build instructions. The following commands run the flights sequentially in separate trial folders. Keep all attempts, including failed ones.

```bash
set -eo pipefail
status=0
build="$PX4_SIM/build/px4_sitl_default"
common=(--tight-descent-test --higher-approach --precision)
records=$(mktemp -d)
trials=()
run_sih() {
    local record="$records/run-${#trials[@]}.log"
    python3 -u sitl/mission.py "$build" "${common[@]}" "$@" | tee "$record" || status=1
    trials+=("$(head -n 1 "$record")")
}
for repeat in 1 2 3 4
do
    run_sih --weak-track --survey-seconds 120
    run_sih --blocked-return
    run_sih --vertical-test
done
python3 sitl/landing_series.py --repeated "${trials[@]}" > "$records/landings.json" || status=1
python3 sitl/landing_plot.py sitl/landing_baseline51.json "$records/landings.json" > "$records/landings.svg"
echo "$records"
exit "$status"
```

Each mission writes a fresh PX4 ULog, flight trace, survey record and audit in the directory printed on its first line. To recheck a trial, run `python3 sitl/validate.py path/to/trial --check-altitude-response`. [The series check](landing_series.py) rejects duplicated logs, incomplete flights, changed reference criteria and missing repeats. A touchdown beyond 10 m or a missing avoidance demonstration returns a nonzero exit status, even when the flight passes the original landing checks. A complete flight missing only the avoidance demonstration still contributes its touchdown and stop measurements. A run that never flew has no landing and prevents the series from being calculated. Keep the failed record and rerun that scenario separately before compiling the completed-flight comparison. The repository includes the audit reports and log hashes. Generate new raw logs locally to repeat the checks. The recorded test used staggered, isolated simulator instances. Scheduling, simulated sensor errors and trajectories vary between runs.


## Extended PX4 flights for 5.1

The two matched missions used a 120-second survey, a 55 m distance setting and a 12 m minimum in this synthetic fixture. The bird followed an analytic turn with vertical motion. The camera reported ambiguity at 2.2, 45 and 86 seconds. The scanner included a stationary point at five seconds. Each mission started with simulated hand release. The return and landing checks retained the 35 m touchdown radius, 65 m slide limit and original approach corridor. All these flights used the [two PX4 candidate changes](../px4/README.md), 34 m approach orbit and low-height scale of 0.2.

| Flight audit | Active survey | Start through disarm | Camera mean error | SIH mean error | Touchdown error | Checks |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| [5.0 baseline](baseline51.json) | 119.95 s | 221.35 s | 2.512 m | 2.199 m | 7.32 m | Pass |
| [5.1 matched](matched51.json) | 119.94 s | 234.90 s | 1.575 m | 1.359 m | 7.68 m | Pass |
| [5.1 vertical](vertical51.json) | 119.94 s | 234.12 s | 1.367 m | 1.073 m | 2.68 m | Pass |
| [5.1 blocked route](blocked51.json) | 45.06 s | 259.35 s | Search only | Search only | 32.73 m | Pass |

Survey times run from first ACTIVE send to Return request. Start times begin at the launch request. The speed and trajectory limits here belong to the simulator configuration.

**What the errors mean** · The [range audit](range_report.py) compares the selected distance with each available FOLLOW sample. The camera column uses the synthetic observation derived from the navigation estimate. The SIH column uses the trajectory of the synthetic bird and independently logged simulator aircraft position at that instant. The comparison flight used the original [5.0 controller](https://github.com/hyvvs/RaptorBench/commit/3d547cace79f91600d464c3ad67d66533770f329) with the long fixture. Its initial path was reconstructed and checked against the recorded observations. Later runs record the synthetic target parameters directly. The audits include sample counts, errors during other states, per-third results and intervals without observations.

- The matched runs produced 1,094 and 1,119 FOLLOW requests respectively. The 95th percentile of absolute SIH error fell from 3.766 to 2.599 m. Both returned to FOLLOW within 0.935 s of each interruption. The first second of search, diversions and interruptions are excluded from the FOLLOW mean. These are individual runs with differing initial conditions and timings.
- In the vertical exercise two additional points appeared at 20 and 65 seconds, 4.5 m below and above the estimated aircraft height. The [vertical audit](vertical_report.py) matched altitude requests to PX4 setpoints and checked the aircraft’s simulated position. At closest horizontal approach the aircraft had climbed 0.917 m and descended 1.730 m respectively. It also kept 10.106 m and 9.094 m of horizontal separation. No measured sample entered both the padded 4 m horizontal and 5 m vertical limits. These passes retained lateral clearance throughout. They do not establish that the aircraft can clear an obstruction solely by climbing or descending.
- The separate search flight retained only seven rear sectors after 45 seconds. The planner rejected sweep 804, sent no further survey requests and requested Return before the 55-second survey limit. PX4 confirmed the change 0.475 s later and landed. Touchdown was 32.73 m from the aim point, only 2.27 m inside the test limit. The aircraft then slid 10.43 m. A completely blind sensor, conflicting obstacles or unresolved separation can still veto automatic recovery. See [return conditions](../app/ROUTE_RECOVERY.md).

![Three two-minute surveys showing sensor distance, changes of altitude and interruptions](extended51.svg)

### Repeating the extended flights

Build the [PX4 candidate](../px4/README.md) with the native SIH fixture and both patches. Run each command separately from the repository root. The optional `--instance` number selects a local PX4 process. Each run prints the trial directory on its first line.

```bash
build=../px4-rb-sim/build/px4_sitl_default
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --weak-track --survey-seconds 120
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --vertical-test
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --blocked-return
python3 sitl/validate.py path/to/trial --check-altitude-response
```

For a comparison, use a separate checkout with the current `sitl` directory and the original 5.0 `app` directory. Run the first command and pass `--baseline-50` to the validator when reviewing that trial. To regenerate the chart, run `python3 sitl/extended_plot.py path/to/baseline path/to/matched path/to/vertical > extended51.svg`. The point fixtures use synthetic rays. They cannot establish the true scanner coverage, real flight dynamics or the response to a wall with no lateral route.

**Development runs** · An early baseline stopped when a simulated echo kept following a receding point beyond the valid coordinate range. The fixture now stops emitting that echo at 95 m. One launch check rejected pending telemetry. Two trials stopped before completion when a previous height request lay beyond the following sweep. Normal tracking now leaves room for movement between scans. The [first vertical flight](early_vertical51.json) used the earlier height controller. It passed with a touchdown 33.4 m from the target, near the 35 m limit. The three 5.1 rows in the table use the revised controller. No earlier rejection was counted as a pass.

## Flight records for 5.0

The survey includes one burst of ambiguous camera observations around 2.2 seconds, a stationary point obstacle at five seconds and a small change of bird course and height after eight seconds. The survey segment lasts approximately 12 seconds. The other phases occupy most of each three-minute flight. The validation reads the controller log and independent PX4 ULog, including simulated ground truth for first contact.

| Flight | Orbit | Altitude response requested / logged | Mean distance error | Follow resumed after | Peak sideways error | Touchdown error | Flight checks |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [1 · Early tangent](weak50.json) | 22 m | 1.5 s / 5.0 s | 3.51 m | 0.920 s | 1.32 m | 32.64 m | Pass |
| [2 · RTL candidate](rtl50.json) | 22 m | 1.5 s / 5.0 s | 3.51 m | 0.920 s | 2.57 m | 65.55 m | Missed touchdown radius |
| [3 · Higher orbit](higher50.json) | 34 m | 1.5 s / 5.0 s | 3.71 m | 0.920 s | 1.20 m | 37.79 m | Missed touchdown radius |
| [4 · Lower scale](scale50.json) | 34 m | 1.0 s / 5.0 s | 3.32 m | 0.900 s | 1.12 m | 44.60 m | Missed touchdown radius |
| [5 · Both patches](final50.json) | 34 m | 1.0 s / 1.0 s | 3.21 m | 0.915 s | 1.89 m | 6.84 m | Pass |

Flight five recorded 118 active requests. The controller withheld a track through 4 ambiguous observations. Reported ranges during FOLLOW were 57.49–59.68 m. There were 22 avoidance requests with the point obstacle in range. The time from the start request to observed landing and disarm was 196.85 seconds. The five tests used synthetic release forces, bird positions and lidar points. None measured wild birds or the intended airframe.

![Range, speed and touchdown results](feedback50.svg)

The error is averaged across FOLLOW requests only. It compares available synthetic distances with the 55 m goal. The airspeed trace includes all active requests and the reported VFR_HUD proxy. The controller checks separation, steering, position and velocity at each sweep. Passing the test does not certify range accuracy. The gap timer runs from the first ambiguous observation to the first resumed FOLLOW request, including acquisition and any intervening diversion.

The first run used the earlier simulation-only Navigator change. The other runs used the [narrower candidate](../px4/README.md). The first two flights used an early 5.0 controller. They held the same track identifier through the simulated ambiguity gap, with no identity sent during the gap itself. Flights three through five reset the motion history on every ambiguous frame and supplied a compatible short-term appearance match on reacquisition. They used the revised battery and loss checks. Flights four and five included the new passive touchdown review. All five include the same 35 m touchdown radius, 65 m slide limit and 56 m lateral limit. These were different development configurations, so the results cannot establish a success probability.

### What the autopilot actually applied

On the first four flights the logged TECS altitude time constant remained 5.0 seconds on final, despite different low-height scales in the parameters. This invalidates an inference that simply changing that scale explained the touchdown differences, including in the earlier 4.9 comparisons. The [separate low-height change](../px4/README.md#low-height-control-candidate) forwards the mode manager’s request to the controller. Flight five uses both source changes. The independent response check reads every TECS sample from ten seconds after LAND selection to three seconds before contact, allowing time for entry and excluding flare. Missing or sparse data fails this audit. Use `--check-altitude-response` with the validator to additionally require agreement with the configured scale. The table shows the original flight checks and logged response separately. Flight five also passed the extra response check. All 197 samples in that window reported 1.0 s.

### Repeating the 5.0 comparisons

For the first configuration, follow the older comparison instructions below and use both `--weak-track` and `--descent-test`. For the other configurations follow the [candidate build](../px4/README.md). The current runner changes the synthetic track identifier after ambiguity. It stops on incomplete evidence and exits nonzero for a missed touchdown.

- **--weak-track** exercises missing identity and range, no increase in requested airspeed during uncertainty, fresh acquisition, the recovered track and obstacle diversion. The camera fixture supplies stereo positions after detection. Synthetic appearance continuity is stipulated.
- **--higher-approach** raises the approach orbit from 22 m to 34 m over the same level site with the same final line and contact point. It changes no acceptance limit.
- **--descent-test** and **--tight-descent-test** set the simulator's low-height altitude time constant scale to 0.3 and 0.2 respectively. The default configuration leaves the scale at 1.0. Flight conditions vary between runs. A single flight cannot isolate the effect of this change.

Open [mission50.html](mission50.html) locally for the final survey report. To regenerate the chart from the [reduced survey rows](survey50.json) and recorded audits, run the following in this folder.

```bash
python3 feedback_plot.py survey50.json weak50.json rtl50.json higher50.json scale50.json final50.json > feedback50.svg
```

For a new trial, pass its `sortie.jsonl` as the first argument and use `--extract new-survey.json` to save a new set of plotted columns. Use the matching result as the last audit. The original sensor and aircraft logs are kept out of the public tree.

## Earlier 4.9 flight records

[Baseline](baseline.json) uses the PX4 v1.17.0 navigator with its normal return logic. The simulated aircraft reached the patch and disarmed after 205.84 s. It failed the corridor check. The peak deviation from the planned final line was **204.34 m**, compared with a 56 m allowance after margins. The simulator used a fixed test objective of 55 m. The range in FOLLOW was 56.84 to 58.08 m. These values describe a brief synthetic encounter only.

[Return comparison](comparison.json) used a simulation-only change in the navigator and the updated diversion preference in Raptor Bench. The peak deviation was 0.94 m. The simulated first ground sample was **65.04 m from the target**. This fails the same 35 m touchdown radius used in the baseline. A stop inside the larger landing patch and a successful disarm do not erase either failure.

[Approach and descent comparison](descent.json) used the same revised navigator with a different requested low-height scale. The active time constant was not checked in that experiment. It passed this one mission in **196.275 s** from the start request. PX4 logged Mission, external mode 23 and Return with no logged geofence breach or failsafe. The first ground sample was **31.36 m** from the target. Another 7.96 m of ground travel was recorded. The aircraft stopped inside the patch and disarmed. The small remaining touchdown margin makes repeated testing particularly important.

The active survey lasted approximately 12 seconds. It included 10 search, 4 acquisition, 35 follow, 28 avoidance and 41 resumed follow requests. Airspeed requests during FOLLOW varied from 12.38 to 14.52 m/s. The reported range was 56.37 to 57.57 m against a 55 m goal. The validator checks for feedback and a minimum separation. A pass does not imply a specified distance accuracy. That requires an agreed error tolerance and independently measured target positions.

![Flight paths and touchdown errors plotted from PX4 logs](approaches.svg)

The upper plot uses the estimated global position in PX4 for the first two runs. The lower plot compares touchdown errors across all three runs. To check contact separately, the validator measures the first simulated ground-truth fix within 1 cm of the level SIH ground after LAND. It checks the radial error and the length of the subsequent ground path against the fixture limits. Sample spacing and the local projection affect the estimated contact location. This method cannot measure physical contact on an aircraft.

Inspecting the baseline PX4 log showed that when LAND became active, its previous point remained near the earlier return climb. It was 576.93 m from the planned tangent origin. The [PX4 RTL code](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/rtl_direct_mission_land.cpp) updated the previous point in the non-landing branch. The [loiter exit code](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/mission_block.cpp) had computed a tangent. The test experiment preserves that exit in the fixed-wing LAND transition.

The [operator alert](../app/approach_watch.py) checks available measurements after descent below the approach orbit. The audit separately evaluates the entire LAND segment in the PX4 log. A warning remains visible even if the plane stops on the patch. None of these checks can correct production firmware.

**Interrupted trials** included sensor health and telemetry timing failures and cases in which no local turn met the scan and clearance checks. Some reached AVOID and then requested takeover, including a repeat with the same nominal obstacle geometry. Synthetic timing, scan clocks and simulator scheduling were refined between runs. The logs here cover selected completed flights, not a success rate. Automatic recovery and route availability remain unresolved on the target stack.

## What runs

- PX4 runs its estimator, commander, launch detector, mission navigator, geofence, fixed-wing controls, land detector and logger. The simulator uses a fresh working directory. It has a private loopback MAVLink link and a Unix socket pair. The runner has no serial, device or remote-host input.
- The driver uploads only the generated fixture and circular fence to the local process after receiving an external-mode handshake from that process. The application reads them back. It checks the installation, performs its countdown and sends Mission start. The applied force represents release. PX4 still has to detect it, start propulsion, climb and reach the hold.
- The Python application uses the same [automatic pilot](../app/runway_link.py), [sortie](../app/runway_session.py), [survey driver](../app/integrated_session.py), [guidance](../app/local_guidance.py), [scan checks](../app/horizon_scan.py) and [C++ protocol and interlocks](../ros2/raptor_px4/src/guidance.hpp) as the integrated panel. The simulated radio feeds the manual input topic. An in-process, simulator-only uORB adapter registers the external mode and publishes requested setpoints when active.
- Synthetic stereo positions enter the driver downstream of the detector. The synthetic scan has idealised rays around the aircraft and a point obstacle. Neither represents actual sensor performance. The controller does not receive a precomputed bird route. It gets measurements relative to the simulated plane's evolving pose.
- The controller and simulator use PX4 time. A shared test clock keeps simulation time from advancing indefinitely while Python is descheduled. This exercises logic and timeouts in simulation time. It does not benchmark real-time latency.
- The timer normally triggers Return. The blocked-route scenario checks an earlier, planner-triggered Return. The controller requires a landed and disarmed observation on the test patch. The separate validator checks ordered phases and guidance states, the recorded trajectory, and the PX4 ULog for the active modes and failsafe flags.

This earlier still-air test omits the Tk operator, live YOLO imagery, real scanner driver, ROS 2 transport, DDS discovery, hardware, a second camera, wind, payload effects, actual throwing mechanics and the real landing surface. The SIH airplane uses simplified ground contact. See [field validation](../FIELD_VALIDATION.md).

## Reproduce on Linux

Use a dedicated **disposable** PX4 source checkout and an isolated machine without flight equipment or other PX4 instances. The preparation step modifies SIH, its CMake file and the POSIX SITL arm transition in the gyro calibration worker. Use a fresh checkout for a repeatable comparison. Keep it separate from flight firmware. The C++ test fixture rejects non-SITL targets.

Install the [PX4 build prerequisites](https://docs.px4.io/v1.17/en/dev_setup/dev_env_linux_ubuntu) and the [application requirements](../app/requirements.txt) including pyulog. From Raptor Bench's repository root, with the appropriate Python environment active, run

```bash
git clone --branch v1.17.0 --depth 1 --recurse-submodules https://github.com/PX4/PX4-Autopilot.git ../px4-rb-sim
python3 sitl/prepare.py ../px4-rb-sim
make -C ../px4-rb-sim px4_sitl_default
python3 sitl/mission.py ../px4-rb-sim/build/px4_sitl_default
```

The runner launches PX4 as its own child and sends the selected SIH startup commands through PX4's console. It does not require the PX4 daemon command socket. It records each run in a new local trial directory and exits nonzero on any stopped or incomplete test. Keep that folder to review the inputs and results.

| File | Meaning |
| --- | --- |
| fixture.plan | Invented site and five-item PX4 mission |
| px4.log and log/*/*.ulg | PX4 process output and onboard measurements |
| sortie.jsonl | Raptor Bench transitions, measurements and requests. Only ACTIVE rows are flight requests. |
| trace.json | Periodic aircraft telemetry in local metres |
| result.json | Summary with a validation outcome. An approach, touchdown or slide failure still writes this file and exits nonzero. |
| approach.csv | Cross-track and along-track position of each recorded PX4 global estimate from selection of LAND |

Recheck a finished run with `python3 sitl/validate.py path/to/trial`. A successful run demonstrates the specific inputs exercised. It does not predict field performance. Retain failures, including cases with no acceptable turn or insufficient scan evidence.


## Compare the final approach

Use a second disposable simulator source checkout on the same tag. Repeat the preparation steps above, then apply the optional test change before building. Use separate build folders for baseline and experiment. The comparison script checks the exact navigator source hash and adds a build guard against non-SITL targets. This experiment is separate from the flight controller installation.

```bash
python3 sitl/prepare.py ../px4-rb-comparison
python3 sitl/compare_return.py ../px4-rb-comparison
make -C ../px4-rb-comparison px4_sitl_default
python3 sitl/mission.py ../px4-rb-comparison/build/px4_sitl_default
python3 sitl/mission.py ../px4-rb-comparison/build/px4_sitl_default --descent-test
python3 sitl/plot.py path/to/baseline-trial path/to/comparison-trial path/to/descent-trial > approaches.svg
python3 -m unittest discover -s sitl -v
```

The optional descent fixture changes only the SIH low-height altitude time constant scale parameter and the requested simulation speed. An earlier trial with a separate height-rate feedforward change had a flight envelope violation. The final descent fixture omits that change. The same survey limits, recovery patch and validation thresholds are used throughout the three flight records.

The trial folders contain raw logs. The recorded summaries include hashes of the corresponding ULogs. For this build the PX4 source was obtained as versioned source archives, the build used a local copy of the Micro CDR dependency, and simulator-only daemon and lock paths were relocated to a writable directory. The baseline was captured before adding the desktop alert and with the earlier simulator pacing. Runs vary with estimator noise and host scheduling.
