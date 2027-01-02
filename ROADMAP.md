# Raptor Bench development plan

The first measure of success is useful observation time at the researcher's chosen distance. Record all launches, incomplete surveys and lost observations too. A successful landing alone cannot establish that the video supports a study.

## Decisions from the 6.2 tests

The [6.2 flight study](sitl/RESULTS62.md) verified 29/30 direct crossings. The [supplementary tests](sitl/FOLLOWUP62.md) keep different controller and simulator versions separate.

| Priority | Observed result | Next experiment |
| --- | --- | --- |
| Headwind recovery | In run 2 of 1004 the camera returned 45 ms short of the required baseline. The last missed frame was 0.089° beyond the horizontal limit. | Repeat across a range of entry courses and wind angles. Measure usable observation time and remaining separation while keeping the confirmation interval fixed. |
| Measured airspeed | Case 691 fell below 9.1 m/s despite a 9.89 m/s request. | Compare requested, validated and raw speed, throttle, wind and bank over the final two seconds. Keep the lower speed limit. |
| Speed estimate | Travel fell below the lower estimate in 23 overlapping windows. Nine first deviated by closest approach. | Compare the continuous calculation with the exact bins. Measure speed loss during bank reversal. |
| Tailwind turn timing | All six flights passed, but the shorter response allowance was never used. | Replay the specific bank and speed history of 6.1 run 2 of 1008 in closed loop and measure when the actual aircraft response begins. |
| Telemetry | Some landed flights produced contradictory setpoints in a single PX4 tick. | Log each Navigator transition and compare the marker experiment with the original build using identical scenarios. Keep both records whenever a real change occurs. |

## Decisions from the 6.1 tests

The [flight study](sitl/RESULTS61.md) verified 28/30 direct crossings and recorded a lower campaign score than 6.0. The next tests should keep both outcomes visible.

| Priority | Observed result | Next experiment |
| --- | --- | --- |
| Tailwind crossing | Run 2 of 1008 exhausted all 89 candidate turns. The other repetitions passed. | Match the entry bank and speed, then vary scan timing. Log the first rejected distance and delay interval. Keep the 1 m uncertainty and 4 m crossing check. |
| Speed estimate | The measured travel was shorter than the lower estimate in 18 overlapping windows. Two started to diverge before closest approach. | Compare the continuous estimate with the exact delay bins at the first discrepancy. Measure the slowdown and response distributions on a representative airframe before relying on them. |
| Visual recovery | Headwind crossing 1004 and campaign cases 738 and 830 stopped after visual loss. | Compare sightlines, time without a supported observation and remaining separation at the last accepted command. Retain the separation check. |
| Timing and sensor evidence | The [recorded failures](sitl/failures61.json) include two position updates that missed the deadline by 5 ms, sample gaps and conflicting timestamps. | Compare serialized and concurrent simulator runs with both host and PX4 clocks. Capture transmission and receipt times alongside estimator publication times. |
| Fixed posts | Case 738 cleared the post but stopped later in its survey. | Continue reporting minimum clearance and displacement separately from the end-to-end grade. |

## Decisions from the 6.0 tests

The [flight study](sitl/RESULTS60.md) and [crossing recordings](sitl/Flight_study60.html) separate repeated outcomes from inferred causes. The controller now demonstrates active turns around late crossing points in PX4. Results vary enough across repeats that this still needs simulator work.

| Priority | Observed result | Next experiment |
| --- | --- | --- |
| Late crossings | [18/30 verified](sitl/CROSSING60.md). Eight lost their route before much lateral movement. Only one of six tailwind runs passed. | Match the entry speed and initial bank across mirrored encounters. Compare the time from the first accepted course to measured roll and lateral motion. Vary point acceleration and size, missing returns and the first visible distance. Keep the 1 m nominal uncertainty as the reference. |
| Recovery | Four left-to-right crossing attempts stopped after losing visual separation. Three were the same headwind case. | Compare the time to level the wings, sightline at rollout and remaining separation uncertainty during reacquisition. Record every failure before trying a new camera or detector. |
| Static obstacles | A matching PX4 setpoint can still produce too little displacement before a pass. | Use the [post review](sitl/post60.py) on failed flights. Look at entry bank and trajectory response in left and right diversions. Retain the flown displacement and clearance checks. |
| Timing | [Telemetry review](sitl/TELEMETRY60.md) found deadline, freshness, conflicting altitude and airspeed evidence failures. | Compare serialized runs at normal speed to accelerated concurrent runs and record both clocks. Investigate how PX4 publishes multiple setpoints during one simulator tick. |
| Transfer to hardware | PX4 used a generic simulated aircraft, idealised returns and a [simulator-specific landing aim](sitl/LANDING60.md). | The [hardware checklist](FIELD_VALIDATION.md) still needs measured flight and sensor characteristics. Validate real scan timing, field of view, usable range and roll response before relying on these assumptions. |

## Decisions from the 5.9 tests

**Keep the controller experimental.** The [full campaign](sitl/RESULTS59.md), [moving obstacle study](sitl/CROSSING59.md) and [geometric exercises](sitl/SENSING59.md) measure different things. A completed fixed-post flight does not show that the same aircraft can handle a direct crossing.

| Order | Work and evidence | What to check next |
| --- | --- | --- |
| 1 · Late moving obstacles | Returning to the original survey direction recovered 42 of 44 lost views. All ten direct PX4 crossings ended without a route. | Establish how early a crossing can be measured and how quickly the aircraft responds. Retain the ten direct challenges and both crossing directions. Require a recorded trajectory, measured clearance and recovery. Do not count stopping the simulator as successful avoidance. |
| 2 · Recovery | A close approach now favours a consistent side at the speed floor. Case 767 passed four of five confirmations. One recovered the view and then lost it again. | Compare turn response with the camera's field of view immediately after a hold. Include repeat losses, changes of identity and airframe variation. Preserve continuous separation and the one-second hold. |
| 3 · Wind and distance | Speed corrections now respond to sustained lag and acceleration while closing. The additional wind trials improved average error but standard wind results were mixed. | Tailwind is still the weakest of the additional groups. Compare actual ground speed, aircraft response and time in range before changing gains or speed floors. Use independent seeds and record peak height loss. |
| 4 · Flight and log integrity | Ground tests and the 45 standard missions passed. Expanded tests still include landing, timing and post-diversion failures. | Capture the full traces of the failed scenarios on repeat runs. Separate conflicting timestamp records from aircraft errors. Compare the commanded heading, accepted PX4 setpoint and flown displacement before changing path selection. |
| 5 · Airframe and vision | A generic SIH airplane remains the test vehicle. The proposed V-tail has no measured data. | Complete the [aircraft checks](FIELD_VALIDATION.md) and update the [lift assumptions](sitl/LIFT59.md). Calibrate real scanner and camera timing. Detector changes stay deferred. |

## Decision after the 5.8 trials

**Keep 5.8 experimental.** [The flight results](sitl/RESULTS58.md) show that the extra room during recovery helped in repeated tests. The aircraft still ran out of acceptable turns once. Distance error improved on the new scenarios and worsened on the standard tracking set. The lift study also calls the example aircraft design into question. Vision changes remain deferred.

| Priority | What we did | Evidence and next decision |
| --- | --- | --- |
| 1 · Recovery | Replayed five failed approaches, recorded each rejected turn and changed how early the aircraft leaves room for recovery. | [Case 767](sitl/RESULTS58.md#recovery-after-an-interruption) passed two of three confirmation flights. Review the remaining refusal at the earlier decision points. Compare with frozen 5.8 over independent timings and both turn directions. Retain the identity and separation checks. |
| 2 · Telemetry | Isolated a rounding issue at 20 ms. Logged the review phases and ran case 59 alone and under load. | [Timing tests](sitl/DEADLINE58.md) passed. Keep the 20 ms deadline. Trace the [duplicate startup timestamp](sitl/clock58.json) separately and repeat under load with full logs. Require unambiguous approach data. |
| 3 · Obstacles | Rechecked 4,500 exercises and added 162 combined coverage, interruption, terrain and moving obstacle tests. | [No late crossing finished with tracking](sitl/SENSING58.md). Separate the 28 late route refusals from the 44 losses of view. Replay the four false-open sector readings. Require verified clearance for every new route and retain all 84 earlier failures. |
| 4 · Speed and distance | Compared 15 new scenarios on both revisions and repeated all five wind profiles. | [Compare both sets](sitl/Flight_study58.html). Measure recovery delay and time at the speed limit in tailwinds before retuning. Require improvement across both sets without new separation or speed violations before scaling up. Reserve new seeds for the next evaluation. |
| 5 · Aircraft | Applied the bank-adjusted lift model to the earlier wind flights. | [The optimistic example met the test for 8.62% of tracking survey time](sitl/LIFT59.md). Reassess wing area, mass and speed range before committing to parts. Measure the actual airframe and calibrate the dynamics. |

## Order of work

| Stage | Deliverable | How we decide whether to advance |
| --- | --- | --- |
| 5.7 · Speed and distance | Compare requested, accepted and achieved airspeed with motor effort and altitude. Improve response to changing wind, turns and sustained shortfall. | Freeze the 5.6 reference and keep the same aircraft, target, limits and failure checks. Compare 38 development cases and a separate set of 12 cases on both versions. Require no new separation or airspeed violations. Report failures, time inside the distance band, distance error and height loss together. |
| 5.8 · Recovery and sensing | Check telemetry at transmission time, inject interruptions, track available clearance and separately review blocked returns and conflicting log data. | Demonstrate that stale evidence, loss of control authority or an expired request cannot authorize a new send. Repeat wind and blocked-route tests. Add combined faults and terrain tests before promoting new recovery paths. |
| 5.9 · Aircraft and endurance | Compare editable V-tail aircraft, payload, propulsion and battery assumptions. Exercise launch and belly landing including surface and wind uncertainty. | Separate offline estimates from flight dynamics. Require measured mass, balance, thrust, power and control response before accepting a model of the physical aircraft. |
| 6.0 · Research and vision | Measure uninterrupted usable observation time, identity changes and sampling bias. Review synchronized records. Compare detector and stereo performance later on independently labelled recordings. | Keep unobserved periods explicit, flag uncertain identity and separate individuals and days between training and evaluation. Require biologist-reviewed evidence before any accuracy claim. |
| 6.1 · Hardware integration | Exercise the production ROS 2 link, PX4, sensors, power and logging together, followed by bench and aircraft validation. | Use the [hardware checklist](FIELD_VALIDATION.md). Record component identities, measured limits, pilot takeover, loss handling and calibration. Simulation alone cannot close this stage. |

## Evaluation rules

- The frozen reference is [5.6](https://github.com/hyvvs/RaptorBench/commit/7670b5e657a917be41271965f105b6be671d51a0). Use the 38 IDs in [review56.py](sitl/review56.py). Reserve 59, 127, 195, 286, 532, 611, 671, 695, 723, 746, 821 and 877 for checking the frozen controller. These cases are separate from the 38 and were part of the historic 5.5 campaign. They are not new field observations.
- Compare distance on paired passes and count every attempt separately. The simulator fixture uses 55 m and a review band of ±5 m. That example does not set the study distance. Count an interval only if both reported uncertainty bounds fit the band at both endpoints. Keep a second measure against the simulator's reference position.
- Where speed demand exceeds performance, report actual range, height and motor effort. Lowering a request can reduce the measured speed shortfall without improving distance. Do not treat this as an accuracy gain.
- Preserve each failed attempt. Repeat tests under independent seeds. Keep lighter software exercises, full PX4 flights, recorded-data replays and physical tests in separate totals. An experiment that worsens an important outcome stays experimental.
- Keep the existing detector and camera selection unchanged during the flight work. Do not tune against the final evaluation set.

## Progress after the first implementation pass

**5.7 remains experimental.** The distance comparison improved modestly. Two of 65 final flight attempts stopped without a confirmed landing and disarm. The following stages have tools and tests in this branch. Their version numbers describe intended milestones, not finished releases.

| Work completed | Evidence | What remains open |
| --- | --- | --- |
| 5.7 · Compare aircraft response and smooth turn and airspeed requests | [Flight comparison](sitl/RESULTS57.md) and [throttle analysis](sitl/THRUST57.md) | 22 of 36 difficult pairs improved. The median worsened on the separate cases. Repeat with independent motion and airframe profiles. |
| 5.8 · Monitor timing before transmission and exercise rejected routes, scan gaps and sensor faults | [Watchdog](app/WATCHDOG58.md) and [4,500 software exercises](sitl/GRID57.md) | Recovery still fails intermittently after a lost observation. Scanner coverage in a changing scene needs real measurements. |
| 5.9 · Screen payload, lift, propulsion and battery assumptions and test launch and contact logic | [Editable aircraft study](sitl/AIRFRAME59.md) | The simulator still flies a generic airplane. Calibrated dynamics, launch response, stopping and power data remain open. |
| 6.0 · Separate completed missions from continuous observations | [Flight review](app/OBSERVATION60.md) and [wind study](sitl/clips57.json) | Match video to the flight clock and evaluate independent recordings. Changes to YOLO and the camera pipeline are deferred. |
| 6.1 · Exercise the production message format and socket handover | [Bridge tests](ros2/raptor_px4/BENCH61.md) | Test actual ROS 2 delivery, PX4, sensor timing, pilot takeover and the complete bench setup. |

## Work scheduled after 5.7

1. **Identify why turns run out after an interruption.** Record the first reason each turn failed during case 767, including clearance, past positions, turn space and sensor coverage. Replay the five failed traces summarized in the [attempt records](sitl/qualification57.json). Keep separation checks active, including when a second bird appears. A useful fix must reduce unresolved cases without introducing a wrong-identity continuation, a separation violation or guidance after rejection.
2. **Isolate telemetry scheduling.** Reproduce case 59 under single-worker and concurrent load with a recorded sequence of packet arrival times. Account separately for packets waiting in the queue, decoding and the final check. Require an on-time decision or a recorded refusal on every injected delay. Preserve the existing deadline.
3. **Combine sensing and recovery.** Add moving obstructions, partial LiDAR coverage, rising terrain and simultaneous tracking gaps. Vary interruption timing and direction. Count false clearances, false blockages, minimum separation and completion separately. Retain the 84 software failures as regression inputs.
4. **Recheck speed and observation quality.** Compare controller changes on a fresh set of PX4 seeds. Report per-flight error, continuous observation seconds, height loss, minimum airspeed and rate of completion for every wind group. Preserve the separate 5.6 reference. Start a larger full-mission campaign only after the remaining failure modes have been measured.
5. **Replace assumptions with measurements.** Work through the [aircraft and field checklist](FIELD_VALIDATION.md). Update the dynamics and endurance model using measured inputs. Calibrate cameras and scan geometry before testing the integrated hardware. Compare detectors using separate labelled recordings once the flight work is stable.
