# Raptor Bench development plan

The first measure of success is useful observation time at the researcher's chosen distance. Record all launches, incomplete surveys and lost observations too. A successful landing alone cannot establish that the video supports a study.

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

## Next work in order

1. **Identify why turns run out after an interruption.** Record the first reason each turn failed during case 767, including clearance, past positions, turn space and sensor coverage. Replay the five failed traces summarized in the [attempt records](sitl/qualification57.json). Keep separation checks active, including when a second bird appears. A useful fix must reduce unresolved cases without introducing a wrong-identity continuation, a separation violation or guidance after rejection.
2. **Isolate telemetry scheduling.** Reproduce case 59 under single-worker and concurrent load with a recorded sequence of packet arrival times. Account separately for packets waiting in the queue, decoding and the final check. Require an on-time decision or a recorded refusal on every injected delay. Preserve the existing deadline.
3. **Combine sensing and recovery.** Add moving obstructions, partial LiDAR coverage, rising terrain and simultaneous tracking gaps. Vary interruption timing and direction. Count false clearances, false blockages, minimum separation and completion separately. Retain the 84 software failures as regression inputs.
4. **Recheck speed and observation quality.** Compare controller changes on a fresh set of PX4 seeds. Report per-flight error, continuous observation seconds, height loss, minimum airspeed and rate of completion for every wind group. Preserve the separate 5.6 reference. Start a larger full-mission campaign only after the remaining failure modes have been measured.
5. **Replace assumptions with measurements.** Work through the [aircraft and field checklist](FIELD_VALIDATION.md). Update the dynamics and endurance model using measured inputs. Calibrate cameras and scan geometry before testing the integrated hardware. Compare detectors using separate labelled recordings once the flight work is stable.
