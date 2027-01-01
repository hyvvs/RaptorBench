# Raptor Bench 5.6 · Survey handover and telemetry evidence

## Live survey handover

In 5.5 case 257, the first Livox sweep and PX4 pose failed the 150 ms alignment check after airborne review. The [survey driver](../app/integrated_session.py) now allows **one wait of up to 50 ms** for the next sweep when the first fresh sweep is too far behind the aircraft pose. PX4 must still hold the aircraft at the verified survey point. No guidance may have been sent.

The camera must be searching with the selected model and no bird observation. The scan must support at least one sector and contain no nearby return within the tested horizontal range plus uncertainty, including tagged returns. The driver logs a `hold_sync` event and keeps the first sweep only to check continuity. It sends nothing and gives the planner no clearance from that sweep. A missed ordinal, changed camera identity, lost hold, timeout or second timing mismatch stops the handover. Normal freshness, alignment and response deadlines still apply to the successor.

Case 685 stopped after ten priming messages. The initial wait cannot apply there. The [PX4 input guard](../app/flight_input.py) still requires a stable review within eight attempts and 20 ms while airborne. A failure now reports elapsed time, packets, drains, reviews, superseded reviews and undecoded bytes. The old log lacks these details, so the exact cause remains unresolved.

## Waiting for a position update during flight

The second development revision stopped in case 711 when PX4 position and attitude lagged behind the camera and scanner. Its last two transmitted requests both carried the same position timestamp. The log does not reveal whether the reader exhausted its 32 attempts or the full 50 ms elapsed.

The revised driver pauses for at most 1.5 ms after a read that leaves the pose timestamp unchanged. This gives another packet a chance to arrive. It rechecks pilot control, fence status and elapsed time before continuing. All attempts share the original 50 ms budget and the 32-read limit. The scanner sweep and camera frame stay fixed. A timeout reports elapsed time, read count and both time offsets. The final flight comparison keeps the earlier timeout in its own row.

## Offline ULog audit

The [read-only topic view](ulog_timeline.py) collapses adjacent equal timestamps only when **every parsed field** matches, including NaNs in the same positions. It preserves row order and the original files. Conflicting values, backward clocks and excessive gaps still fail the relevant evidence check. This rule applies only to recorded data.

Of 45 retained 5.5 failures selected for this audit, **41 have complete evidence** under the revised checks. The view excluded 38 repeated `vehicle_status` rows and five repeated `position_setpoint_triplet` rows. Ground fault cases 381 and 388 both showed release withheld, no takeoff and subsequent disarm. The original mission outcomes and campaign score are unchanged.

| Case | Evidence still incomplete |
| --- | --- |
| 168 | Equal timestamps with different `position_setpoint_triplet.current.alt` values |
| 584 | Equal timestamps with different `actuator_servos.timestamp_sample` values |
| 686 | 1.26 s gap in `vehicle_status` while armed |
| 705 | Equal timestamps with different `battery_status.remaining` values |

## Reproduce the checks

Run from the repository root with the usual test dependencies, NumPy and pyulog. The tests use simulated inputs and local sockets. They require no aircraft or running PX4.

```bash
(cd app && python3 -m unittest test_integrated_session test_flight_input test_runway_session)
(cd sitl && python3 -m unittest test_telemetry56 test_physics55 test_sensor_dropout test_faults55)
```

The [case report](telemetry56.json) includes the ULog hashes and repeat counts. Rebuilding it requires the original expanded 5.5 failure directories with `case-NNN/trial/log/*/*.ulg`. The [audit](telemetry56.py) checks each ULog against the archived SHA-256 digest. The two ground cases also require `injection.json` and `px4.log` in the trial directory. Their hashes were first recorded during this audit. The published 5.5 summaries alone cannot reproduce the analysis.

```bash
python3 sitl/telemetry56.py /path/to/expanded-5.5 > telemetry-review.json
diff -u sitl/telemetry56.json telemetry-review.json
```
