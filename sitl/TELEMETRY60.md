# Telemetry timing and recorded evidence

The [5.9 study](RESULTS59.md#failed-checks-and-landing) recorded two pose alignment timeouts, three invalid local position clocks, four conflicting PX4 timestamps and one interruption of air data around arming. Compact logs from that campaign cannot show which samples caused each error. The changes below address reproducible timing problems and preserve the failure of unresolved checks.

## Live pose alignment

The [survey driver](../app/integrated_session.py) still waits at most 50 ms across 32 reads. If a read stalls with the same pose, the driver subtracts the time already blocked from its 1.5 ms pause. A blocking read that took at least 1.5 ms no longer incurs a second wait. Integer nanosecond comparisons include a reading exactly at 50 ms, reject a one-nanosecond overrun and stop on a clock reversal. A fresh measurement is still required. No guidance is sent during the wait.

The [simulator](mission.py) requests both position and attitude at 50 Hz on the local MAVLink connection, up from 30 Hz. At startup the simulator host checks the registration and telemetry every 4 ms of host time. The previous 25 ms pause could overrun the 40 ms simulated lockstep window during accelerated runs. These are simulator transport settings. They do not configure a physical autopilot.

## Evidence review

The [arming sensor check](startup_health.py) and [terrain reconstruction](terrain_report.py) use the [same topic reader](ulog_timeline.py) as the physics replay. All parsed fields of adjacent rows with equal publication times must match, even fields that do not enter the calculation. One repeated row cannot extend coverage or bridge a gap. The arming review checks all samples in its original inclusive window. The terrain audit checks each estimator and truth timeline in full. Reversals fail before any window selection. Errors now include the conflicting publication time or the maximum gap across arming.

The reader still rejected four retained, hash-verified examples during offline review. Three show two distinct Return loiter altitudes in a single PX4 tick. Another shows different servo sample times and values during boot. Accepting either value would discard the conflict.

| Earlier campaign | Case | Topic | Publication time (s) | Conflicting field |
| --- | ---: | --- | ---: | --- |
| 5.5 | 168 | position_setpoint_triplet | 74.510 | current.alt |
| 5.5 | 584 | actuator_servos | 0.200 | timestamp_sample |
| 5.6 A | 246 | position_setpoint_triplet | 74.425 | current.alt |
| 5.6 D | 653 | position_setpoint_triplet | 105.705 | current.alt |

These are historical examples. They do not identify the cause of an individual 5.9 failure. Reproduce the timing and duplicate tests with the simulator Python environment.

```bash
(cd app && python3 -m unittest test_integrated_session)
(cd sitl && python3 -m unittest test_telemetry60 test_telemetry56 test_startup_health test_sensor_dropout test_terrain_report)
```

## Findings in the new campaign

Case 91 measured a 25 ms telemetry review against its 20 ms budget. It withheld transmission. This check is separate from the 50 ms camera and scan alignment wait. Case 769 failed the 350 ms global position freshness check while waiting for the survey anchor after launch. These results identify the checks that stopped each mission. The available measurements cannot distinguish all transport, scheduling and simulator timing effects.

In case 797, two records of the PX4 `position_setpoint_triplet` topic at 103.235 s had different `current.alt` values of 529.979 and 534.503 m. Both had `current.type` equal to 2. The aircraft landed and disarmed. The independent replay rejected this flight because the setpoint at that time was ambiguous. The [campaign records](records60/results60.csv) retain the failure.

Case 848 landed and disarmed but had a 435 ms gap in validated airspeed during the survey. The [speed audit](speed_audit.py) requires gaps of at most 350 ms. All 594 recorded samples used the required source and increased in time. Their calibrated speeds ranged from 10.596 to 13.680 m/s. Those measurements cannot establish airspeed during the missing interval.
