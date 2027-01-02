# Timing checks in 6.1

[6.0 results](RESULTS60.md) · [Retained diagnostic data](diagnose_timing61.json) · [Log reader](diagnose_timing61.py) · [Earlier review](TELEMETRY60.md)

The four timing failures in the 6.0 campaign happened at different stages. Two stopped a mission. Two stopped the evidence review after the aircraft had landed. The new code keeps all four failure conditions and deadlines. A successful replay cannot establish that an intermittent fault has gone away.

## Changes to the live checks

**Case 91.** The controller sent four priming requests. The last was at 44.980 s. The next telemetry review took 25 ms against its 20 ms deadline. It withheld the request. The recorded time was in the review, with no measured ticks in read or decode. These simulated ticks cannot distinguish CPU work from host scheduling delay.

The [area guard](../app/area_guard.py) now reuses the last calculated geometric clearance only for exactly the same coordinates and immutable area. The [pilot link](../app/flight_input.py) shares that result. The margin still grows with the age of the position. The file hash, GPS health, fence health, receipt clocks and intervening packets remain separate checks. An excursion and return in a single read invalidate the review.

**Case 769.** The pilot link rejected missing or stale global position after launch. The last displayed boot time was 22.205 s. In the inclusive 350 ms window starting at that time, the PX4 log contains 36 global positions spaced 10 ms apart. This establishes that the estimator published positions. It does not show when MAVLink transmitted them or when the host received them.

The [packet reader](../app/survey_link.py) now uses integer nanoseconds for freshness. For example, subtracting 22.205 from 22.555 in floating point gives 0.3500000000000014. That can incorrectly reject an observation at exactly 350 ms. The test accepts the boundary, rejects a one-nanosecond overrun and rejects a receipt clock reversal. A late reading now reports its age and limit. The earlier failure record lacks the individual receipt times needed to prove that rounding caused it.

## Simulator scheduling

During priming, the [SIH fixture](sih_fixture.hpp) permits the simulator clock to lead the host acknowledgement by 40 ms. Once active it permits 10 ms. The [simulator host](mission.py) now grants only 10 ms of new lead during the MISSION phase of priming, including the climb and the survey hold. It does so by reserving 30 ms of the 40 ms scheduling window in the acknowledgement. It never retracts an outstanding grant. The 5 ms simulator tick is published before the native scheduling check, so the first tick beyond the grant is visible too. Native scheduling resumes on READY. No additional grant is made while draining a buffered read.

This change applies only to the local software-in-the-loop process. The PX4 clock, all measured timestamps, simulated speed factor, telemetry rates, controller deadlines and scoring thresholds stay unchanged. The controller reads the real simulated clock throughout the review. The handoff reduces how far the simulator can advance during an individual host scheduling pause. It does not prevent missing packets or change the scheduling of a physical autopilot.

## Post-flight evidence

**Case 797.** At 103.235 s two PX4 position setpoint records specify altitudes of 529.979065 and 534.502808 m. The [reader](ulog_timeline.py) retains the conflict and reports both values. It cannot determine which was active at that instant. Only identical repeats across all fields can be collapsed.

**Case 848.** There were 594 ordered validated airspeed samples from the required source. A gap of 435 ms between 88.235 and 88.670 s exceeded the 350 ms limit. The log contains nine raw pitot records inside this interval, spaced 50 ms apart. Raw speed does not replace a missing validated sample. The [speed audit](speed_audit.py) now states the gap boundaries, count of non-increasing timestamps, non-finite readings and alternative sources. Neither of these two post-flight changes corrects a missing or conflicting PX4 publication.

All four retained logs had zero reported ULog dropouts. The log reader checks the flight IDs and the original log and command stream fingerprints against the 6.0 archive before processing the measurements.

## Reproduction

From the repository root in the simulator Python environment, the following commands test the checks without starting PX4.

```bash
(cd app && python3 -m unittest test_timing61 test_area_guard test_survey_link test_flight_input test_runway_session test_integrated_session test_watchdog58 test_survey_pace test_survey_protection)
(cd sitl && python3 -m unittest test_telemetry61 test_telemetry60 test_telemetry56 test_deadline58 test_speed_audit test_startup_health test_sensor_dropout test_terrain_report test_campaign60)
python3 sitl/campaign60.py
```

With the original retained 6.0 run directory in `OUT60`, regenerate the four diagnostics. The public compact records alone cannot reconstruct these raw streams.

```bash
python3 sitl/diagnose_timing61.py "$OUT60" | cmp - sitl/diagnose_timing61.json
```
