# Why did some simulated flights fall behind?

The aircraft frequently received a high speed request, commanded nearly full motor output and still fell behind. **In the twelve passing flights with more than 10 m of mean absolute distance error, the simulated motor command reached at least 99% at 2,444 of 2,777 sampled instants during sustained shortfalls.** The aircraft also lost considerably more height in this group. A stronger distance correction alone has little room to increase an already saturated motor command.

[Audit code](thrust57.py) · [Per-flight measurements](thrust57.json) · [Original comparison](RESULTS56.md)

## Which flights were used?

This is a new analysis of the retained **5.6 B** run, identified as `follow56b` in [comparison56.json](comparison56.json). All 38 attempt records, ULog and active command trace hashes were checked against that archive. The three failures, 662, 711 and 830, remain in the output with their observed data. Only the 35 passes had verified distance errors for comparison. The final 5.6 D run used compact storage, and its passing ULogs were unavailable. For example, 653 passed in B and failed in D. No new PX4 flights or changes to the earlier scores are involved.

## Measurements

| Measurement | Mean flight error over 10 m | At most 10 m |
| --- | ---: | ---: |
| Passing flights | 12 | 23 |
| Total sustained shortfall time | 555.95 s | 214.625 s |
| Aligned samples during shortfalls | 2,777 | 1,073 |
| Companion speed request | 18.53 m/s | 17.07 m/s |
| PX4 energy controller speed target | 18.46 m/s | 17.06 m/s |
| Calibrated airspeed | 13.58 m/s | 13.44 m/s |
| Mean absolute request-to-target difference | 0.18 m/s | 0.11 m/s |
| Mean absolute target-to-measurement difference | 4.88 m/s | 3.62 m/s |
| Energy controller throttle at least 99% | 2,445 / 2,777 | 577 / 1,073 |
| Motor command at least 99% | 2,444 / 2,777 | 577 / 1,073 |
| Average largest drop below the starting height during active guidance | 17.87 m | 3.16 m |

Speed and command metrics pool the samples inside sustained shortfalls. Height uses the first active pose minus the lowest recorded active pose, with one vote per flight. It includes both requested and unrequested descents. Across all 35 passes, the Pearson correlation of flight distance error with the fraction of all active samples at high motor command was 0.927. Its correlation with height drop was 0.916. Both are exploratory associations. The sample was selected for development, scenarios differ in duration, and wind, aircraft settings and bird motion can all affect these results.

The fixture uses the generic PX4 SIH fixed wing. [Mission settings](mission.py) specify 12.5 m/s trim airspeed with a 90% trim throttle setting. The simulated bird initially travels at about 12.6 m/s relative to the ground. Headwinds can therefore leave little extra speed for closing a gap. These records show normalized controller requests. They cannot establish actual thrust, motor current or the performance of a future V-tail aircraft.

## How to verify

1. The [observation timing rule](../app/observation_time.py) requires FOLLOW, a reported distance more than 5 m beyond the 55 m goal and a requested speed at least 2 m/s above the measured speed. Both endpoints must qualify for at least two continuous seconds. An uncertain view or a gap of 250 ms breaks the run.
2. Within the first and last active sends, the audit uses the PX4 TECS timestamps, typically 5 Hz. It takes the latest prior or simultaneous active request, `actuator_motors.control[0]` and `airspeed_validated.calibrated_airspeed_m_s`. No value can be more than 150 ms old. A TECS gap over 300 ms, conflicting simultaneous fields, missing data or invalid values fail the audit. Equivalent airspeed targets and calibrated airspeed measurements are different quantities. The reported difference includes timing and measurement effects.
3. Sample counts use the same aligned instants. A high sample means a normalized command of at least 0.99. These counts do not measure continuous saturation time. Flights without a shortfall contribute no speed samples and retain null shortfall means.

From the repository root, the tests check the archived case identities, summaries and timing rules without raw data. Rebuilding the exact measurements requires the original expanded B directory, NumPy and pyulog.

```bash
python3 -m unittest discover -s sitl -p test_thrust57.py
python3 sitl/thrust57.py /path/to/follow56b > audit.json
diff -u sitl/thrust57.json audit.json
```

For another compatible flight-only sweep, retain all raw logs, use the same airframe signal mapping and run `python3 sitl/thrust57.py /path/to/new-sweep --independent`. Each case needs its own ULog, scenario, command trace and sweep record with matching hashes. This separate mode verifies local evidence and a consistent PX4 binary without assigning the new data to B.
