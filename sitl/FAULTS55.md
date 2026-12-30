# Ground fault tests

The 175 seeded cases run in a private PX4 software-in-the-loop process for each trial. Every case performs the normal ground review, including the fence, mission readback, startup checks and log growth check. The tests use the same launch countdown as the application.

| Group | Cases | What changes | Required outcome |
|---|---:|---|---|
| Sensor | 75 | Stop one simulated barometer, magnetometer, airspeed selector or GPS publisher after the first armed heartbeat | PX4 withholds release and disarms on the preflight timer |
| Power | 50 | Change one decoded companion input reporting charge, a fault flag, voltage, the return threshold or time remaining | The application rejects the countdown for the exact expected reason before issuing a launch request |
| Link | 50 | Stop one actual PX4 MAVLink stream for heartbeat, landed state, system status, battery or home | The application rejects that specific stale stream while still receiving fresh position data |

The sensor cases vary the delay from 0.005 to 1.515 simulated seconds, subject to polling resolution. They audit the individual stream loss and healthy companion streams, exactly one withheld release, the arming and automatic disarm reasons, the disarmed heartbeat and absence of movement. See `sensor_dropout.py` for the acceptance checks. Its separate command-line defaults are unchanged.

The power and link cases schedule the change within the first 1.19 seconds of the five-second countdown. Power tests use the next matching decoded packet. The original packet must validate before one field is changed at the companion input. PX4 and its logger receive no altered packet. Link tests pause the named stream in the local child while its other streams remain active. Timing is in PX4 simulation seconds. A missing veto, a different error or reaching the launch call fails the trial.

The record includes the fault, timing and ULog SHA-256. For power and link cases, `veto.json` contains the live rejection and the independent ground evidence. The log must span the injection and rejection, show preflight checks passing before injection, continuous disarmed and landed state, no release marker, no recorded launch, mode or arm command, and negligible ground-truth motion. The compact campaign option deletes raw logs after the audit. Keep full trials for independent reanalysis.

These tests measure response to loss of a simulated sensor, invalid companion battery data and individual telemetry outages on the ground. They provide no estimate of real battery endurance, radio coverage or airborne fault recovery.

Run the fixture tests from `sitl` with `python3 -m unittest test_faults55 test_sensor_dropout`. To exercise PX4 with the matching patched build, use `sweep55.py` with `--groups sensor power link`. Do not share an instance or trial directory between workers.
