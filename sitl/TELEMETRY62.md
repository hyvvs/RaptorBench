# Timing and sensor checks in 6.2

The [6.1 campaign](RESULTS61.md) recorded ten timing and sensor failures. The remaining two failures followed visual loss. We compared the [failure records](failures61.json) with the SHA-256 identifiers of the original PX4 logs. None of the ten logs reported a ULog dropout. This cannot rule out delays before a message reaches the recorder.

## Changes

**Simulator scheduling.** The [SIH launcher](mission.py) can assign each PX4 child and its worker threads to a single logical CPU. Set `RAPTOR_SIM_AFFINITY=1` in the launching environment to enable the option. The default is off. The launcher selects the CPU at index `instance % len(allowed)` in the sorted list of CPUs allowed for that thread. It restores the launching thread's mask immediately after spawning the child. For example, on nine CPUs, instances 18–26 and 36–44 each distribute evenly. More children than CPUs share those CPUs. The assignment can reduce thread migration and uneven competition across PX4 modules. It cannot reserve a core, guarantee timely execution or eliminate all timestamp conflicts.

**Ground review.** The host keeps the 10 ms advance allowance used during the climb across all PRIMING states, including WAIT and GROUND. Previously the ground allowance could be 40 ms. The SIH child still publishes each 5 ms tick before checking its allowance. Already issued grants remain valid. READY restores native scheduling. The PX4 clock, nominal speed factors, measured timestamps and message frequencies are unchanged. This scheduling rule applies only to the local simulator.

**Launch stop diagnosis.** During a hand launch, an armed PX4 critical heartbeat can arrive with a [native bridge](../ros2/raptor_px4/src/guidance.hpp) stop. The [pilot link](../app/runway_link.py) now checks the nonblocking bridge queue before issuing a generic state error in that situation. If a STOP is already queued, the pilot sees its actual reason. A healthy or silent bridge still leaves the critical heartbeat as a hard failure. The check neither waits for the bridge nor retries launch. The [negative sensor test](sensor_dropout.py) still requires its original evidence, including stale data on the injected stream, healthy independent streams, a withheld release, no movement and automatic disarm.

## What the original recordings show

| 6.1 case | Finding | Implication |
| --- | --- | --- |
| 207, 744 | Global position was 355 ms old at the receiving end. Both PX4 logs show a maximum publication gap of 10 ms for global position and 5 ms for attitude. | The 350 ms limit was exceeded by one tick. The logs cannot establish when MAVLink transmitted or delivered those messages. |
| 883 | The pose still lagged the scan by 186 ms and the camera by 135 ms after a 50 ms wait. The same 10 ms and 5 ms publication gaps apply. | Timely publication alone cannot demonstrate that the controller had a current pose. |
| 301 | The validated airspeed gap was 510 ms, from 59.935 to 60.445 s. Ten raw airspeed records were inside the gap. | The validated source remains mandatory. |
| 319 | The air data stream had a 420 ms gap from 12.555 to 12.975 s. The raw barometer stream also had no samples inside that interval. | Repeating the last pressure cannot demonstrate continuity. |
| 390 | During the barometer outage test, magnetometer publications stopped between 15.170 and 16.195 s. There were no raw magnetometer records inside that gap. The arming review measured 530 ms inside its own window. | A second missing stream invalidates the intended single-fault experiment. |
| 365 | During GPS dropout, PX4 set its failsafe flag from 18.020 to 20.830 s. The pilot link rejected an unexpected state. The vehicle remained landed and disarmed at 25.280 s. | A native STOP and a critical heartbeat are both possible. The old recording does not establish their arrival order. |
| 650 | At 0.280 s, two local position messages carried different sample times of 0.265 and 0.280 s. The conflict recurred at 0.345 s. | The post-flight review still rejects contradictory measurements, including startup. |
| 773 | Two position triplets at 102.320 s gave different altitudes of 528.493 and 534.345 m. | The record cannot establish a unique altitude setpoint at that tick. |
| 809 | Two validated airspeed records at 95.435 s had different estimated ground speed minus wind and filtered throttle fields. | They are distinct records. The strict airspeed ordering check remains in force. |

We retained every original failure. A clean rerun of an intermittent case cannot establish a permanent fix. The scheduler changes affect the conditions in which the software executes. They provide no timing guarantee for physical hardware.

## Run the checks

These tests exercise scheduling, clock handoff, launch stop precedence, startup health and evidence review without launching PX4.

```bash
(cd sitl && python3 -m unittest test_telemetry62 test_telemetry61 test_telemetry60 test_faults55 test_sensor_dropout test_startup_health test_terrain_report test_speed_audit)
(cd app && python3 -m unittest test_timing61 test_field_plan test_runway_session test_hand_launch)
```

With the original retained 6.1 flight folders in `OUT61`, the following verifies the ULog identifiers and prints the underlying gaps and repeat fields. The public compact records do not contain the raw streams.

```bash
cd sitl
python3 - "$OUT61" <<'PY'
from pathlib import Path
import sys
import numpy as np
from pyulog import ULog
from campaign61 import check, digest, read

root = Path(sys.argv[1]) / 'expanded'
records = read(Path('failures61.json'))
for case in (207, 744, 883, 301, 319, 390, 365, 650, 773, 809):
    path, = (root / f'case-{case:03d}/trial/log').glob('*/*.ulg')
    check(digest(path) == records[str(case)]['ulog_sha256'], 'Wrong log')
    log = ULog(str(path))
    print(case, len(log.dropouts), 'dropouts')
    def data(name):
        return log.get_dataset(name).data
    def times(name):
        return data(name)['timestamp'].astype(np.int64)
    if case in (207, 744, 883):
        for topic in ('vehicle_global_position', 'vehicle_attitude'):
            print(topic, np.diff(times(topic)).max(), 'us max')
    elif case in (301, 319, 390):
        topic, raw = {301: ('airspeed_validated', 'airspeed'),
                      319: ('vehicle_air_data', 'sensor_baro'),
                      390: ('vehicle_magnetometer', 'sensor_mag')}[case]
        t, r = times(topic), times(raw)
        for i in np.flatnonzero(np.diff(t) > 350000):
            print(topic, t[i], t[i+1], ((t[i] < r) & (r < t[i+1])).sum(), 'raw samples')
    elif case == 365:
        state = data('vehicle_status')
        for field in ('failsafe', 'arming_state'):
            indices = np.flatnonzero(np.diff(state[field]) != 0) + 1
            print(field, state['timestamp'][indices], state[field][indices])
    else:
        topic = {650: 'vehicle_local_position', 773: 'position_setpoint_triplet',
                 809: 'airspeed_validated'}[case]
        t = times(topic)
        for i in np.flatnonzero(np.diff(t) == 0):
            print(topic, t[i], {k: (v[i], v[i+1]) for k, v in data(topic).items()
                                if not np.array_equal(v[i], v[i+1], equal_nan=True)})
PY
```
