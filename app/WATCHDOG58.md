# PX4 survey timing watchdog

During the survey, a delayed packet can arrive just now while describing an older aircraft state. [The watchdog](flight_health.py) checks for that delay before each guidance transmission, from initial priming through the active survey. It cannot issue commands. A stop latches for the life of that [survey driver](integrated_session.py). Later healthy samples cannot restart a stopped session.

The existing flight-input checks still inspect each decoded packet. The watchdog checks the latest samples together again immediately before dispatch. It uses the same [required MAVLink topics and age limits](flight_input.py), the oldest sensor evidence, bridge status and previous transmission. It also checks sequence continuity, time reversal and missing observations.

For attitude and position separately, it measures the difference between host receipt time and the PX4 boot timestamp. The smallest difference observed in that survey provides the reference. Any increase counts as extra age. For example, a 30 ms old receipt with 330 ms of extra delay has a minimum apparent age of 360 ms and fails a 350 ms budget. A shorter configured response budget still applies. This estimate cannot measure a delay already present from the first packet. Clock drift may also appear as extra delay.

## Read the evidence

Each successfully sent row in the guidance log includes `health.watchdog`.

| Field | Meaning |
| --- | --- |
| `state` | `within` when every reviewed age is below 80% of its budget, or `tight` if any reaches that level. The 80% indicator is advisory. |
| `limiting`, `margin_ms` | Stream with the least time remaining, and its remaining milliseconds at review. |
| `tight` | All streams at or above the advisory threshold. |
| `extra_delay_ms` | Additional position and attitude delay relative to their own best samples. |

A failed watchdog check records `watchdog_fault` without a transmitted sequence number. The session stops. Other guards may stop the session earlier, before this review runs. No new recovery request follows from this watchdog alone. An application unable to run cannot diagnose itself. The separate bridge timeout, PX4 loss handling and independent pilot control remain necessary.

Run from the repository root with the usual test dependencies.

```bash
python3 app/watchdog58.py /path/to/guidance.jsonl
(cd app && python3 -m unittest test_watchdog58 test_integrated_session test_flight_input)
```

The [offline summary](watchdog58.py) counts sent requests, active requests, missing reports and tight timing reviews. It omits coordinates and free-text failure details. A missing or older report contributes no observed margin. Zero watchdog stops does not prove that the mission completed or that PX4 accepted a request. Timing evidence describes the host-side checks. Measuring the full delivery path requires the actual computer, links, sensors and controller.

The [tests](test_watchdog58.py) inject delayed, missing and contradictory samples, clock changes, stale bridge status, broken output sequences and transient low margins. Local socket tests check that a fault sends no packet even after the readings recover.

## Seeded component checks

The [fault grid](../sitl/fault_grid58.py) runs deterministic software checks using the production modules. An integer seed chooses a scenario and generates timings, geometry or both. Each case checks an expected result. The tests include successful controls as well as situations that require rejection. A veto from the wrong check, a premature rejection or an exception cannot earn a pass.

| Group | Scenarios | What is exercised |
| --- | ---: | --- |
| Sensor | 15 | Supported and blind sectors, tagged contacts, null echoes, interrupted and stale scans, clock replay, source changes, stable motion fits, uncertain stereo depth, ambiguous and switched individuals, camera timing and pose alignment |
| Recovery | 13 | Genuine exhaustion of the local turn search with a rear-only scan, followed by separate Return screening. Cases include a clear review, updated search frame, retained obstacles, conflicting or unresolved bird motion, a changed scan, new detection, expired evidence, insufficient altitude, course movement, pilot takeover and bridge disconnection |
| Telemetry | 12 | Steady traffic and transient timing changes, accumulating position and attitude latency, a frozen source, missing and expired topics, missed guidance and bridge deadlines, an invalid output sequence, stale sensor evidence and clock reversal |

The recovery checks exercise the planner, independent route review and in-memory bridge responses. No Return command is sent. The sensor checks use generated point clouds and synthetic camera measurements. There is no image inference or actual sensor input. The telemetry checks use simulated source and receipt times. None of these component checks starts a PX4 process. Flight simulation and hardware testing require separate evidence.

```bash
(cd sitl && python3 -m unittest test_fault_grid58)
```
