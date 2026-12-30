# How to test the flight controller

**What did the app request, what did PX4 accept, and what did the aircraft actually do?** Check all three against the same clock in every mission phase. A command acknowledgement alone cannot establish that the aircraft turned, cleared an obstacle or landed.

See the [PX4 simulator instructions and flight records](README.md) for the runs actually performed. A pass in PX4's Simulator in Hardware (SIH) model applies to that simulated aircraft and scenario. In this repository SIH runs on a computer inside PX4 software-in-the-loop, without a flight controller board.

## 1. Run the software checks

From the repository root on Linux, use the [application dependencies](../app/README.md#manual-setup-inside-the-app-folder), Node.js and a C++17 compiler. Run each group separately so a failure remains visible.

```bash
(cd app && python3 -m unittest discover -v)
(cd app && node test_exercise.js)
RAPTOR_TIMER_TEST_ROOT="$PX4_SIM" python3 -m unittest discover -s sitl -v
(cd ros2/raptor_px4 && python3 test/test_channel.py)
(cd ros2/raptor_px4 && out=$(mktemp -d) &&
    g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -O2 test/test_guidance.cpp -o "$out/check" &&
    "$out/check")
```

Set `PX4_SIM` to the [prepared and compiled PX4 source tree](../px4/README.md#build-the-landing-comparison) for the native timer test. If the variable is omitted the native test is skipped. These commands exercise application logic, data checks, simulator audits and the private bridge protocol. The [ROS 2 build and transport checks](../ros2/raptor_px4/README.md) are separate.

## 2. Repeat complete PX4 missions

Use the **wind launcher and matching simulator build** in the [simulation guide](README.md). Keep this setup isolated from aircraft. A proposed starting series is three independent starts per combination below, or **45 attempts**. This sample can reveal regressions but cannot establish field reliability. The default order is fixed for reproducibility. For an order comparison, use separate directories and vary the lists supplied to `--winds` and `--modes` between rounds. Keep the same landing point, acceptance criteria and firmware throughout a comparison.

| Mission | Wind profiles for each mission | Required demonstration |
| --- | --- | --- |
| Tracking with interruptions | Calm, head, cross, tail, gust | Acquire the synthetic bird, interrupt and reacquire tracking, steer around the first post, return and land. |
| Vertical avoidance | Same five profiles | Repeat the lateral encounter, then demonstrate opposite altitude responses to the low and high reflectors. |
| Blocked route | Same five profiles | Search until forward coverage is lost. Verify the last accepted sweep, early Return, landing and disarm. |

Head, tail and cross refer to the eastbound final. Their direction relative to the aircraft changes during turns. The [wind model](sih_wind.hpp) uses horizontal flow that fades to zero over the lowest two metres. The gust profile is deterministic. Real surface gusts, turbulence, downdrafts and wind shear need additional models or measurements.

### What to inspect in every trial

| Phase | Test and evidence | What counts as a failure |
| --- | --- | --- |
| Startup and launch | Compare [startup checks](startup_health.py), the release event, PX4 launch detection, mission mode and climb to hold. | Missing or stale sensor data, unexpected release, unconfirmed state change or launch outside the reviewed corridor. |
| Survey handover | Match the phase history in `sortie.jsonl` with PX4 vehicle status. Only ACTIVE packets count as steering requests. | Out-of-order transitions, publication outside the selected mode or a missing control interval. |
| Tracking and speed | Use the [range audit](range_report.py) to compare the requested distance with simulated truth. Inspect worst proximity, speed requests and measured response. Count interruptions and time to reacquire. | Steering on stale identity, missed reacquisition, a minimum-distance violation or a speed outside the predeclared envelope. |
| Lateral avoidance | Match [the post](lateral_exercise.py) to its scan, a lateral diversion before closest approach, a PX4 course change, flown clearance and resumption of tracking. | An unrelated AVOID, a turn only after the pass or no clearance evidence. A clear path that needed no turn leaves the diversion test unproven. |
| Vertical avoidance | Inspect [both encounters](vertical_report.py) against the logged altitude commands and the simulated trajectory. Record horizontal and vertical clearance together. | Wrong response direction, missing setpoint or entry into the padded obstacle volume. A pass with lateral clearance cannot demonstrate vertical-only escape. |
| Recovery | Verify no further survey requests after rejection, one permitted Return request and separate PX4 confirmation. Review [recovery vetoes](../app/ROUTE_RECOVERY.md). | Guidance continues, a request repeats or a rejected return is counted as a recovery. |
| Wind and landing | Check [air-relative speed](wind_report.py), [glide and flare](terrain_report.py), cross-track error, descent speed near contact, first contact, slide, final position and disarm. | Unverified wind, missing data, departure from the corridor, excessive descent speed, landing outside the stated limits or no confirmed disarm. |

Some checks require manual review, particularly actual launch clearance and aircraft-specific descent limits. Record them as **unverified** until measurements and agreed limits exist. Do not copy simulator limits to a field profile.

Save every trial directory, including failures before launch. To repeat the audit with the original logs, substitute the printed trial path below.

```bash
python3 sitl/validate.py path/to/trial --check-altitude-response
```

Report attempts, launches, completed landings and full mission passes separately for each wind and scenario. Keep aborted runs in the attempt count. Mark an unexercised maneuver as a coverage gap even if the landing was accurate. Report individual values, median and worst error alongside the mean. Compare descent speed and touchdown error together. Retain the PX4 revision, patches, app revision, test configuration, log hash and raw logs so each result can be reproduced.

## 3. Test faults independently

Run the [sensor dropout exercise](sensor_dropout.py) only against its disposable SIH build. Set `PX4_SIM` as in the build guide. These expected ground stops belong in a separate fault report.

```bash
build="$PX4_SIM/build/px4_sitl_default"
python3 sitl/sensor_dropout.py "$build" --sensor baro --instance 81
python3 sitl/sensor_dropout.py "$build" --sensor gps --instance 82
python3 sitl/sensor_dropout.py "$build" --sensor mag --instance 81
python3 sitl/sensor_dropout.py "$build" --sensor airspeed --instance 82
```

Run one process at a time. The airspeed case stops the validated feed by stopping the selector in the simulator. The other cases stop individual simulated sensors. Require evidence that the specified stream stopped after arming, the simulated release was withheld, the aircraft remained on the ground, and PX4 disarmed with a matching heartbeat. Ending the app cannot confirm disarm. The simulated release fixture cannot physically prevent someone from throwing an aircraft.

| Additional fault cases to exercise | Where to test | Evidence to require |
| --- | --- | --- |
| Bad mission or fence, pilot override, rejected mode change, packet loss | [Session](../app/runway_session.py) and [bridge](../ros2/raptor_px4/src/guidance.hpp) tests, then isolated PX4 with the real transport | Refusal or correct withdrawal of app commands, no automatic re-entry, independent confirmation of the resulting PX4 mode. |
| Ambiguous birds, frozen frames, range errors, missed scans, blind sectors | Recorded inputs through [vision](../app/bird_stream.py) and [scan processing](../app/horizon_scan.py), then a dedicated fault fixture | No stale target commands or assumed clearance in unknown sectors. Log the fault and the actual response. |
| Loss of airspeed, heading, navigation, terrain reference or companion link, low energy, obstructed return | Additional simulator fault injection, then a restrained hardware setup | Compare each transition against the configured PX4 response. Verify pilot authority, actual recovery path or abort, and final vehicle state. |

## 4. Close the gaps before field use

1. **Check the real data path.** SIH bypasses YOLO, camera calibration, the installed scanner and ROS 2 transport. Test held-out video and native scans against independent labels and surveyed distances. Run the pinned bridge, DDS agent and PX4 together. Measure delay, dropped frames and stale data under recording and inference load.
2. **Test the installed electronics.** Use a restrained hardware-in-the-loop bench with propulsion physically disconnected. Verify control directions, startup, mode changes, independent pilot takeover, loss of each link, cancellation and confirmed disarm. Resolve any unexpected armed state before proceeding.
3. **Validate the airframe separately.** Follow the [hardware and field checklist](../FIELD_VALIDATION.md). Establish measured flight limits, launch clearance, landing loads and recovery dispersion under qualified supervision. Use controlled, inanimate references before wildlife work. Keep site coordinates and wildlife recordings private.

Progress only when the evidence for the preceding stage is complete. Repeat affected checks after changing firmware, payload, camera mounting, models or site geometry.

## 5. Interpret the result before changing any limits

In [the 5.3 attempts](README.md#all-53-attempts), host scheduling and measurement gaps affected some results. The application tests use simulated serial ports. Under competing simulation load, a firmware readback test timed out and a scanner rejoin test saw changing telemetry. Both passed on a fresh full run with unchanged assertions. Keep timing faults visible. Run campaign processes sequentially on an isolated host, then introduce load deliberately as a separate test.

- Compare airspeed at the last accepted request with the independently logged speed near withdrawal. A positive margin at the previous request does not prove that the following sample stayed in bounds.
- Check every interruption for a fresh observation history, then check whether the guidance state explicitly returned through ACQUIRE. AVOID can take precedence in the display while a track is being rebuilt. Preserve both facts.
- Confirm the gain on a flight with adequate reference variation. If a level segment does not supply enough samples, mark the gain unverified.
- Treat a terminated PX4 process as an interrupted flight until landing and disarm can be proven. Log the full recovery separately in a subsequent fault exercise.

When the wind grid runs consistently, repeat with measured airframe dynamics and a second simulation model. Compare synchronized pose, onboard sensor estimates, command receipt, control-surface deflections, available thrust, battery state and descent through contact. Evaluate conditions beyond the current fixture independently. This includes surface wind, terrain changes, launch variability, moving objects and degraded communications.
