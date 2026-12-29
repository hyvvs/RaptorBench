# Fixed-wing PX4 software-in-the-loop test

This harness runs a local build of **PX4-Autopilot v1.17.0** with the SIH airplane dynamics (airframe 10041). It checks the hand-launch workflow using a simulated external force, one rigid obstacle and a synthetic moving bird. All coordinates, geometry, settings, dynamics, clearances and sensor evidence in this folder are test fixtures. They have no application to a field aircraft.

## Flight records

[Baseline](baseline.json) uses the PX4 v1.17.0 navigator with its normal return logic. The simulated aircraft reached the patch and disarmed after 205.84 s. It failed the corridor check. The peak deviation from the planned final line was **204.34 m**, compared with a 56 m allowance after margins. The simulator used a fixed test objective of 55 m. The range in FOLLOW was 56.84 to 58.08 m. These values describe a brief synthetic encounter only.

[Return comparison](comparison.json) used a simulation-only change in the navigator and the updated diversion preference in Raptor Bench. The peak deviation was 0.94 m. The simulated first ground sample was **65.04 m from the target**. This fails the same 35 m touchdown radius used in the baseline. A stop inside the larger landing patch and a successful disarm do not erase either failure.

[Approach and descent comparison](descent.json) used the same revised navigator with a different simulated low-height response. It passed this one mission in **196.275 s** from the start request. PX4 logged Mission, external mode 23 and Return with no logged geofence breach or failsafe. The first ground sample was **31.36 m** from the target. Another 7.96 m of ground travel was recorded. The aircraft stopped inside the patch and disarmed. The small remaining touchdown margin makes repeated testing particularly important.

The active survey lasted approximately 12 seconds. It included 10 search, 4 acquisition, 35 follow, 28 avoidance and 41 resumed follow requests. Airspeed requests during FOLLOW varied from 12.38 to 14.52 m/s. The reported range was 56.37 to 57.57 m against a 55 m goal. The validator checks for feedback and a minimum separation. A pass does not imply a specified distance accuracy. That requires an agreed error tolerance and independently measured target positions.

![Flight paths and touchdown errors plotted from PX4 logs](approaches.svg)

The upper plot uses the estimated global position in PX4 for the first two runs. The lower plot compares touchdown errors across all three runs. To check contact separately, the validator measures the first simulated ground-truth fix within 1 cm of the level SIH ground after LAND. It checks the radial error and the length of the subsequent ground path against the fixture limits. Sample spacing and the local projection affect the estimated contact location. This method cannot measure physical contact on an aircraft.

Inspecting the baseline PX4 log showed that when LAND became active, its previous point remained near the earlier return climb. It was 576.93 m from the planned tangent origin. The [PX4 RTL code](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/rtl_direct_mission_land.cpp) updated the previous point in the non-landing branch. The [loiter exit code](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/mission_block.cpp) had computed a tangent. The test experiment preserves that exit in the fixed-wing LAND transition.

The [operator alert](../app/approach_watch.py) checks available measurements after descent below the approach orbit. The audit separately evaluates the entire LAND segment in the PX4 log. A warning remains visible even if the plane stops on the patch. None of these checks can correct production firmware.

**Interrupted trials** included sensor health and telemetry timing failures and cases in which no local turn met the scan and clearance checks. Some reached AVOID and then requested takeover, including a repeat with the same nominal obstacle geometry. Synthetic timing, scan clocks and simulator scheduling were refined between runs. The logs here cover selected completed flights, not a success rate. Automatic recovery and route availability remain unresolved on the target stack.

## What runs

- PX4 runs its estimator, commander, launch detector, mission navigator, geofence, fixed-wing controls, land detector and logger. The simulator uses a fresh working directory. It has a private loopback MAVLink link and a Unix socket pair. The runner has no serial, device or remote-host input.
- The driver uploads only the generated fixture and circular fence to the local process after receiving an external-mode handshake from that process. The application reads them back. It checks the installation, performs its countdown and sends Mission start. The applied force represents release. PX4 still has to detect it, start propulsion, climb and reach the hold.
- The Python application uses the same [automatic pilot](../app/runway_link.py), [sortie](../app/runway_session.py), [survey driver](../app/integrated_session.py), [guidance](../app/local_guidance.py), [scan checks](../app/horizon_scan.py) and [C++ protocol and interlocks](../ros2/raptor_px4/src/guidance.hpp) as the integrated panel. The simulated radio feeds the manual input topic. An in-process, simulator-only uORB adapter registers the external mode and publishes requested setpoints when active.
- Synthetic stereo positions enter the driver downstream of the detector. The synthetic scan has idealised rays around the aircraft and a point obstacle. Neither represents actual sensor performance. The controller does not receive a precomputed bird route. It gets measurements relative to the simulated plane's evolving pose.
- The controller and simulator use PX4 time. A shared test clock keeps simulation time from advancing indefinitely while Python is descheduled. This exercises logic and timeouts in simulation time. It does not benchmark real-time latency.
- The timer triggers Return. The controller requires a landed and disarmed observation on the test patch. The separate validator checks ordered phases and guidance states, the recorded trajectory, and the PX4 ULog for the active modes and failsafe flags.

This test omits the Tk operator, live YOLO imagery, real scanner driver, ROS 2 transport, DDS discovery, hardware, a second camera, wind, payload effects, actual throwing mechanics and the real landing surface. The SIH airplane uses simplified ground contact. See [field validation](../FIELD_VALIDATION.md).

## Reproduce on Linux

Use a dedicated **disposable** PX4 source checkout and an isolated machine without flight equipment or other PX4 instances. The preparation step changes only the simulator module and its CMake file in that checkout, preserving .orig copies. Keep it separate from flight firmware. The C++ test fixture rejects non-SITL targets.

Install the [PX4 build prerequisites](https://docs.px4.io/v1.17/en/dev_setup/dev_env_linux_ubuntu) and the [application requirements](../app/requirements.txt) including pyulog. From Raptor Bench's repository root, with the appropriate Python environment active, run

```bash
git clone --branch v1.17.0 --depth 1 --recurse-submodules https://github.com/PX4/PX4-Autopilot.git ../px4-rb-sim
python3 sitl/prepare.py ../px4-rb-sim
make -C ../px4-rb-sim px4_sitl_default
python3 sitl/mission.py ../px4-rb-sim/build/px4_sitl_default
```

The runner launches PX4 as its own child and sends the selected SIH startup commands through PX4's console. It does not require the PX4 daemon command socket. It records each run in a new local trial directory and exits nonzero on any stopped or incomplete test. Keep that folder to review the inputs and results.

| File | Meaning |
| --- | --- |
| fixture.plan | Invented site and five-item PX4 mission |
| px4.log and log/*/*.ulg | PX4 process output and onboard measurements |
| sortie.jsonl | Raptor Bench transitions, measurements and requests. Only ACTIVE rows are flight requests. |
| trace.json | Periodic aircraft telemetry in local metres |
| result.json | Summary with a validation outcome. An approach, touchdown or slide failure still writes this file and exits nonzero. |
| approach.csv | Cross-track and along-track position of each recorded PX4 global estimate from selection of LAND |

Recheck a finished run with `python3 sitl/validate.py path/to/trial`. A successful run demonstrates the specific inputs exercised. It does not predict field performance. Retain failures, including cases with no acceptable turn or insufficient scan evidence.


## Compare the final approach

Use a second disposable simulator source checkout on the same tag. Repeat the preparation steps above, then apply the optional test change before building. Use separate build folders for baseline and experiment. The comparison script checks the exact navigator source hash and adds a build guard against non-SITL targets. This experiment is separate from the flight controller installation.

```bash
python3 sitl/prepare.py ../px4-rb-comparison
python3 sitl/compare_return.py ../px4-rb-comparison
make -C ../px4-rb-comparison px4_sitl_default
python3 sitl/mission.py ../px4-rb-comparison/build/px4_sitl_default
python3 sitl/mission.py ../px4-rb-comparison/build/px4_sitl_default --descent-test
python3 sitl/plot.py path/to/baseline-trial path/to/comparison-trial path/to/descent-trial > approaches.svg
python3 -m unittest discover -s sitl -v
```

The optional descent fixture changes only the SIH low-height altitude response parameter and the requested simulation speed. An earlier trial with a separate height-rate feedforward change had a flight envelope violation. The final descent fixture omits that change. The same survey limits, recovery patch and validation thresholds are used throughout the three flight records.

The trial folders contain raw logs. The recorded summaries include hashes of the corresponding ULogs. For this build the PX4 source was obtained as versioned source archives, the build used a local copy of the Micro CDR dependency, and simulator-only daemon and lock paths were relocated to a writable directory. The baseline was captured before adding the desktop alert and with the earlier simulator pacing. Runs vary with estimator noise and host scheduling.
