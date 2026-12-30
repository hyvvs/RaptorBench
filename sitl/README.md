# Fixed-wing PX4 software-in-the-loop test

This harness runs a local build of **PX4-Autopilot v1.17.0** with the SIH airplane dynamics (airframe 10041). It checks the hand-launch workflow using a simulated external force, synthetic point obstacles and a synthetic moving bird. An additional search-only scenario tests early recovery. All coordinates, geometry, settings, dynamics, clearances and sensor evidence in this folder are test fixtures. They have no application to a field aircraft.

## Repeated landings in 5.2

The 5.2 comparison contains four complete flights in each of three scenarios. The same landing point, 34 m approach orbit, 35 m touchdown radius, 65 m slide limit and approach corridor were used throughout. We added a **10 m accuracy goal for first contact** to judge improvement. This is a simulator comparison threshold. It does not set field clearance.

| Series | Completed flights | Inside 10 m | Mean touchdown error | Median | Worst | Mean stop error | Worst stop |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [5.1](landing_baseline51.json) | 3 | 2 | 14.37 m | 7.68 m | 32.73 m | 23.73 m | 43.16 m |
| [5.2](landings52.json) | 12 | 12 | 2.32 m | 1.77 m | 5.94 m | 7.84 m | 12.07 m |

The four blocked-route returns, which repeat the scenario that missed by 32.73 m, landed 1.27–2.08 m from the aim point. Across all completed flights the mean signed offset along the approach was -1.21 m. Positive values indicate overshoot. Each run has its own PX4 log. These are small groups with varying estimator errors and simulator timing. They do not predict field accuracy.

![First contact and final stopped position for each flight](landings52.svg)

### Individual flights

All 12 flights completed simulated hand release, climb, hold, survey, Return, landing and disarm. The combined time from launch request through disarm was 46.9 minutes. Tracking and vertical-avoidance trials included three tracking interruptions each, with 24 reacquisitions in total. The blocked-route trials searched until they lost forward scan coverage and requested an early Return. Each flight number links to its full audit.

| Flight | Scenario | Survey (s) | Start to disarm (s) | Contact error (m) | Stop error (m) | Down at 10 cm (m/s) | Full audit |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| [1](landing52_31.json) | Tracking | 119.94 | 224.89 | 3.125 | 4.947 | 1.08 | Pass |
| [2](landing52_32.json) | Blocked route | 45.05 | 254.92 | 2.078 | 8.216 | 0.78 | Pass |
| [3](landing52_33.json) | Vertical avoidance | 119.93 | 220.37 | 5.939 | 2.769 | 1.09 | Pass |
| [4](landing52_34.json) | Tracking | 119.92 | 237.11 | 1.492 | 10.642 | 0.73 | Missed diversion |
| [5](landing52_35.json) | Blocked route | 44.98 | 254.66 | 1.273 | 8.288 | 0.77 | Pass |
| [6](landing52_36.json) | Vertical avoidance | 119.97 | 220.88 | 0.657 | 8.708 | 0.91 | Pass |
| [7](landing52_41.json) | Tracking | 119.93 | 222.76 | 1.999 | 8.386 | 0.78 | Pass |
| [8](landing52_42.json) | Blocked route | 44.98 | 256.36 | 1.269 | 8.925 | 0.82 | Pass |
| [9](landing52_44.json) | Tracking | 119.94 | 223.10 | 1.535 | 9.977 | 0.84 | Pass |
| [10](landing52_46.json) | Vertical avoidance | 119.97 | 219.63 | 4.400 | 3.426 | 1.08 | Pass |
| [11](landing52_47.json) | Vertical avoidance | 119.95 | 222.10 | 2.716 | 12.074 | 0.53 | Pass |
| [12](landing52_48.json) | Blocked route | 45.02 | 254.40 | 1.344 | 7.783 | 0.85 | Pass |

**One flight missed the obstacle test.** Flight 4 recorded a point on 65 consecutive scans. Its closest reported clearance after uncertainty was 7.99 m. The selected path stayed in FOLLOW throughout that encounter. This flight did not demonstrate an avoidance command while the obstacle was within 45 m. It remains in the landing results and fails the full mission check. The other 11 flights passed all checks. The [combined result](landings52.json) therefore has `all_within_precision=true` and `series_passed=false`.

**Two additional attempts never launched.** PX4 armed and then reported simulated barometer and magnetometer timeouts and an airspeed health fault. The harness terminated with the last telemetry still showing armed and on the ground. It did not confirm disarm in those attempts. The [startup records](incomplete52.json) include both failed attempts. We reran their scenarios with unchanged settings. The landing statistics include every completed flight and exclude the two attempts with no touchdown.

### How to read the measurements

- **First contact** is the first global SIH truth sample at or below 1 cm above the reference plane after LAND begins. Both axes count toward the error. The log samples horizontal position about every 0.1 s, so the apparent precision of the arithmetic exceeds the available contact resolution. The individual coordinates in the series file support comparison with the earlier audit.
- **Stop error** is the horizontal distance to the aim point at the final stable position. The series checks for a stable height and speeds at or below 0.5 m/s throughout the last half second. The SIH fixed-wing ground model can arrest descent below its nominal plane without snapping altitude back to zero. In 3 flights the stopped height was more than 1 cm below that plane. The deepest logged excursion was 0.160 m. The reports flag this separately. The simulated slide and stop cannot establish real surface performance.
- **Descent speed** uses local truth velocities interpolated at 10 cm above the plane, before ground contact can zero the vertical velocity. The mean increased from 0.78 to 0.86 m/s and the maximum from 0.91 to 1.09 m/s. Closer touchdowns do not demonstrate softer landings. Impact forces, structural limits and propeller clearance remain unmeasured.
- **Guidance verification** used only logged controller and estimator signals to reconstruct the requested glide. Each run preserved the 0.30 height-rate feedforward and had about 0.42 m maximum correction. The largest per-flight mean absolute difference between the reconstructed corrected path and the logged pre-flare height requests was 0.0008 m. This checks which path the controller requested. Measuring actual altitude accuracy requires a separate height reference.

The simulator used real PX4 fixed-wing control code in a local software-in-the-loop process. The aircraft model, downward sensor, camera observations, bird motion, obstacles and launch were synthetic. It used the native uORB fixture, a flat ground plane and no imposed wind. These runs did not exercise the physical aircraft, actual camera and range hardware, ROS 2 transport, gusts, slopes or loss of downward range.

### Development record

We compared the same three mission types flown for 5.1. The original blocked-route flight touched down 32.732 m from the aim point and stopped 43.156 m away. Its [reconstructed glide](terrain_baseline51.json) showed a LAND reference 1.83 m above the SIH surface. The flare started 26.71 m beyond the target. An accurate lateral path could still leave the aircraft too high at the planned contact point.

Two earlier experiments were rejected before the repeat series.

- Raising height-rate feedforward from 0.3 to 1 throughout the flight did not produce usable missions. One attempt failed a sensor health check at startup, two failed a flight envelope check and one left the screened altitude band. Those checks cannot establish the cause of each failure.
- Applying full feedforward only on final caused [six severe undershoots](rejected_gain52.json), 199.39 to 347.96 m short. All six failed the landing checks. Neither gain change is included in the tested version.

The final build keeps the original gains. [The PX4 change](../px4/README.md#terrain-relative-final) uses the simulated downward range on the straight glide and gradually lowers the requested path to compensate for descent lag. The maximum correction allowed is 0.5 m. The [terrain audit](terrain_report.py) compares PX4's recorded height requests with three predictions covering the original waypoint reference, the terrain reference alone and the corrected glide. The [controller audit](glide_feedback.py) reconstructs the height-rate gain from logged altitude, reference and rate signals during the survey and on final.

### Repeating the landing tests

Build the [three-patch simulator](../px4/README.md#build-the-landing-comparison) first. Run the following as a Bash script from the repository root with `PX4_SIM` set as in the build instructions. The following commands run the flights sequentially in separate trial folders. Keep all attempts, including failed ones.

```bash
set -eo pipefail
status=0
build="$PX4_SIM/build/px4_sitl_default"
common=(--tight-descent-test --higher-approach --precision)
records=$(mktemp -d)
trials=()
run_sih() {
    local record="$records/run-${#trials[@]}.log"
    python3 -u sitl/mission.py "$build" "${common[@]}" "$@" | tee "$record" || status=1
    trials+=("$(head -n 1 "$record")")
}
for repeat in 1 2 3 4
do
    run_sih --weak-track --survey-seconds 120
    run_sih --blocked-return
    run_sih --vertical-test
done
python3 sitl/landing_series.py --repeated "${trials[@]}" > "$records/landings.json" || status=1
python3 sitl/landing_plot.py sitl/landing_baseline51.json "$records/landings.json" > "$records/landings.svg"
echo "$records"
exit "$status"
```

Each mission writes a fresh PX4 ULog, flight trace, survey record and audit in the directory printed on its first line. To recheck a trial, run `python3 sitl/validate.py path/to/trial --check-altitude-response`. [The series check](landing_series.py) rejects duplicated logs, incomplete flights, changed reference criteria and missing repeats. A touchdown beyond 10 m or a missing avoidance demonstration returns a nonzero exit status, even when the flight passes the original landing checks. A complete flight missing only the avoidance demonstration still contributes its touchdown and stop measurements. A run that never flew has no landing and prevents the series from being calculated. Keep the failed record and rerun that scenario separately before compiling the completed-flight comparison. The repository includes the audit reports and log hashes. Generate new raw logs locally to repeat the checks. The recorded test used staggered, isolated simulator instances. Scheduling, simulated sensor errors and trajectories vary between runs.


## Extended PX4 flights for 5.1

The two matched missions used a 120-second survey, a 55 m distance setting and a 12 m minimum in this synthetic fixture. The bird followed an analytic turn with vertical motion. The camera reported ambiguity at 2.2, 45 and 86 seconds. The scanner included a stationary point at five seconds. Each mission started with simulated hand release. The return and landing checks retained the 35 m touchdown radius, 65 m slide limit and original approach corridor. All these flights used the [two PX4 candidate changes](../px4/README.md), 34 m approach orbit and low-height scale of 0.2.

| Flight audit | Active survey | Start through disarm | Camera mean error | SIH mean error | Touchdown error | Checks |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| [5.0 baseline](baseline51.json) | 119.95 s | 221.35 s | 2.512 m | 2.199 m | 7.32 m | Pass |
| [5.1 matched](matched51.json) | 119.94 s | 234.90 s | 1.575 m | 1.359 m | 7.68 m | Pass |
| [5.1 vertical](vertical51.json) | 119.94 s | 234.12 s | 1.367 m | 1.073 m | 2.68 m | Pass |
| [5.1 blocked route](blocked51.json) | 45.06 s | 259.35 s | Search only | Search only | 32.73 m | Pass |

Survey times run from first ACTIVE send to Return request. Start times begin at the launch request. The speed and trajectory limits here belong to the simulator configuration.

**What the errors mean** · The [range audit](range_report.py) compares the selected distance with each available FOLLOW sample. The camera column uses the synthetic observation derived from the navigation estimate. The SIH column uses the trajectory of the synthetic bird and independently logged simulator aircraft position at that instant. The comparison flight used the original [5.0 controller](https://github.com/hyvvs/RaptorBench/commit/3d547cace79f91600d464c3ad67d66533770f329) with the long fixture. Its initial path was reconstructed and checked against the recorded observations. Later runs record the synthetic target parameters directly. The audits include sample counts, errors during other states, per-third results and intervals without observations.

- The matched runs produced 1,094 and 1,119 FOLLOW requests respectively. The 95th percentile of absolute SIH error fell from 3.766 to 2.599 m. Both returned to FOLLOW within 0.935 s of each interruption. The first second of search, diversions and interruptions are excluded from the FOLLOW mean. These are individual runs with differing initial conditions and timings.
- In the vertical exercise two additional points appeared at 20 and 65 seconds, 4.5 m below and above the estimated aircraft height. The [vertical audit](vertical_report.py) matched altitude requests to PX4 setpoints and checked the aircraft’s simulated position. At closest horizontal approach the aircraft had climbed 0.917 m and descended 1.730 m respectively. It also kept 10.106 m and 9.094 m of horizontal separation. No measured sample entered both the padded 4 m horizontal and 5 m vertical limits. These passes retained lateral clearance throughout. They do not establish that the aircraft can clear an obstruction solely by climbing or descending.
- The separate search flight retained only seven rear sectors after 45 seconds. The planner rejected sweep 804, sent no further survey requests and requested Return before the 55-second survey limit. PX4 confirmed the change 0.475 s later and landed. Touchdown was 32.73 m from the aim point, only 2.27 m inside the test limit. The aircraft then slid 10.43 m. A completely blind sensor, conflicting obstacles or unresolved separation can still veto automatic recovery. See [return conditions](../app/ROUTE_RECOVERY.md).

![Three two-minute surveys showing sensor distance, changes of altitude and interruptions](extended51.svg)

### Repeating the extended flights

Build the [PX4 candidate](../px4/README.md) with the native SIH fixture and both patches. Run each command separately from the repository root. The optional `--instance` number selects a local PX4 process. Each run prints the trial directory on its first line.

```bash
build=../px4-rb-sim/build/px4_sitl_default
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --weak-track --survey-seconds 120
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --vertical-test
python3 sitl/mission.py "$build" --tight-descent-test --higher-approach --blocked-return
python3 sitl/validate.py path/to/trial --check-altitude-response
```

For a comparison, use a separate checkout with the current `sitl` directory and the original 5.0 `app` directory. Run the first command and pass `--baseline-50` to the validator when reviewing that trial. To regenerate the chart, run `python3 sitl/extended_plot.py path/to/baseline path/to/matched path/to/vertical > extended51.svg`. The point fixtures use synthetic rays. They cannot establish the true scanner coverage, real flight dynamics or the response to a wall with no lateral route.

**Development runs** · An early baseline stopped when a simulated echo kept following a receding point beyond the valid coordinate range. The fixture now stops emitting that echo at 95 m. One launch check rejected pending telemetry. Two trials stopped before completion when a previous height request lay beyond the following sweep. Normal tracking now leaves room for movement between scans. The [first vertical flight](early_vertical51.json) used the earlier height controller. It passed with a touchdown 33.4 m from the target, near the 35 m limit. The three 5.1 rows in the table use the revised controller. No earlier rejection was counted as a pass.

## Flight records for 5.0

The survey includes one burst of ambiguous camera observations around 2.2 seconds, a stationary point obstacle at five seconds and a small change of bird course and height after eight seconds. The survey segment lasts approximately 12 seconds. The other phases occupy most of each three-minute flight. The validation reads the controller log and independent PX4 ULog, including simulated ground truth for first contact.

| Flight | Orbit | Altitude response requested / logged | Mean distance error | Follow resumed after | Peak sideways error | Touchdown error | Flight checks |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [1 · Early tangent](weak50.json) | 22 m | 1.5 s / 5.0 s | 3.51 m | 0.920 s | 1.32 m | 32.64 m | Pass |
| [2 · RTL candidate](rtl50.json) | 22 m | 1.5 s / 5.0 s | 3.51 m | 0.920 s | 2.57 m | 65.55 m | Missed touchdown radius |
| [3 · Higher orbit](higher50.json) | 34 m | 1.5 s / 5.0 s | 3.71 m | 0.920 s | 1.20 m | 37.79 m | Missed touchdown radius |
| [4 · Lower scale](scale50.json) | 34 m | 1.0 s / 5.0 s | 3.32 m | 0.900 s | 1.12 m | 44.60 m | Missed touchdown radius |
| [5 · Both patches](final50.json) | 34 m | 1.0 s / 1.0 s | 3.21 m | 0.915 s | 1.89 m | 6.84 m | Pass |

Flight five recorded 118 active requests. The controller withheld a track through 4 ambiguous observations. Reported ranges during FOLLOW were 57.49–59.68 m. There were 22 avoidance requests with the point obstacle in range. The time from the start request to observed landing and disarm was 196.85 seconds. The five tests used synthetic release forces, bird positions and lidar points. None measured wild birds or the intended airframe.

![Range, speed and touchdown results](feedback50.svg)

The error is averaged across FOLLOW requests only. It compares available synthetic distances with the 55 m goal. The airspeed trace includes all active requests and the reported VFR_HUD proxy. The controller checks separation, steering, position and velocity at each sweep. Passing the test does not certify range accuracy. The gap timer runs from the first ambiguous observation to the first resumed FOLLOW request, including acquisition and any intervening diversion.

The first run used the earlier simulation-only Navigator change. The other runs used the [narrower candidate](../px4/README.md). The first two flights used an early 5.0 controller. They held the same track identifier through the simulated ambiguity gap, with no identity sent during the gap itself. Flights three through five reset the motion history on every ambiguous frame and supplied a compatible short-term appearance match on reacquisition. They used the revised battery and loss checks. Flights four and five included the new passive touchdown review. All five include the same 35 m touchdown radius, 65 m slide limit and 56 m lateral limit. These were different development configurations, so the results cannot establish a success probability.

### What the autopilot actually applied

On the first four flights the logged TECS altitude time constant remained 5.0 seconds on final, despite different low-height scales in the parameters. This invalidates an inference that simply changing that scale explained the touchdown differences, including in the earlier 4.9 comparisons. The [separate low-height change](../px4/README.md#low-height-control-candidate) forwards the mode manager’s request to the controller. Flight five uses both source changes. The independent response check reads every TECS sample from ten seconds after LAND selection to three seconds before contact, allowing time for entry and excluding flare. Missing or sparse data fails this audit. Use `--check-altitude-response` with the validator to additionally require agreement with the configured scale. The table shows the original flight checks and logged response separately. Flight five also passed the extra response check. All 197 samples in that window reported 1.0 s.

### Repeating the 5.0 comparisons

For the first configuration, follow the older comparison instructions below and use both `--weak-track` and `--descent-test`. For the other configurations follow the [candidate build](../px4/README.md). The current runner changes the synthetic track identifier after ambiguity. It stops on incomplete evidence and exits nonzero for a missed touchdown.

- **--weak-track** exercises missing identity and range, no increase in requested airspeed during uncertainty, fresh acquisition, the recovered track and obstacle diversion. The camera fixture supplies stereo positions after detection. Synthetic appearance continuity is stipulated.
- **--higher-approach** raises the approach orbit from 22 m to 34 m over the same level site with the same final line and contact point. It changes no acceptance limit.
- **--descent-test** and **--tight-descent-test** set the simulator's low-height altitude time constant scale to 0.3 and 0.2 respectively. The default configuration leaves the scale at 1.0. Flight conditions vary between runs. A single flight cannot isolate the effect of this change.

Open [mission50.html](mission50.html) locally for the final survey report. To regenerate the chart from the [reduced survey rows](survey50.json) and recorded audits, run the following in this folder.

```bash
python3 feedback_plot.py survey50.json weak50.json rtl50.json higher50.json scale50.json final50.json > feedback50.svg
```

For a new trial, pass its `sortie.jsonl` as the first argument and use `--extract new-survey.json` to save a new set of plotted columns. Use the matching result as the last audit. The original sensor and aircraft logs are kept out of the public tree.

## Earlier 4.9 flight records

[Baseline](baseline.json) uses the PX4 v1.17.0 navigator with its normal return logic. The simulated aircraft reached the patch and disarmed after 205.84 s. It failed the corridor check. The peak deviation from the planned final line was **204.34 m**, compared with a 56 m allowance after margins. The simulator used a fixed test objective of 55 m. The range in FOLLOW was 56.84 to 58.08 m. These values describe a brief synthetic encounter only.

[Return comparison](comparison.json) used a simulation-only change in the navigator and the updated diversion preference in Raptor Bench. The peak deviation was 0.94 m. The simulated first ground sample was **65.04 m from the target**. This fails the same 35 m touchdown radius used in the baseline. A stop inside the larger landing patch and a successful disarm do not erase either failure.

[Approach and descent comparison](descent.json) used the same revised navigator with a different requested low-height scale. The active time constant was not checked in that experiment. It passed this one mission in **196.275 s** from the start request. PX4 logged Mission, external mode 23 and Return with no logged geofence breach or failsafe. The first ground sample was **31.36 m** from the target. Another 7.96 m of ground travel was recorded. The aircraft stopped inside the patch and disarmed. The small remaining touchdown margin makes repeated testing particularly important.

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
- The timer normally triggers Return. The blocked-route scenario checks an earlier, planner-triggered Return. The controller requires a landed and disarmed observation on the test patch. The separate validator checks ordered phases and guidance states, the recorded trajectory, and the PX4 ULog for the active modes and failsafe flags.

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

The optional descent fixture changes only the SIH low-height altitude time constant scale parameter and the requested simulation speed. An earlier trial with a separate height-rate feedforward change had a flight envelope violation. The final descent fixture omits that change. The same survey limits, recovery patch and validation thresholds are used throughout the three flight records.

The trial folders contain raw logs. The recorded summaries include hashes of the corresponding ULogs. For this build the PX4 source was obtained as versioned source archives, the build used a local copy of the Micro CDR dependency, and simulator-only daemon and lock paths were relocated to a writable directory. The baseline was captured before adding the desktop alert and with the earlier simulator pacing. Runs vary with estimator noise and host scheduling.
