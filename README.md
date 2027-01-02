# Raptor Bench 6.2 development · Fixed-wing bird study

**[Field workflow](app/INTEGRATED.md)** · **[Hand launch and landing patch](app/FIELD_PLAN.md)** · **[Runway option](app/RUNWAY_PLAN.md)** · **[PX4 ROS 2 bridge](ros2/raptor_px4/README.md)**

**Flight test status** · [PX4 simulator evidence](sitl/README.md) · [Hardware and field checklist](FIELD_VALIDATION.md)

## Flight study in 6.2

**[Results](sitl/RESULTS62.md)** · [Flight replay](sitl/Flight_study62.html) · [All 900 cases](sitl/records62/results62.csv) · [Moving obstacles](sitl/CROSSING62.md) · [Reproduction](sitl/CAMPAIGN62.md)

**29/30 direct crossings verified, up from 28/30.** Both previously failed slots passed. The tailwind score rose from 5/6 to 6/6. Headwinds stayed at 5/6. In a different repeat, guidance stopped when the controller could no longer confirm bird separation after visual loss. Open the flight replay locally to see the PX4 paths, including the interrupted encounter.

**894/900 scheduled cases passed, compared with 888/900 in 6.1.** Of the 12 previous failures, 11 passed. Five previously passing cases failed. The campaign includes 719/725 flight passes and 175/175 ground passes. The only repeat failure, case 809, stopped after losing visual contact. The moving crossings are separate.

A generic PX4 fixed-wing simulator used synthetic Livox Mid-360L and camera measurements. The [speed check](sitl/CROSSING62.md#what-the-simulation-measures) found 23 deviations in 1,407 overlapping windows. No scored crossing used the shorter continuing-turn response allowance. In [supplementary tests](sitl/FOLLOWUP62.md), a [longer turn preference](sitl/rollout62.patch) verified 30/30 fresh crossings. The full 900-case run used the default controller. Aircraft and scanner performance remain unverified on hardware.

## Flight study in 6.1

**[Results](sitl/RESULTS61.md)** · [Flight replay](sitl/Flight_study61.html) · [All 900 cases](sitl/records61/results61.csv) · [Moving obstacles](sitl/CROSSING61.md) · [Reproduction](sitl/CAMPAIGN61.md)

**28/30 direct crossings verified, up from 18/30.** Tailwind crossings improved from 1/6 to 5/6. A tailwind route refusal and a headwind visual-loss stop remain. Open the flight replay locally to see the recorded PX4 paths, including where both attempts stopped.

**888/900 scheduled cases passed, down from 890/900.** Of the ten previous failures, nine passed. Case 738 cleared the fixed post but later lost visual contact. 11 previously passing cases failed. The campaign includes 715/725 flight passes and 173/175 ground passes. The moving crossings are separate.

The generic fixed-wing simulator used synthetic Livox and camera data. The [arrival-time check](sitl/CROSSING61.md#testing-the-speed-assumption) found 18 speed-model deviations in 1,358 overlapping windows. Aircraft and scanner performance remain unverified on hardware.

## Flight study in 6.0

**[Results](sitl/RESULTS60.md)** · [Flight replay](sitl/Flight_study60.html) · [All 900 cases](sitl/records60/results60.csv) · [Moving obstacles](sitl/CROSSING60.md) · [Reproduction](sitl/CAMPAIGN60.md)

**890/900 scheduled PX4 cases passed.** The simulator recorded 715 passing flights out of 725 attempts and all 175 ground checks passed. All 19 previous failures passed this time. Ten other cases failed. The [5.9 campaign](sitl/RESULTS59.md) passed 881/900.

**18/30 direct crossings verified.** In three fresh sets of ten, the same controller passed 7, 7 and 4 attempts. The eight route refusals and four unresolved bird separation checks remain open. The 900-case campaign uses a stationary post for lateral avoidance. These moving crossings are separate.

The flight replay opens locally. Choose a crossing and move the time slider to inspect the measured PX4 path. These tests use a generic simulator with synthetic inputs. The proposed airframe and physical Livox have not been tested.

## Flight study in 5.9

**[Full PX4 results](sitl/RESULTS59.md)** · [Flight dashboard](sitl/Flight_study59.html) · [All 900 cases](sitl/records59/results59.csv) · [Moving obstacles](sitl/CROSSING59.md) · [Development plan](ROADMAP.md)

**881/900 scheduled PX4 cases passed**, including 706/725 flight attempts and all 175 ground challenges. The [planner](app/INTEGRATED.md#flight-behaviour-in-59) now has a way to resume the survey course after a moving obstruction. It favours a consistent turn when close to the bird. [Speed control](app/WIND59.md) responds to persistent lag and acceleration. Across 15 extra wind trials, mean distance error fell from 3.27 to 3.21 m. Standard wind results were mixed. Camera and YOLO selection are unchanged.

**Experimental.** In [short geometric tests](sitl/SENSING59.md), 42 of 72 late crossings finished with tracking, up from zero. In a separate PX4 test **0 of 10 direct crossings** verified safe passage at the original uncertainty setting. The main campaign checks a stationary post. None of these trials used a physical aircraft or real birds.

## Recovery and observation quality in 5.8

**[Development plan](ROADMAP.md)** · **[Flight results](sitl/RESULTS58.md)** · [Flight dashboard](sitl/Flight_study58.html) · [Telemetry](sitl/DEADLINE58.md) · [Obstacle and terrain tests](sitl/SENSING58.md)

**Experimental.** After a tracking interruption the controller now waits for previous sightings to clear before resuming following. It leaves more turning room during that wait and records why each rejected path failed. Telemetry review uses integer nanoseconds and keeps the original deadline. Camera and YOLO selection are unchanged.

**79 of 80 main PX4 scenarios passed** in simulation. All 80 landed and disarmed. One log contained conflicting timestamps. A separate recovery repeat ran out of acceptable turns. In the 15 new scenarios, time in uninterrupted observation clips rose from 37.34% to 39.61% of the survey. In ten standard tracking scenarios it fell from 61.49% to 59.61%. The [aircraft comparison](sitl/LIFT59.md) found a large discrepancy between the simulated speeds and the example V-tail's estimated lift requirements. Hardware validation remains open.

## Flight control and observation quality in 5.7

**[Development plan](ROADMAP.md)** · **[PX4 results](sitl/RESULTS57.md)** · [Flight dashboard](sitl/Flight_study57.html) · [Software exercises](sitl/GRID57.md)

**Experimental.** The controller now checks how the aircraft responds to sustained speed requests. It also checks for delays and missing messages before sending survey guidance. The camera and YOLO selection are unchanged. In **Analysis → Flight review**, choose a distance tolerance and minimum observation length to see the intervals that qualify and why each ended.

Of 65 final PX4 flight attempts, **63 passed**. The other two stopped without confirmed landing and disarm. One exceeded the telemetry deadline. The other ran out of local routes during recovery from an interrupted observation. All five separate ground faults prevented takeoff. In 36 difficult flights completed on both versions, mean distance error fell from 9.35 to 9.14 m. Time within the 55 ± 5 m test band rose from 46.28% to 48.21% of follow time.

The [4,500 software exercises](sitl/GRID57.md) cover ten areas and include 84 failures. The PX4 flights used a generic airplane, a simulated bird and synthetic scanner inputs. The [V-tail estimates](sitl/AIRFRAME59.md) and [socket tests](ros2/raptor_px4/BENCH61.md) still need hardware verification.

## Flight control in 5.6

**[PX4 results](sitl/RESULTS56.md)** · **[Distance chart](sitl/range56.svg)** · [Distance control](app/DISTANCE56.md) · [Automatic recovery](app/INTEGRATED.md#flight-behaviour-in-56) · [Telemetry](sitl/TELEMETRY56.md) · [Obstacle detection](sitl/LIDAR56.md)

The controller now slows earlier when closing, can take a longer arc around a turn and reduces excessive speed requests when height is running out. It can reconsider an apparent blockage caused by map rounding. The scanner checks for partial spans and one missed moving echo. The camera model and selection workflow are unchanged.

**37 of 38 difficult simulated flights passed**, compared with 25 on a fresh 5.5 run. All 38 landed and disarmed. One log contained conflicting altitude setpoints. In 25 paired passes, mean distance error fell from 9.36 to 9.09 m at a 55 m goal. The full uncertainty interval fit inside 50–60 m for 48.37% of follow time. Sustained airspeed shortfalls remain a major limitation.

All 15 additional wind missions and five ground fault checks passed. These focused PX4 tests used simulated observations. They do not measure camera accuracy or field performance. The 900-case results below belong to 5.5.

## What's new in 5.5

**[900 PX4 cases completed](sitl/RESULTS55.md)** · **[Flight explorer](sitl/Flight_study55.html)** · **[Case results](sitl/results55.csv)** · **[Repeat the tests](sitl/CAMPAIGN55.md)**

Of 725 simulated flight attempts, 709 landed and disarmed and 662 passed all checks. Another 172 of 175 ground challenges passed. [All 45 regression missions](sitl/wind55repeat.svg) passed on this build. Sixteen flights ended without confirmed landing and disarm.

The [5.5 planner](app/INTEGRATED.md#flight-behaviour-in-55) limits slowdown during bank and climb and corrects persistent excess distance on stable tracks. **Flight review** lets the researcher select a reporting tolerance. Across 617 passing expansion flights, the reported distance and uncertainty fit the 55 ± 5 m test band for [64.7% of recorded follow time](sitl/coverage55.svg).

**The flights used simulated measurements.** In [separate rendered images](sitl/Camera55.md) based on flight paths, YOLO found 6.55% of bird references. These tests do not establish end-to-end tracking from a real camera.

- [Aircraft, payload and power comparison](sitl/PHYSICS55.md) and [landing repeatability](sitl/APPROACH55.md)
- [Camera and stereo experiments](sitl/VISION55.md), [Livox coverage](sitl/LIDAR55.md) and [launch fault tests](sitl/FAULTS55.md)

The simulator still flies a generic airplane. The proposed V-tail, real sensors, biological label accuracy and field performance await measurement.

## Flight tests in 5.4

**[44 of 45 PX4 missions passed](sitl/README.md#flight-tests-in-54).** Every mission that launched landed and disarmed. One tailwind attempt stopped before arming. The simulator now waits for a fresh standby heartbeat when PX4 is still initializing. All [three separate tailwind repeats](sitl/tail54.json) passed. The full grid has not been repeated since that startup change.

- **Speed and timing** · All nine headwind missions passed. The lowest [logged survey airspeed](sitl/speed54.json) was 9.128 m/s, only 0.028 m/s above the simulated limit. Steering requests stayed within the 250 ms deadline. The longest interval was 120 ms.
- **Tracking and avoidance** · All 87 visual interruptions ended in a verified recovery. With a 55 m goal, mean absolute distance error was 3.35 m. All 15 vertical avoidance missions and all 15 blocked-route returns passed.
- **Landing** · [Matched tests](sitl/slide54.json) showed 12.3% less slide. Across the two full sets of measured landings, average stop error fell from 8.76 to 6.87 m. First contact moved farther from the aim point on average, from 1.16 to 1.74 m.

These results apply to the patched PX4 simulator, a generic fixed-wing model, synthetic observations and mild wind. The actual V-tail airframe, sensors and ROS 2 transport still need [hardware validation](FIELD_VALIDATION.md).

**[View the 45 missions](sitl/wind54.svg)** · **[Flight controller test plan](sitl/TEST_PLAN.md)** · **[Reproduce the campaign](sitl/README.md#repeat-the-wind-campaign)** · **[Controller changes](app/INTEGRATED.md#flight-behaviour-in-54)**

## Wind, obstacle and landing tests in 5.3

**[Flight controller test plan](sitl/TEST_PLAN.md)** · **[PX4 flight results and limitations](sitl/README.md#wind-and-sensor-tests-in-53)** · **[Run a wind campaign](sitl/README.md#repeat-the-wind-campaign)**

Across [53 attempts with several configurations](sitl/README.md#all-53-attempts), **35 landed and disarmed and 28 passed all checks**. Both [final default checks](sitl/confirmation53.json) passed, including a calm tracking mission and a crosswind mission with lateral and vertical avoidance. These are PX4 software-in-the-loop tests with synthetic sensors and a generic airplane. The proposed V-tail aircraft has yet to be tested.

In the first [15-flight grid](sitl/wind53.json), 12 missions landed and disarmed and **9 passed every check**. Across all 12 landings, mean descent speed at 10 cm was **0.77 m/s**, compared with **0.86 m/s** in the previous calm series. Mean first-contact error fell from 2.32 to **1.16 m**. The mean stopped distance from the same aim point increased from 7.85 to **8.76 m**. This comparison uses different conditions and a simplified ground model.

- **Avoidance** now requires the simulator to show an actual turn away from a specific post and a measured clearance. The earlier post could be passed without a diversion. The test geometry and the evidence checks changed.
- **Sensor health** is checked across arming and again at simulated release. Four independent post-arm sensor dropouts withheld the simulated throw and ended in confirmed automatic disarm.
- **Landing** uses revised flare timing in the PX4 simulator. The station reads the configured flare and speed priority during terrain-relative review. It does not install firmware or write these parameters.
- **Issues found in 5.3** included low airspeed in headwind, pending telemetry, tracking under simultaneous avoidance and incomplete altitude-response evidence. The [5.4 tests](sitl/README.md#flight-tests-in-54) revisit those cases. The [hardware checklist](FIELD_VALIDATION.md) remains open.

![PX4 wind tests showing the verified and incomplete flights](sitl/wind53.svg)

## What changed in 5.2

**The landing target stayed in the same place.** PX4 now has a tested simulator configuration that uses the estimated ground height throughout final approach. A [small firmware change](px4/README.md#terrain-relative-final) compensates for the delay in following a descent. The [Hand + belly setting](app/FIELD_PLAN.md#landing-height-reference) checks the selected configuration on PX4. It is off by default. It does not install firmware or write settings.

In the [repeated PX4 flights](sitl/README.md#repeated-landings-in-52), all 12 completed landings touched down within the additional 10 m test goal. Mean error fell from **14.37 m to 2.32 m** and the largest error fell from **32.73 m to 5.94 m**. The four blocked-route returns touched down **1.27–2.08 m** from the original point. The largest distance after sliding was **12.07 m**.

**Test status** · Eleven of the 12 completed flights passed every mission check. One landed accurately but did not demonstrate the required diversion. Two other attempts ended on the ground after arming when simulated sensors timed out. Downward speed near touchdown increased on average. These results cover a level, still-air simulator fixture with synthetic sensors. The [hardware and field checks](FIELD_VALIDATION.md) remain open.

![PX4 first contact and stop positions for three original flights and twelve updated flights](sitl/landings52.svg)

## Earlier work in 5.1

| Feature | What the aircraft can request |
| --- | --- |
| [Vertical avoidance](app/AVOIDANCE.md) | A bounded climb over a low obstacle or descent below a high one, combined with a checked turn. No credit for a height the aircraft has yet to reach. |
| [No local route](app/ROUTE_RECOVERY.md) | End an automatic survey and ask PX4 to return once the reviewed recovery path passes a separate check. An unsafe or uncertain return still requires independent control. |
| [Distance control](app/INTEGRATED.md#flight-behaviour-in-51) | Adjust airspeed using the opening rate, uncertainty and measured response. Clear the extra correction during interruptions. View requested and measured height changes in Flight review. |

**[Extended PX4 exercises](sitl/README.md)** · Two matched 120-second surveys used the same 55 m goal, a turning synthetic bird and three visual interruptions. Mean absolute error against simulated aircraft truth during FOLLOW fell from **2.199 m to 1.359 m** in this comparison. With the new controller the measured separation still ranged from 53.42 to 58.34 m. These results cover simulated flight control. Camera calibration and accuracy remain unmeasured.

The two 120-second surveys with the new controller and the 45-second blocked-route search all landed and disarmed. The vertical test used two synthetic points with room to turn. In the blocked-route test PX4 confirmed Return after 0.475 s. Touchdown was 32.73 m from the aim point against a 35 m limit. This variation remains a concern for field use. See the [run-by-run evidence and limits](sitl/README.md).

![Range and altitude from three PX4 SIH surveys](sitl/extended51.svg)

## Earlier work in 5.0

| Area | How it works |
| --- | --- |
| [Visual tracking](app/TRACKING.md) | Checks texture, lighting changes and background motion. Weak or competing observations suspend bird-directed steering. A new motion fit is required after a gap. |
| [Flight behaviour](app/INTEGRATED.md#flight-behaviour-in-50) | Uses 3D range rate, wind and uncertainty estimates, smoother course and airspeed changes, checks of the last known position during loss, and additional turn candidates. |
| [Obstacle checks](app/AVOIDANCE.md) | Rejects gaps between scanner samples and checks shorter motion histories for a contact that changes direction. In this earlier version survey diversions were horizontal. |
| [Power and recovery](app/flight_health.py) | Checks the battery time estimate before launch. Monitors recent draw and can request an earlier return. Landing review flags possible overshoots. |
| [Analysis](app/RESEARCH.md) | Review range, requests, battery, sensor timing, group detections, possible repeat encounters, 3D scanner samples and behaviour suggestions. Save a highlight reel or a smoother digital crop. |

**Simulation results** · The fifth flight passed the original checks and the new check of the actual PX4 altitude response. The aircraft touched down 6.84 m from the goal. All five flights returned and disarmed, but three earlier flights missed the 35 m touchdown radius. Only flight five used both proposed PX4 changes. The [flight records](sitl/README.md) include failures, configuration differences and a chart of measured airspeed and distance. Automatic recovery remains a release blocker. Two [PX4 source changes](px4/README.md) are supplied separately. Both have only been exercised in simulation.

![Simulated distance, airspeed and ground contact across the five development flights](sitl/feedback50.svg)

## Operating modes

Open **Map & aircraft → Integrated survey → Field**. Choose the saved station, bird, viewing distance and surveyed site plan. **Hand + belly** uses PX4's fixed-wing launch detector for a manual release and a separate landing patch for automatic recovery. It requires no runway or wheels. The landing direction and elevation can differ from launch. **Pilot** and **Automatic runway** remain available.

This is experimental software with real PX4 flight commands. **Start · Arm launch detection** can arm the aircraft. Acceleration can start the propeller. A rear pusher needs verified clearance for the person's hand and for ground contact. The app cannot detect physical clearance or verify stopped blades. Keep propulsion disconnected in bench tests.

A technician must prepare a compatible airframe and surveyed mission and install the matching fence and mission on PX4. Raptor Bench uses stereo and Livox to choose local paths during the airborne survey. PX4 controls takeoff and recovery on the prepared mission. The independent RC pilot remains responsible for intervention.

The [software-in-the-loop test](sitl/README.md) uses actual PX4 fixed-wing controllers, a native simulator adapter and synthetic measurements. A separate ROS 2 Humble build passed its local checks. DDS communication with PX4, the installed sensors, flight dynamics and landing performance remain unverified. No aircraft-specific flight settings, field data or detector weights are included.

## Earlier work in 4.9

| Where | What changed |
| --- | --- |
| Integrated survey → Hand launch | [Build a site plan](app/SITE_BUILDER.md) from a surveyed site and fence. The crew still reviews and loads the mission using QGroundControl. |
| Equipment | [Review obstacles along departure and recovery](app/CORRIDOR_REVIEW.md), [check installation](app/DEPLOYMENT.md) and preview secondary camera requests. |
| Airborne survey | [Check for a different bird after a brief gap](app/TRACKING.md), estimate changing velocity, [project moving scanner contacts and check additional turns](app/AVOIDANCE.md). |
| Return | [Report sideways deviation](app/approach_watch.py) on observed final approach samples. This monitor cannot steer PX4 during landing. |
| Record & review | [Export stabilised crops](app/TRACKING.md) and [review behaviour suggestions](app/RESEARCH.md). Training and evaluation tools use your labelled data. |

## Start here

Use Python 3.10 or later with Tk. From the repository root, run

```sh
python3 Open_Raptor_Bench.pyw
```

Choose **Setup → Install desktop** for camera, calibration and planning tools or **Install full** to add YOLO and flight-log support. **Start here → Practice study** creates synthetic sightings without an aircraft or model. Choose **Analysis** for the new offline tools. The two local HTML guides describe the earlier 4.5 panels.

- [Project guide](RaptorBench_Guide.html)
- [Capability review and interactive range comparison](RaptorBench_4_5_Capabilities.html)
- [Setup and source map](app/README.md)

## What is implemented

| Component | Capabilities | Main files |
| --- | --- | --- |
| [Hand + belly](app/FIELD_PLAN.md) | Launch detector checks, hand release monitoring, independent approach and slide footprint, landing and disarm confirmation | [field_plan.py](app/field_plan.py), [hand_launch.py](app/hand_launch.py), [runway_session.py](app/runway_session.py) |
| [Automatic runway](app/RUNWAY_PLAN.md) | Mission and site validation, start, handover, return request and landing confirmation | [runway_plan.py](app/runway_plan.py), [runway_link.py](app/runway_link.py), [runway_session.py](app/runway_session.py) |
| [Integrated survey](app/INTEGRATED.md) | Combined camera, telemetry, geofence, local path planning and live PX4 mode | [integrated_session.py](app/integrated_session.py), [local_guidance.py](app/local_guidance.py), [bridge.cpp](ros2/raptor_px4/src/bridge.cpp) |
| [Vision](app/CAMERA_SETUP.md) | Local cameras and clips, user-supplied YOLO models and native labels, image tracking and calibrated stereo range estimates | [perception.py](app/perception.py), [stereo.py](app/stereo.py) |
| [Research](app/RESEARCH.md) | Continuous recording, sightings, behaviour annotations and report export | [field_recorder.py](app/field_recorder.py), [behaviour.py](app/behaviour.py), [study_report.py](app/study_report.py) |
| [Area search](app/AREA_SEARCH.md) | Survey generation from a fence and measured aircraft limits, mapped exclusions and experimental selection of a later loaded waypoint | [search_plan.py](app/search_plan.py), [diversion.py](app/diversion.py), [search_watch.py](app/search_watch.py) |
| [Scanner](app/SCANNER.md) | Optional Livox ROS 2 input, obstacle display, ground mapping, range checks and restrictions on diversions | [livox_input.py](app/livox_input.py), [livox_guard.py](app/livox_guard.py), [sensor_fit.py](app/sensor_fit.py) |
| [PX4 survey](app/SURVEY.md) | Supervised Mission and Return requests plus bounded airspeed adjustments on one approved straight leg | [survey_session.py](app/survey_session.py), [survey_link.py](app/survey_link.py), [survey_pace.py](app/survey_pace.py) |

## Testing this revision

The local run passed 774 Python application tests, thirteen simulator audit and reporting tests, two Python/C++ channel tests and the standalone C++ guidance tests. The JavaScript exercise checked 41,939 frames in 216 trials. Detector loading and inference used an untrained local model. The training tests check dataset preparation and label handling. No biological data were used for training or validation. These are engineering checks. Species accuracy, identity across long interruptions and biological behaviour classification still require labelled footage.

The [separate PX4 simulation](sitl/README.md) records each mode transition, command history and approach. The [ROS 2 bridge](ros2/raptor_px4/README.md) compiled with pinned dependencies, passed its colcon test and stopped as expected without a PX4 peer. The test environment blocked network interface discovery. The simulated sensor path starts at synthetic stereo measurements and synthetic lidar points, so this test cannot assess perception or the field sensor drivers.

Two 15-second scenarios within those application tests used a turning reference trajectory, delayed response, opposite crosswinds, stereo jitter and two gaps per flight. These idealised tests are separate from PX4. They check bounds, reacquisition and minimum-distance vetoes. They cannot establish wind performance on real hardware.

## Earlier flight panels

**Area search** and **PX4 survey** remain separate experimental panels. Their waypoint and straight-leg checks are unchanged in purpose. The 213 m example belongs to a particular 4.5 mission. Integrated survey checks shorter paths on each new sweep. Use one controller at a time, with propulsion disconnected for bench work. Stopping the app can leave the aircraft flying.

## Run the software checks

With the full Python dependencies installed in your environment, run the following from the repository root. The JavaScript exercise uses Node.js 18 or later.

```sh
cd app
python3 -m unittest discover -v
node test_exercise.js
```

The tests use synthetic observations, geometry, scripted devices and virtual serial links. Some tests depend on optional packages or POSIX pseudo-terminals.

On Linux with a C++17 compiler, run the standalone bridge tests from the repository root.

```sh
cd ros2/raptor_px4
g++ -std=c++17 -Wall -Wextra -Werror test/test_guidance.cpp -o /tmp/raptor_bridge_test
/tmp/raptor_bridge_test
python3 test/test_channel.py
```

These check the interlocks and the Python-to-C++ socket. The ROS node requires the separate [colcon build](ros2/raptor_px4/README.md).
