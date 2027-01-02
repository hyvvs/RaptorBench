# Integrated survey · 6.2 development

**Open Map & aircraft → Integrated survey.** This is the panel that links the camera, Livox and PX4. It has a real aircraft command path. See the [PX4 simulator test](../sitl/README.md) for what was exercised with a native simulator adapter and synthetic inputs. The ROS 2 node, installed controller, aircraft response and sensor performance still need integration testing. Keep propulsion disconnected for bench work.

## Field workflow with a saved station

1. Open **Field → Open station…**. Check the equipment and site. Choose the YOLO model and bird label, then set the desired distance and the smaller minimum distance in metres. The displayed time limit applies to the active survey.
2. Select **Hand + belly** on the Field tab. Check the planned launch point, geofence, approach and recovery patch for this visit. A saved station opens in Pilot mode and never arms on load.
3. Review the current equipment and area, independent RC pilot, release method and aircraft suitability. **Start · Arm launch detection** authorizes arming, survey and landing. A cancellable five-second countdown follows successful checks. Once armed, movement can start the propeller. Follow the airframe's tested release procedure under pilot supervision. The app cannot verify hand or blade clearance.
4. After the physical release, PX4 detects acceleration and controls the climb. Raptor Bench checks airborne telemetry and the survey hold before taking over. During the survey **Finish & land** requests recovery early. The time limit or configured return battery threshold requests recovery automatically even if no bird was found.
5. PX4 controls Return. The app checks landing state, disarm and at least one second of near-stationary position updates. It compares the final fix with the surveyed patch. The approach monitor retains any detected lateral deviation. A stop on the patch alone cannot confirm the approach. In the [PX4 simulator test](../sitl/README.md), the unmodified navigator departed the planned corridor. Keep automatic recovery in simulation pending resolution. Independently verify the aircraft and propeller before approaching.

**If launch does not happen**, PX4's configured preflight timeout handles disarming. A timeout in the desktop app only stops its requests. Treat the propeller as live until the pilot confirms otherwise. The app never sends a forced disarm or retries launch.

**Wheeled option.** Choose **Automatic runway** only for the corresponding aircraft and site. This uses **Start · Arm and fly** and can begin a takeoff roll once the countdown finishes. See the [runway guide](RUNWAY_PLAN.md).

**Pilot takeover** uses an independent RC mode switch. Stop session only ends the app's output and monitoring. The aircraft may still be flying or armed. A rejected request, missing acknowledgement, pilot takeover or loss of critical telemetry ends the session without a repeated flight command. The controller does not override the pilot to force a return. A fault during launch can leave PX4 flying the mission hold. Verify the recovery switch and PX4's own failure handling before use.

## What happens during a study

| Display | Raptor Bench behaviour |
| --- | --- |
| SEARCH | Uses the measured direction of travel, nearby space, the fence and previously visited cells to choose the next course. The camera looks for the selected label. Search does not require survey waypoints. |
| ACQUIRE | Collects consistent stereo positions of a single bird before estimating its velocity. |
| LOST | Withholds bird-directed steering and speed increases after a weak sighting. Checks prior locations for separation while waiting for fresh evidence. |
| FOLLOW | Estimates a trailing course, height and airspeed. The desired range and the rate at which the gap changes affect the speed request. |
| AVOID | Checks a new path on every sweep. It can turn, climb, descend or hold height to keep clearance, even if that loses the bird. |
| Return requested | The automatic session ends the survey. If no local path remains, a separate [recovery check](ROUTE_RECOVERY.md) must pass before requesting PX4 Return. Check the confirmation. |
| Pilot takeover message | The app stops supplying guidance when it cannot check a path or a required input fails. The pilot must check the actual PX4 mode and take over. |

With **Pilot** selected, the pilot controls launch, selects the mode once and handles landing. Both automatic modes use PX4 for takeoff and recovery. Hand launch uses a surveyed release corridor, a level landing patch and a verified terrain height source for flare. The runway option needs a wheeled fixed wing with steering. The Livox planner only steers during the external survey mode. It cannot certify clear departure or landing paths. If no sectors are supported at the first hold check and there are no measured contacts within range, the controller can skip the survey and request the reviewed return from the hold. New obstacles or a failure to verify the aircraft state can require takeover.

## Set up the hardware links

Use a Linux companion computer. Use one aircraft, one trusted ROS domain and no competing mode or setpoint sources. Only one Raptor Bench flight panel may own the devices. The desktop installer handles Python packages. The ROS environment, PX4 software, Livox driver, detector weights and camera calibration are separate.

1. Follow [the bridge build and test guide](../ros2/raptor_px4/README.md) for the PX4 v1.17.0, ROS 2 Humble, message and interface versions this branch targets. The bridge uses a uXRCE-DDS link to PX4. The app simultaneously uses a **separate** dedicated 115200 baud MAVLink 2 port on that same controller. Set the same system ID on both. Never point the two links at different aircraft.
2. Check the [Livox input](SCANNER.md) in the standalone monitor, then close it. Verify the exact sensor and firmware with [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2). Use one native 10 Hz CustomMsg publisher, xfer_format=1, on the same host clock, with no simulation clock. The app reads the absolute topic, exact frame name and numeric lidar_id. It expects forward, left, up coordinates with the sensor aligned to the airframe. It assumes one attitude per sweep and does not correct arbitrary mount offsets or deskew individual points.
3. Use a fixed, forward-facing, synchronised side-by-side stereo camera. Follow [Camera setup](CAMERA_SETUP.md) to calibrate and check ranges at the actual resolution. Confirm the boresight, baseline, motion skew and easily missed near-field objects with inert targets. Verify that the detector recognises your birds under representative conditions. A model labelled only “bird” cannot distinguish species.
4. Use a Python environment matching ROS with access to ROS system packages, Tk and [the full Python dependencies](requirements.txt). Source ROS, the Livox driver and the compiled bridge workspaces in the same shell. From the repository root, verify imports and open the panel.

```bash
python3 -c "import rclpy, livox_ros_driver2.msg, serial, pymavlink, cv2, shapely, ultralytics, tkinter"
python3 app/integrated.py
```

Check the dedicated telemetry stream before a session. It must include fresh HEARTBEAT, SYS_STATUS, EXTENDED_SYS_STATE, BATTERY_STATUS, GLOBAL_POSITION_INT, ATTITUDE and VFR_HUD. Both automatic modes also require periodic HOME_POSITION and MISSION_CURRENT with PX4 mission, fence and rally identifiers. Position and attitude need to arrive close to each sweep. Validate actual rates and latency, including during fence downloads. A working physical airspeed sensor, GPS, independent RC and positive battery health are required. The app uses the measured VFR_HUD airspeed as an equivalent airspeed proxy. Verify its scaling against the installed firmware and sensor.

## Prepare a station once per aircraft and site

1. In **Equipment**, open Camera setup, select a trusted local YOLO detector and a bird from its own labels, choose live stereo and calibration, leave the extra classifier blank and save the profile. Close the camera station and load the profile. Choose a writable recording folder, MAVLink port and system ID, compiled bridge, Livox topic, frame and device ID.
2. On **Field**, choose the [study area](STUDY_AREA.md). Verify both distances. The pilot-selected workflow accepts a fence alone. Hand + belly uses a [hand-launch and recovery plan](FIELD_PLAN.md). Automatic runway uses the [mission and runway geometry](RUNWAY_PLAN.md). For a hand launch, [build a plan](SITE_BUILDER.md) from the fence and site measurements. Check the [departure and recovery corridors](CORRIDOR_REVIEW.md). Upload the validated site mission and fence separately using QGroundControl. No plan or setting is written by the app.
3. Enter **Tested limits** measured for this aircraft and site. For automatic operation enter the measurements on the **Hand launch** or **Runway** tab. Use the local plan check on that tab before connecting. The check covers file geometry. Only connected checks can compare the actual onboard configuration.
4. Choose **Field → Save station as…**. Store this private JSON file locally. It contains equipment paths, model and label, site references, settings and file fingerprints. Moving or changing the profile, calibration, plan or bridge requires a fresh review. Templates load in Pilot mode, with no saved approvals or connection.
5. For pilot-selected flight, connect while disarmed. Verify the external mode slot and separate recovery switch. After launch prepare in Position or Mission and select RaptorBench with the RC switch when ready. Both automatic profiles use the corresponding Start button on Field.

### How to interpret tested limits

| Group | Meaning |
| --- | --- |
| Airspeed and ground speed | Lower, survey and upper equivalent airspeeds in m/s must lie strictly inside the PX4 speed limits. Use a bounding ground speed including wind. The slew limit controls changes to the airspeed request in m/s². |
| Turns and delay | Use the demonstrated turn radius on the ground, maximum tested bank angle and worst delay from scene measurement to aircraft response. Include transport, inference, guidance, PX4 and roll response. A larger radius or longer delay consumes more of the usable scan. |
| Heights | Low, survey and high altitudes use metres above mean sea level. The vertical rate limit bounds changes to the requested altitude. The checked half-height must accommodate the aircraft, vertical motion and uncertainty. |
| Local path | The path length must exceed the distance travelled during the delay at maximum ground speed plus the turn radius. Path length, horizontal clearance and sensor error together must fit inside the tested range. The software caps the range at 45 m for the [Mid-360L candidate](https://www.livoxtech.com/mid-360l/specs). This cap does not establish a reliable detection distance. |
| Scan geometry | Horizontal clearance includes aircraft size, tracking error and position uncertainty. Account for mounting, timestamp errors and motion during scans in the error allowance. The spacing limits the sampling grid. Small objects can fall between samples. A current independent survey must cover the inner radius throughout the whole study area. A real hit still blocks that space. |
| End conditions | Both automatic modes start recovery on the active time limit, Finish & land or the return threshold above reserve. Reaching the hard battery reserve, a minimum distance crossing or an input fault stops guidance and requires a pilot check. In Pilot mode the timer ends guidance for pilot takeover. |

The 213 m figure in the older guide concerns the next waypoint of one example mission. This panel instead checks a short path repeatedly. Each sweep supplies 72 sectors. Positive returns must support samples across the protected height band along a candidate path beyond the surveyed inner radius. Missing returns do not establish free space. **Open sky, banked turns or a sparse scan may leave no usable path**, even with no visible obstacle. Treat that as a failed sensor or aircraft fit. The [motion screen](AVOIDANCE.md) adds projected exclusion areas for consistent moving returns. The planner can adjust both course and altitude. It cannot certify wire detection or prove that a clear continuation exists beyond the measured horizon.

## How the flight software fits together

| File | Responsibility |
| --- | --- |
| [integrated.py](integrated.py) | Operator panel, profile review, limits and approvals |
| [integrated_session.py](integrated_session.py) | Starts one session, checks freshness, plans on each new sweep, rechecks inputs immediately before sending, logs requests and ends on override or faults |
| [station_preset.py](station_preset.py) | Saves and verifies local station settings without retaining launch approval |
| [field_plan.py](field_plan.py) | Checks release, climb, independent landing bearing and elevation, terrain, slide and stop position |
| [hand_launch.py](hand_launch.py) and [launch_event.py](launch_event.py) | Match measured detector settings and distinguish PX4 notifications from actual flight telemetry |
| [runway_plan.py](runway_plan.py) | Checks site, runway, approach and hold geometry against the QGroundControl file and PX4 readback |
| [runway_link.py](runway_link.py) | Extends telemetry with three single-use MAVLink requests for mission start, external mode entry and Return. Monitors acknowledgements, mode transitions and disarm |
| [runway_session.py](runway_session.py) | Coordinates countdown, launch, hold, survey, early return and landing confirmation |
| [bird_stream.py](bird_stream.py) | Camera recording, model digest and class identity, stereo ray and range interval, track breaks and minimum crossing |
| [flight_input.py](flight_input.py) | Reads aircraft state, fence and parameters over MAVLink 2 and verifies the mode transition |
| [livox_input.py](livox_input.py) and [horizon_scan.py](horizon_scan.py) | Receive driver data, check timestamps, level the scan and estimate the sampled space and nearest contacts |
| [local_guidance.py](local_guidance.py) | Search bias, target motion fit, distance feedback, local turn candidates, persistent static contacts, geofence and minimum-distance checks |
| [px4_bridge.py](px4_bridge.py) and [bridge.cpp](../ros2/raptor_px4/src/bridge.cpp) | Send commands over a private socket to a [PX4 fixed-wing ROS 2 mode](https://docs.px4.io/v1.17/en/ros2/px4_ros2_control_interface) that publishes course, AMSL altitude and equivalent airspeed while active |

PX4 runs the lower-level flight and energy controllers. Aircraft setup, V-tail mixing, calibration and tuning belong on the actual autopilot. The app does not directly set throttle or servo positions. The chosen distance is a feedback goal. The airframe may be unable to match a slow, diving or rapidly turning bird. Loss of a usable sighting removes it from steering. Reacquisition requires new measurements. A short [visual association check](TRACKING.md) can reject a conflicting appearance after loss. Reacquisition can still select another individual of the same class. The route generator prefers less-visited cells but cannot guarantee complete coverage or a sighting.

## Flight behaviour in 6.2

The [survey planner](local_guidance.py) now uses heading, ground course and bank to keep a confirmed bird closer to the centre of view when the route is clear. During a confirmed crossing, it can sustain the initial diversion while the aircraft gains room to turn back toward its original survey line. It still stops when it cannot establish separation after losing sight of the bird.

When every new route fails the checks, the planner can reconsider **holding the exact previous course** if three recent avoidance requests agree and measured bank and course show that the aircraft is already turning. Only the moving-point timing calculation can credit up to 100 ms of that existing response. It retains at least 250 ms, the existing speed model, and the full static, visibility, fence and bird checks. The [roll-in model](avoidance_motion.py) is an experimental assumption. A measured roll does not guarantee that the aircraft will complete the turn.

The [simulator scheduling changes](../sitl/TELEMETRY62.md) apply to PX4 software-in-the-loop. The scanner range and uncertainty, flight deadlines and automatic return checks remain unchanged. No physical airframe or Livox has been tested here.

## Flight behaviour in 6.1

The [survey planner](local_guidance.py) uses the current scanner settings. If the aircraft approaches a single return while banked toward it, the planner can favour an earlier roll away. It checks every candidate against the usual coverage, fence, clearance and separation limits.

During a [moving crossing](../sitl/CROSSING61.md), recent speed measurements can narrow the range of possible arrival times. A confirmed crossing can keep the turn active longer. If visual contact drops, the planner can use the aircraft's own incoming line while waiting for confirmed tracking. An unresolved separation or unavailable route can still require pilot intervention. A blocked automatic return also remains possible.

The narrower timing estimate assumes a bound on ground-speed loss. The [PX4 tests](../sitl/RESULTS61.md) use a synthetic scanner and a generic simulated airplane. They do not measure that bound on the proposed airframe.

## Flight behaviour in 6.0

The [motion estimator](avoidance_motion.py) can use a short sequence of Livox returns to favour a turn before it has enough evidence to confirm a moving obstacle. A single fresh forecast can be checked against the aircraft's possible arrival times on a candidate turn. The [local planner](local_guidance.py) still checks each route against stationary obstacles, unknown areas, the geofence, held bird positions and the other flight limits.

After confirming a crossing diversion, the planner can steer back toward the aircraft's own incoming line if the bird disappears. While a usable bird position is available, course selection considers how the current bank could move the bird out of view. A persistent stationary return can favour a wider diversion. The speed controller, operator's distance settings and detector have not changed. PX4 still handles roll, pitch and throttle.

For diagnosis, see `feedback.crossing_lead_rad` for the early preference, `feedback.crossing_intercept` for a return to the incoming line and `feedback.turn_vetoes` for rejected choices. A preference is not evidence that PX4 flew that turn. The [PX4 replay](../sitl/Flight_study60.html) shows the measured paths. In the [30 direct crossings](../sitl/CROSSING60.md), 18 passed, eight ran out of acceptable routes and four lost confidence in bird separation. These were synthetic point returns. The new [landing aim](../sitl/LANDING60.md) applies only to the generic simulator.

## Flight behaviour in 5.9

After a moving obstruction forces a diversion, the planner can briefly prefer the incoming survey course if it loses the view. This uses the aircraft's own ground course. It requires a moving-contact rejection and ends after the time to fly two local horizons at the initial speed (bounded below by the minimum airspeed). It can act only during search with no current fix and no unresolved prior sighting. The log shows `feedback.resume_survey_course`. Every proposed route still needs current coverage, separation, obstacle and boundary checks.

On a close track, when slowing further is limited, a new steering preference discourages reversing across the last bearing. Measured flight direction and the preceding request must agree on the side. The preference fades as the measured range or remaining turn space grows. The log shows its effect in `feedback.recovery_adjustment_rad`. The usual camera cone, smoothing and route checks still follow. The [wind adjustments](WIND59.md) use speed lag and acceleration to adjust the request.

**The controller still runs out of routes.** In [the direct crossing test](../sitl/CROSSING59.md), neither the survey nor automatic Return could continue. The optional earlier warning study uses an extra simulated data stream. No such input is active in this app. The planner changes have been tested with simulated observations only.

## Flight behaviour in 5.8

- A fresh velocity estimate can arrive while a previous sighting still constrains the flight path. During this overlap the survey stays in acquisition or avoidance. Fresh positions constrain separation, and the aircraft waits to resume bird-directed steering and speed changes. The existing one-second hold, separation checks and configured distances still apply.
- Near a previous position the planner favours a little extra lateral room and discourages reversing a diversion during roll-in. For distance control it estimates sustained turns from the longer velocity fit. The faster estimate still helps aim the course. Airspeed limits are unchanged.
- The flight log counts the first failed check per turn in `feedback.turn_vetoes` for sent guidance and `route_review.turn_vetoes` for a rejected search. When none pass, `rejected_turns` lists the refinement round, angle in radians relative to the course, and first reason for each candidate. The existing Return review can refuse if sighting uncertainty persists.
- The last telemetry check logs read, decode and review times in `health.settle`. See [how to read the timing data](../sitl/DEADLINE58.md). Simulation still shows occasional recovery failure and reduced observation time in some winds. See [the comparison](../sitl/RESULTS58.md).

## Flight behaviour in 5.7

- [Aircraft response](flight_dynamics.py) monitors speed gain and height change during a sustained shortfall. On a continuous track with trusted wind estimates it can ease a high speed request when height is being lost. It can also adjust the preferred direction slightly towards the observed bearing. [The planner](local_guidance.py) still checks each candidate against the area, sensor coverage, obstacles, separation and turn space. Earlier speed and altitude limits remain in force.
- The [timing watchdog](WATCHDOG58.md) checks the selected telemetry, source timestamps, bridge sequence and oldest evidence just before sending guidance. A stopped watchdog stays stopped for the session. A second valid reading cannot authorize a retry.
- [Flight review](OBSERVATION60.md) separates uninterrupted periods that meet the study criteria from total survey time. Its distance tolerance and minimum duration only affect the report. The chosen flight distance remains in the Field settings.
- The [simulator comparison](../sitl/RESULTS57.md) recorded a missed telemetry deadline and a rejected Return after a brief ambiguous view. The aircraft can still require pilot intervention. These tests used synthetic observations.

## Flight behaviour in 5.6

The bird selection and camera model work as before. [Distance control](DISTANCE56.md) uses closing speed to slow earlier, allows a longer path around a sustained turn when further slowing is limited and reduces an excessive speed demand if the aircraft is losing height.

The [local planner](local_guidance.py) scores the preferred path and alternatives for clearance at the next scan. It can start a diversion before the direct route becomes blocked. A recent lost sighting can rule out a route. It cannot provide a steering target. The pilot can still take over.

If all three turn searches fail, the planner can make **one additional check** of trusted three-dimensional obstacle columns. It uses all retained measured points and the largest uncertainty in the column to distinguish map rounding from actual occupied space. It runs the route checks again on the same scan, without acceleration. A tagged or unmeasured obstacle cannot be cleared this way. If the route is still blocked, the separate [automatic Return check](route_recovery.py) can reject recovery, for example when bird separation remains unresolved.

The flight log records `reserve_turn` for early diversion and `column_retry` when the planner checks the stored point extents after exhausting local routes. [Partial obstacle returns](../sitl/LIDAR56.md) and [time alignment](../sitl/TELEMETRY56.md) have separate checks. See the [5.6 experiment](../sitl/RESULTS56.md) for what was measured in simulation.

## Flight behaviour in 5.5

The planner retains additional speed margin during bank and climb. On a continuous track with stable drift it can request a bounded correction when the bird remains farther away than the uncertainty interval explains. It does not use this correction to bypass a minimum range, uncertainty veto or failed path check.

When exporting **Flight review**, choose how far either side of the goal counts for the report. The output shows total following time, time near the goal and the shorter interval supported by reported range uncertainty. A gap of 250 ms or longer receives no credit. For the command line, use `python3 guidance_review.py guidance.jsonl report.html --tolerance 3` for a ±3 m review. Neither the file nor the tolerance changes flight behaviour. An observation interval still needs visual review for individual identity.

See the [5.5 test programme](../sitl/CAMPAIGN55.md) for what has been tested on the generic PX4 airplane.

## Flight behaviour in 5.4

**Airspeed.** [The planner](local_guidance.py) now limits repeated reductions in the airspeed request during tracking, acquisition and a pause. The margin is two response times multiplied by the permitted change per second, capped at 35% of the difference between cruise and minimum airspeed. The floor cannot exceed the previous request. On a continuous close track with extra measured speed and no pending sighting or ongoing vertical maneuver, the planner can release up to a quarter of that margin. It gradually restores the normal lower bound as the range recovers, without forcing a higher request. A brief dip in measured airspeed can therefore leave a higher requested speed in place. The command can still decrease toward that floor. The planner also smooths the bird's predicted height before applying climb limits. The collision planner still checks the observed geometry directly.

This can cost distance accuracy when the aircraft closes on a slow bird. Airspeed and ground speed differ, especially through a turn in wind. Check `feedback.slowdown_limited`, requested and measured airspeed and measured range together. A measured speed below the configured limit still ends guidance. No speed margin can guarantee the selected distance.

**Keeping the camera on the bird.** When a crosswind turns the aircraft nose away from a visible bird, the planner can bias its preferred ground course by up to 8°. It requires a fitted track and stable drift estimate. Both the turn and the speed must still pass the ordinary path checks. This cannot keep every bird in the camera view. The flight record shows the preference before obstacle screening in `feedback.view_adjustment_rad`.

**Tracking.** After a visual interruption the controller drops the old motion fit, retains the exclusion around the previous sighting and requires fresh observations. A turn or height change can display AVOID while the fit rebuilds. The [5.4 audit](../sitl/validate.py) now checks the frames, identity, generation and timing behind each recovery, including recoveries during an avoidance maneuver. This is a change to how the test verifies the controller. Live same-bird identification still needs validation.

**Telemetry.** [The survey driver](integrated_session.py) can wait up to 50 ms for a lagging PX4 pose while keeping the original frame and sweep. It still checks their ages before transmission. [The command link](runway_link.py) repeats the pre-send checks if new telemetry arrived during review. Fresh attitude and position messages arriving separately get up to 20 ms to form a usable pair. A transient veto, failed review, missing update or missed deadline prevents transmission. A written command is never repeated to resolve a timing issue.

**Landing.** The [wind campaign](../sitl/README.md#flight-tests-in-54) changes the flare in the simulator. The station does not upload those settings to PX4. Use independent measurements for first contact, distance travelled after contact and distance between the stop and the original landing point.

## Flight behaviour in 5.3

In 5.3 the station retained the previous speed controller. The simulator could optionally test a [guidance change](local_guidance.py) that limits further reductions in requested airspeed near the approved lower bound. The experimental reserve is two or four response times multiplied by the permitted speed change per second, capped at half the difference between minimum and survey airspeeds. The floor is also capped by measured speed and the previous request, so this adjustment cannot itself ask for acceleration. Existing rate, separation, trajectory, energy and measured flight limits still apply. The log flag `feedback.slowdown_limited` marks a changed request. The reserve can increase range error. It cannot prevent every low-speed event.

**Hand + belly** reads four more PX4 parameters when checking a [terrain-relative glide](FIELD_PLAN.md#landing-height-reference). The [wind experiments](../sitl/README.md#wind-and-sensor-tests-in-53) set parameters only in a local simulator child. No simulator speed or landing settings are copied to an aircraft.

## Landing changes in 5.2

**Hand + belly** and the site builder now include a [terrain-relative glide option](FIELD_PLAN.md#landing-height-reference). The setting belongs to the field station and is off by default. It requires a reviewed level final approach, downward ranging and a matching setup on PX4. The option changes the required readback. PX4 controls the descent and flare. The app still observes the approach and checks landing, disarm and stop without taking over from PX4.

The [repeated simulation audit](../sitl/README.md) measures first contact separately from sliding and stopping. It checks which height reference the simulated aircraft followed and compares the height-rate response in the survey and on final approach.

## Flight behaviour in 5.1

- **Holding the selected distance**. Once tracking is continuous, [flight dynamics](flight_dynamics.py) corrects persistent disagreement between requested and measured airspeed. It increases the response to a widening gap outside the range uncertainty. The controller discards this correction on interrupted tracks and after diversions. Minimum separation, speed, turn and rate limits still take priority. A fixed wing can lose distance control in a turn or when the bird flies outside its speed envelope.
- **Vertical avoidance**. The [height map](vertical_guidance.py) retains obstacle heights in metres above mean sea level. The [planner](local_guidance.py) screens the volume between measured, previous, projected and requested heights. It withholds acceleration and still requires a usable horizontal route until the measured altitude clears the obstruction. [Read what the scanner must observe](AVOIDANCE.md).
- **Exhausted routes**. If the automatic survey loses every local route, the [return guard](route_recovery.py) checks for conflicting contacts, unresolved bird positions and stale evidence before the single PX4 Return request. This closes the survey. The independent pilot stays responsible if those checks fail. Pilot mode never makes this request.
- **Flight review**. The height chart compares requested and reported changes relative to the first recorded survey altitude. The counts show how many requests asked for climb, descent or hold during avoidance. They do not count distinct obstacles.

## Flight behaviour in 5.0

- **Speed and turning**. [Flight dynamics](flight_dynamics.py) measures the change in 3D separation from the fitted bird velocity and aircraft ground velocity, including climb. A distance error inside the stereo uncertainty interval calls for no correction from distance alone. The opening rate still matters. Motion relative to the air is approximated from reported airspeed and attitude. A stable tailwind estimate on the next heading, gusts, uncertain range and turns can reduce acceleration. These estimates never enlarge the tested envelope. Course smoothing precedes obstacle checks. The independent airspeed and altitude rate limits apply on every step.
- **Weak contact**. A missing measurement clears the motion fit. Camera and aircraft observations that cannot be aligned reject the request. The old location and its projected motion each constrain the next turns. After at least one second, release requires a compatible appearance encounter and fresh motion consistent with the earlier projection, or clearance beyond the local horizon. A lost contact that remains too close can require takeover. The model cannot bound arbitrary motion of an unseen animal. An uninterrupted new sighting needs at least four measurements spanning at least 0.35 seconds. If the aircraft must divert, AVOID takes precedence in the display.
- **Route checks**. [Avoidance](AVOIDANCE.md) examines two finer sets of intermediate turns when all coarse options fail. An unknown corridor stays unavailable. Planner rejections retain scan evidence separately from transmitted requests.
- **Battery**. [Flight health](flight_health.py) checks the lower reported battery percentage. A positive reported time estimate adjusted for reserve must cover the configured launch and recovery allowances before launch. In flight, recent and longer draw estimates can also shorten the survey. An unknown estimate leaves the original percentage checks in force. A return trigger stays latched. The time allowance cannot account for every wind or load change.
- **Landing**. The passive watch records a late crossing when PX4 still reports flight beyond the expected contact radius on final. A delayed land detector can flag part of the slide. The watch can confirm neither the exact touchdown nor the cause. The independent simulator audit uses ground truth.

## Records and verification

In the chosen output folder, each camera session creates its own survey_camera folder. Review the video, observations.csv, sightings.csv, association.csv, stereo_positions.csv and manifest.json. After the disarmed checks, guidance.jsonl records settings and the reviewed model and fence hashes. Each sent packet has its sequence, status, sensor times, aircraft state, scan summary and requested command. PRIMING and READY rows are previews. ACTIVE rows record requests. Both automatic modes record launch, handover, return reason and landing evidence. The hand-launch workflow also logs received launch events. It contains sensitive site coordinates. Compare with PX4 logs to see what the aircraft actually did.

Run the [software checks](../README.md#run-the-software-checks). The [hand-launch regression](test_hand_launch.py) covers hand launch, a missed launch, detector mismatch, a separate patch and sliding after disarm. The [runway regression](test_runway_session.py) uses a scripted MAVLink 2 peer and local mode socket to test arming requests, mission transitions, early return, disarm and overrides. The geometry regression uses invented measurements and an idealised level-flight integrator. It exercises turns, speed feedback, range recovery, a static point obstacle, delayed response and search in a small fence. It cannot validate camera accuracy, Livox coverage, the flight dynamics or a working DDS connection.

Before relying on the integration, build the node against the pinned dependencies and verify mode registration, command response, independent takeover and loss handling with PX4 software and hardware in the loop. Use an isolated test setup for simulation. The live sensor input rejects a simulated ROS clock. The separate [SIH adapter](../sitl/README.md) runs only inside the disposable PX4 simulator. Measure end-to-end delay, range accuracy and clearance against independently surveyed references, including blind spots, target loss, low battery, missed sweeps, sensor faults and fence edges. No aircraft-specific flight approval or measured performance comes with this branch.


Choose **Analysis → Flight review** and open the completed **guidance.jsonl** to compare reported airspeed with active requests, range with goal, visual interruptions, sensor ages and the energy estimate. The report excludes geographic coordinates and free-text records. Optional vibration, GPS accuracy, reported wind, voltage, current and battery temperature depend on fresh telemetry. A missing value cannot confirm sensor health. Use **Analysis → Environment review** to check sector gaps and saved obstacle samples. These offline tools send no commands.

For a simulator log, run this from the repository root with a new output filename.

```sh
python3 app/guidance_review.py path/to/trial/sortie.jsonl review.html --synthetic
```
