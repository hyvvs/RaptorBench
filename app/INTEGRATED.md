# Integrated survey · 4.7 experimental

**Open Map & aircraft → Integrated survey.** This is the panel that links the camera, Livox and PX4. It has a real aircraft command path. The Python and C++ protocol tests use synthetic inputs. The ROS 2 node, PX4 acceptance, actual aircraft response and sensor performance still need integration testing. Keep propulsion disconnected for bench work.

## Field workflow with a saved station

1. Open **Field → Open station…**. Check the equipment and site. Choose the YOLO model and bird label, then set the desired distance and the smaller minimum distance in metres. The displayed time limit applies to the active survey.
2. Keep the saved site or choose a matching QGroundControl plan for the new runway and geofence. The local plan, mission already on PX4, runway settings and surveyed area must agree.
3. Choose **Automatic runway**. Confirm the bird and equipment, the surveyed flight volume and the clear runway. Press **Start · Arm and fly** once. This can start the propeller. A five-second countdown follows successful preflight checks. **Stop session** can cancel the countdown. There is no second arming prompt.
4. Monitor the reported phase. On a normal run the aircraft takes off, climbs to the survey hold, enters the RaptorBench mode, searches, follows, returns and lands. **Finish & land** requests early recovery during a confirmed survey. The timer or configured return battery threshold requests recovery automatically even if no bird was found.
5. Check the actual aircraft and PX4 status. The app looks for confirmed Return, ground contact, near-zero speed on the runway and disarmed telemetry before reporting completion. A missing confirmation requires independent verification. Never infer a landing from a stopped application.

**Pilot takeover** uses an independent RC mode switch. Stop session only ends the app's output and monitoring. The aircraft may still be flying or armed. A rejected request, missing acknowledgement, pilot takeover or loss of critical telemetry ends the session without a repeated flight command. The controller does not override the pilot to force a return. A fault during launch can leave PX4 flying the mission hold. Verify the recovery switch and PX4's own failure handling before use.

## What happens during a study

| Display | Raptor Bench behaviour |
| --- | --- |
| SEARCH | Uses the measured direction of travel, nearby space, the fence and previously visited cells to choose the next course. The camera looks for the selected label. Search does not require survey waypoints. |
| ACQUIRE | Collects consistent stereo positions of a single bird before estimating its velocity. |
| FOLLOW | Estimates a trailing course, height and airspeed. The desired range and the rate at which the gap changes affect the speed request. |
| AVOID | The preferred path is blocked. The controller chooses a feasible local turn, even if it loses the bird. It evaluates a new path on each sweep. |
| Pilot takeover message | The app stops supplying guidance when it cannot check a path or a required input fails. The pilot must check the actual PX4 mode and take over. |

With **Pilot** selected, the pilot controls launch, selects the mode once and handles landing. With **Automatic runway** selected, PX4 handles takeoff and recovery. The surveyed runway workflow is for a wheeled fixed wing with steering and a verified landing height source. The Livox planner only steers during the external survey mode. It cannot certify clear departure or landing paths. If no sectors are supported at the first hold check and there are no measured contacts within range, the controller can skip the survey and request the reviewed return from the hold. New obstacles or a failure to verify the aircraft state can require takeover.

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

Check the dedicated telemetry stream before a session. It must include fresh HEARTBEAT, SYS_STATUS, EXTENDED_SYS_STATE, BATTERY_STATUS, GLOBAL_POSITION_INT, ATTITUDE and VFR_HUD. Automatic runway also requires periodic HOME_POSITION and MISSION_CURRENT with PX4 mission, fence and rally identifiers. Position and attitude need to arrive close to each sweep. Validate actual rates and latency, including during fence downloads. A working physical airspeed sensor, GPS, independent RC and positive battery health are required. The app uses the measured VFR_HUD airspeed as an equivalent airspeed proxy. Verify its scaling against the installed firmware and sensor.

## Prepare a station once per aircraft and site

1. In **Equipment**, open Camera setup, select a trusted local YOLO detector and a bird from its own labels, choose live stereo and calibration, leave the extra classifier blank and save the profile. Close the camera station and load the profile. Choose a writable recording folder, MAVLink port and system ID, compiled bridge, Livox topic, frame and device ID.
2. On **Field**, choose the [study area](STUDY_AREA.md). Verify both distances. The pilot-selected workflow accepts a fence alone. Automatic runway requires the [mission and runway geometry](RUNWAY_PLAN.md). Upload the validated site mission and fence separately using QGroundControl. No plan or setting is written by the app.
3. Enter **Tested limits** measured for this aircraft and site. For automatic operation enter the **Runway** measurements too. Use **Check local runway plan** before connecting. The check covers file geometry. Only connected checks can compare the actual onboard configuration.
4. Choose **Field → Save station as…**. Store this private JSON file locally. It contains equipment paths, model and label, site references, settings and file fingerprints. Moving or changing the profile, calibration, plan or bridge requires a fresh review. Templates load in Pilot mode, with no saved approvals or connection.
5. For pilot-selected flight, connect while disarmed. Verify the external mode slot and separate recovery switch. After launch prepare in Position or Mission and select RaptorBench with the RC switch when ready. Automatic runway uses the field workflow above.

### How to interpret tested limits

| Group | Meaning |
| --- | --- |
| Airspeed and ground speed | Lower, survey and upper equivalent airspeeds in m/s must lie strictly inside the PX4 speed limits. Use a bounding ground speed including wind. The slew limit controls changes to the airspeed request in m/s². |
| Turns and delay | Use the demonstrated turn radius on the ground, maximum tested bank angle and worst delay from scene measurement to aircraft response. Include transport, inference, guidance, PX4 and roll response. A larger radius or longer delay consumes more of the usable scan. |
| Heights | Low, survey and high altitudes use metres above mean sea level. The vertical rate limit bounds changes to the requested altitude. The checked half-height must accommodate the aircraft, vertical motion and uncertainty. |
| Local path | The path length must exceed the distance travelled during the delay at maximum ground speed plus the turn radius. Path length, horizontal clearance and sensor error together must fit inside the tested range. The software caps the range at 45 m for the [Mid-360L candidate](https://www.livoxtech.com/mid-360l/specs). This cap does not establish a reliable detection distance. |
| Scan geometry | Horizontal clearance includes aircraft size, tracking error and position uncertainty. Account for mounting, timestamp errors and motion during scans in the error allowance. The spacing limits the sampling grid. Small objects can fall between samples. A current independent survey must cover the inner radius throughout the whole study area. A real hit still blocks that space. |
| End conditions | Automatic runway starts recovery on the active time limit, Finish & land or the return threshold above reserve. Reaching the hard battery reserve, a minimum distance crossing or an input fault stops guidance and requires a pilot check. In Pilot mode the timer ends guidance for pilot takeover. |

The 213 m figure in the older guide concerns the next waypoint of one example mission. This panel instead checks a short path repeatedly. Each sweep supplies 72 sectors. Positive returns must support samples across the protected height band along a candidate path beyond the surveyed inner radius. Missing returns do not establish free space. **Open sky, banked turns or a sparse scan may leave no usable path**, even with no visible obstacle. Treat that as a failed sensor or aircraft fit. The controller does not plan a climb over an obstacle, model moving obstacles, guarantee detection of wires or prove that a safe continuation exists beyond the measured horizon.

## How the flight software fits together

| File | Responsibility |
| --- | --- |
| [integrated.py](integrated.py) | Operator panel, profile review, limits and approvals |
| [integrated_session.py](integrated_session.py) | Starts one session, checks freshness, plans on each new sweep, rechecks inputs immediately before sending, logs requests and ends on override or faults |
| [station_preset.py](station_preset.py) | Saves and verifies local station settings without retaining launch approval |
| [runway_plan.py](runway_plan.py) | Checks site, runway, approach and hold geometry against the QGroundControl file and PX4 readback |
| [runway_link.py](runway_link.py) | Extends telemetry with three single-use MAVLink requests for mission start, external mode entry and Return. Monitors acknowledgements, mode transitions and disarm |
| [runway_session.py](runway_session.py) | Coordinates countdown, launch, hold, survey, early return and landing confirmation |
| [bird_stream.py](bird_stream.py) | Camera recording, model digest and class identity, stereo ray and range interval, track breaks and minimum crossing |
| [flight_input.py](flight_input.py) | Reads aircraft state, fence and parameters over MAVLink 2 and verifies the mode transition |
| [livox_input.py](livox_input.py) and [horizon_scan.py](horizon_scan.py) | Receive driver data, check timestamps, level the scan and estimate the sampled space and nearest contacts |
| [local_guidance.py](local_guidance.py) | Search bias, target motion fit, distance feedback, local turn candidates, persistent static contacts, geofence and minimum-distance checks |
| [px4_bridge.py](px4_bridge.py) and [bridge.cpp](../ros2/raptor_px4/src/bridge.cpp) | Send commands over a private socket to a [PX4 fixed-wing ROS 2 mode](https://docs.px4.io/v1.17/en/ros2/px4_ros2_control_interface) that publishes course, AMSL altitude and equivalent airspeed while active |

PX4 runs the lower-level flight and energy controllers. Aircraft setup, V-tail mixing, calibration and tuning belong on the actual autopilot. The app does not directly set throttle or servo positions. The chosen distance is a feedback goal. The airframe may be unable to match a slow, diving or rapidly turning bird. Loss of a usable sighting clears the velocity estimate and returns the planner to search. Reacquisition can select another individual of the same class. The route generator prefers less-visited cells but cannot guarantee complete coverage or a sighting.

## Records and verification

In the chosen output folder, each camera session creates its own survey_camera folder. Review the video, observations.csv, sightings.csv, stereo_positions.csv and manifest.json. After the disarmed checks, guidance.jsonl records settings and the reviewed model and fence hashes. Each sent packet has its sequence, status, sensor times, aircraft state, scan summary and requested command. PRIMING and READY rows are previews. ACTIVE rows record requests. In Automatic runway the same log records launch, handover, return reason and landing evidence. It contains sensitive site coordinates. Compare with PX4 logs to see what the aircraft actually did.

Run the [software checks](../README.md#run-the-software-checks). The [runway regression](test_runway_session.py) uses a scripted MAVLink 2 peer and local mode socket to test arming requests, mission transitions, early return, disarm and overrides. The geometry regression uses invented measurements and an idealised level-flight integrator. It exercises turns, speed feedback, range recovery, a static point obstacle, delayed response and search in a small fence. It cannot validate camera accuracy, Livox coverage, the flight dynamics or a working DDS connection.

Before relying on the integration, build the node against the pinned dependencies and verify mode registration, command response, independent takeover and loss handling with PX4 software and hardware in the loop. Use an isolated test setup for simulation. The live sensor input rejects a simulated ROS clock. There is no bundled PX4 simulator adapter. Measure end-to-end delay, range accuracy and clearance against independently surveyed references, including blind spots, target loss, low battery, missed sweeps, sensor faults and fence edges. No aircraft-specific flight approval or measured performance comes with this branch.
