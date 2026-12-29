# Raptor Bench 4.5 • Live PX4 survey

**Experimental software. The live panel sends real MAVLink commands. It has not been tested with PX4 firmware, a physical camera, an airspeed sensor or an aircraft. Keep propulsion disconnected for development. Do not rely on this prototype for flight safety or separation.**

## Study area checks

The separate [Study area](STUDY_AREA.md) window compares a horizontal fence with PX4 without needing a route. The live survey still requires a stored pilot-approved mission. Select your QGroundControl .plan and a positive horizontal buffer in **Area margin (m)**. The controller's stored fence and its breach action are read back before new Mission requests. A mismatch, a conflicting segment or an unavailable position blocks approval. The previous exclusion-only .json is limited to recording and review. It cannot authorize new Mission or speed requests.

Version 4.3 requires affirmative, healthy geofence status in addition to the geometry check. Firmware that does not supply these flags will be blocked. A reported breach blocks new Mission and airspeed requests until the link is re-established and the area verified. A change of flight mode or arming state during authorization, or a sensor fault, can invalidate approval. Check the displayed arming state before confirming anything. A failed event log also blocks new requests. A previously accepted request can persist on PX4.

## Forward view

The live survey still flies only the pilot's stored route. The new forward scene check can warn the pilot and withhold requests. It has **no steering or avoidance authority**. If the panel reports an obstruction, the plane can still continue towards it. Use independent pilot control. Do not rely on the warning to maintain clearance.

**Forward warning (m)** is a separate equipment setting. It does not change the desired bird distance or the biological minimum. It has no preset value. The camera must be able to resolve distances on both sides of the threshold. No tested warning depth exists for this airframe. It would depend on measured airspeed, detection and control delays, bank and turn performance, wind, field of view and range uncertainty.

| Panel reading | What it means |
| --- | --- |
| Possible surface | At least one matched patch has a lower depth bound at or inside the selected threshold. This can include the bird. A recent alert stays visible for three seconds. |
| Forward view uncertain | Missing coverage, unavailable or delayed images, or unusable calibration. A featureless sky can cause this throughout an entire observation. |
| Stereo samples beyond the threshold | Three consecutive frames passed the narrow measurement checks. Unsampled space, occluded objects, thin wires and objects outside the shared view remain unknown. |

The program checks a grid of up to 384 image patches from a synchronized stereo pair before running the detector. It also checks for flat regions between patches. It uses axial depth, measured along the camera's forward axis, which differs from the bird's slant range. The calculation assumes the calibrated geometry is correct. The check runs on each processed frame. It has no independent capture thread, guaranteed response deadline or access to the actual sensor exposure time.

A proximity alert, uncertain scene, out-of-order frame or gap over 0.4 seconds invalidates previous permission. The panel blocks new Mission start and airspeed requests. When usable readings return, prior speed adjustments stay off until the pilot explicitly approves again. It checks permission again after mission readback and immediately before sending. A command in progress may already have reached PX4. Pilot stop and the existing pilot-requested Return control remain available under their normal conditions. Return does not check the actual recovery route.

**Camera-only check.** In Camera + PX4 USB, select a calibrated live pair, enter Forward warning (m), and start observation. This works without a controller or YOLO model. Use a stationary textured panel at independently measured distances to inspect the readings. Recordings include `forward.csv` with frame number, elapsed time, threshold, status, nearest estimated lower depth bound when available, processing delay to the scene check, and message. A blank bound is unknown. This field is optional in the camera station, required in the live survey and entered separately for each session.

## What happens when you select a bird

The camera searches for your selected label while PX4 flies a route already stored on the controller. After you confirm one track on a straight, level leg, Raptor Bench can request bounded changes in airspeed. A bird flying ahead in a similar direction can stay in view longer if these changes help keep the measured gap near your goal. The app cannot guarantee the gap, determine biological identity, turn to reacquire the bird, measure its true speed, or route around unexpected hazards.

| Control | Effect |
| --- | --- |
| Start recording and connect | Opens the selected serial port and local camera, starts recording and loads the trusted detector. No flight request. |
| Read mission | While disarmed, downloads the route and three airspeed parameters. Checks the selected study plan or legacy map and displays the route. No route or parameter changes. |
| Request takeoff | With independent pilot arming and confirmation, checks the plan again and requests PX4 Mission mode with Takeoff active. Launch depends on the configured aircraft. |
| Allow changes | Authorizes speed feedback for one bird track and the current level leg. The pilot supplies the approved low, high and maximum step in metres per second. |
| Stop adjustments | Inhibits new speed requests. An in-progress command can still take effect. PX4 may keep the last requested speed. |
| Stop adjustments and search again | Clears the camera track. A different bird may be selected. A new approval is needed for speed feedback. |
| Request PX4 Return | Requests PX4's configured recovery mode during the confirmed airborne mission. The recovery path depends on PX4 settings. |
| Disconnect | Ends the application link and recording. The aircraft can continue flying. |

The pilot retains independent flight control. Neither the stop button nor loss of the link cancels the mission. A command timeout means the result is unknown. Check the aircraft independently. Never depend on this panel for emergency recovery.

## Choose a bird and distances without changing code

1. Follow the [desktop installation guide](README.md) using the full requirements. Select **Camera + PX4 USB**. The camera station itself remains read-only.
2. Select a live camera number and a trusted local detector. Choose the bird from its own labels. Verify the class and model against the study. A model labelled only “bird” cannot distinguish an eagle from other birds. Leave the extra classifier blank.
3. Choose the calibration for the actual synchronized, forward-facing stereo pair. Enter **Desired (m)** and **Minimum (m)**. The minimum must be positive and below the goal. Both come from you. The software supplies no wildlife distance.
4. Choose **Camera setup → Save camera setup as…**. Use a new filename. Close that station before using **Live PX4 survey…**. To revise a goal, reopen the saved setup, change the values and save another copy. Confirm the label and values when connecting. A .pt model can run executable code.
5. The separate survey panel takes that setup, the forward warning distance, a local map, an output folder and the controller's serial port and system ID. It is intended for integration testing with qualified flight supervision. The same computer needs direct access to the camera and serial link. There is no remote video transport or onboard deployment service in this release.

The detector fingerprint, class and distances are fixed for the session. A clip loaded for review cannot feed the speed controller. The live interface uses the local device index. Verify the camera physically, since a virtual video device can look like a camera. The tracker selects a provisional ID. It may lose that ID, confuse similar birds or range the background inside a detection box.

## How gap and speed interact

The stereo pair estimates a line-of-sight range and an interval from matching image features. Larger disparity generally means a nearer point. Calibration, synchronisation, motion blur, focal length, separation of the two lenses and subject size all affect accuracy. The interval models a pixel error assumption. It does not cover every way a match can be wrong.

On a forward-looking, steady leg the control loop checks at least five consecutive frames over at least one second. The last five intervals must agree on which side of the goal the bird is. If the measured gap is small and still shrinking or steady, it requests less airspeed. If the gap is large and growing or steady, it can request more, up to the approved ceiling. If the gap is already changing toward the goal or the intervals overlap the goal, it waits. Wind and direction matter. No speed adjustment can preserve range through every manoeuvre.

Each request is limited by the approved step and band, with at least two seconds between requests. The band must be above the controller’s minimum and at or below trim. These parameter checks cannot establish a safe operating speed. Every approved value must already be demonstrated safe if retained through later legs. The fixed gains, timing, freshness and quality thresholds are unvalidated engineering assumptions. PX4 controls throttle, pitch and servos. Command acceptance does not prove that the aircraft achieved a speed.

Before another speed request, fresh airspeed telemetry must show progress toward the requested value. The current software check requires at least half the discrepancy to be resolved and times out after six seconds. This is an unvalidated software assumption. Repeated unchanged telemetry must never be treated as confirmation.

**The minimum is an alert and an inhibit.** If the estimate could be at or inside the minimum, the panel stops requesting speed changes and calls for pilot intervention. It does not create an escape path. Loss of the track, stale data, uncertainty, a leg change, pilot mode change or excessive bank also ends adjustments. A frozen display, sensor buffer or delivery delay may conceal old data. Host receipt times do not establish exposure times. Tracking and recording may continue when speed changes stop.

## Integration checklist for the flight team

No aircraft-specific tuning, launch settings, obstacle hardware, controller firmware, airframe definition, mission, model weights or calibration are supplied. A V-tail and an approximate span and mass cannot establish a stall margin, turn radius, launch method or recovery route.

- The integration targets the PX4 fixed-wing standard mode and MAVLink 2 interfaces. It was checked against PX4 v1.17 documentation and source. No firmware version has passed a hardware trial. The local serial interface uses 115200 baud with a dedicated point-to-point connection. The app identifies itself as system 246, component 190. It expects one aircraft with the selected system ID and autopilot component 1. It requires addressed MAVLink 2 acknowledgments. It provides no link authentication or GCS heartbeat. Maintain independent flight supervision and link-loss protection.
- Required messages include HEARTBEAT, SYS_STATUS, EXTENDED_SYS_STATE, MISSION_CURRENT, GLOBAL_POSITION_INT, VFR_HUD and ATTITUDE. The controller must report healthy GPS, differential pressure and RC input. A status flag cannot validate pitot installation or calibration. If any stream is missing or incompatible, check the firmware and configuration separately. Preserve aircraft checks and failsafes.
- Plan and validate takeoff, survey, recovery and geofence independently. The panel only reads existing missions. It supports Takeoff at item 0, at least two simple waypoints and Return or a landing pattern. The accepted landing suffix is landing start, loiter to altitude and land, optionally preceded by Return. It accepts up to 64 items with relative-to-home navigation altitudes. PX4 may require a landing pattern and may reject the plan. There is no automatic mission reset or force-arm command.
- Before a Mission request the panel checks the mission and airspeed parameters twice, compares the map contents and compares launch positions within the smaller of the map margin or 10 m. These checks do not protect against another device changing the plan later. Use an isolated link. A conventional hand or catapult launch still needs the physical launch. An automatic runway takeoff requires suitable hardware and configuration.
- Flight testing would first require aircraft-specific engineering, independent manual override, verification of all failure responses and recovery paths, and trials on the exact firmware and sensors. Validate range error and latency at the intended distances using non-animal references. Verify airspeed control, command persistence, refusal and pilot takeover in a separate PX4 test environment. Nothing in the included tests qualifies a flight.
- The panel does not determine legal authority, wildlife permissions, or a suitable separation for any animal.

## Legacy local obstacle map

The map is a UTF-8 JSON file. Its required fields are a positive horizontal buffer named `margin_m` and an `exclusions` list of circles. Each entry has numeric `lat`, `lon` in decimal degrees and a positive `radius_m` in metres. The following is a fictional data-format example only.

```json
{
  "margin_m": 25,
  "exclusions": [
    {"lat": 1.0123, "lon": 2.0345, "radius_m": 60}
  ]
}
```

All mapped points must be within 10 km of the initial position and within ±80° latitude. A circle touching a buffered segment fails the review. All legacy maps are ineligible for Mission and airspeed authorization. An explicitly empty list screens nothing. The calculation checks straight horizontal lines between the starting position, planned waypoints and, where provided, the loiter centre and landing coordinate. It cannot verify the actual turns, approach, orbit, terrain, wind drift, recovery route or transient obstacles. **There is no in-flight obstacle avoidance.** The stereo warning check is independent of this map. An unobstructed line on this map is insufficient evidence to fly.

## Files and verification

| File | Responsibility |
| --- | --- |
| survey.py | Pilot controls and live preview |
| survey_session.py | Serial and camera workers, recording and permission checks |
| survey_link.py | MAVLink mission readback, mode and airspeed requests, acknowledgments and limits |
| survey_pace.py | Range and image quality checks, airspeed feedback and limits |
| survey_map.py | Local obstacle map screening |
| scene_warning.py | Independent stereo patch matching and uncertainty checks |
| scene_watch.py | Freshness and permissions for the live panel |
| station.py, perception.py, stereo.py | Camera capture, model selection, ID tracking and stereo measurement |

The selected folder receives a dated video and observations directory plus a matching .jsonl event log. Timestamps use the host's monotonic clock. The onboard ULog remains necessary for independent review. The event log is an application record, not a record of aircraft execution. Keep the recordings, locations, mission screen, profiles, map and logs private.

Run the included software checks from the extracted directory with Python dependencies installed.

```sh
python -m unittest discover -q
node test_exercise.js
```

The Python checks include synthetic stereo images, mocked detections, binary MAVLink messages and a scripted peer on a POSIX virtual serial port. The JavaScript checks cover the separate fictional exercise. Neither suite flies an aircraft or runs PX4 firmware.

## Interface references

- [PX4 fixed-wing Mission mode](https://docs.px4.io/v1.17/en/flight_modes_fw/mission), [Takeoff](https://docs.px4.io/v1.17/en/flight_modes_fw/takeoff) and [Return](https://docs.px4.io/v1.17/en/flight_modes_fw/return)
- [Standard modes](https://docs.px4.io/main/en/mavlink/standard_modes) and [MAVLink airspeed changes](https://mavlink.io/en/messages/common.html#MAV_CMD_DO_CHANGE_SPEED)
- [PX4 fixed-wing mode manager](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/fw_mode_manager/FixedWingModeManager.cpp) and [Navigator](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/navigator_main.cpp)
- [PX4 Collision Prevention](https://docs.px4.io/main/en/computer_vision/collision_prevention) describes multicopter operation.
