# What needs the aircraft?

These checks separate data, equipment, site and flight requirements. The desktop tools and PX4 simulation use synthetic evidence. Test results belong to a specific airframe, payload, firmware revision, model and site. Save those identifiers with the evidence.

**Resolve automatic recovery in simulation first.** The [baseline test](sitl/baseline.json) stopped on the landing patch after leaving the planned final approach by a large margin. Verify the autopilot's actual final segment against the surveyed geometry across different return locations, wind and offsets before moving beyond simulation. A desktop alert or a change to the simulator alone cannot correct installed firmware.

## Checks added for 5.5

| Requires physical evidence | What to measure |
| --- | --- |
| Final V-tail aircraft | Weigh the assembled aircraft. Measure its balance point, control travel, thrust, motor delay and power draw. Check stall, turn and climb performance across payloads against the model. |
| Stereo pair and selected model | Measure lens alignment, timestamp skew, field of view, range error and interval coverage at known distances. Test against independently labelled recordings of the intended species, lookalikes, crossings and backgrounds. |
| Scanner and mounting | Map the actual blind sectors, returns from branches, low-contrast obstacles and narrow wires, motion distortion, packet gaps and end-to-end delay. Check that the installation covers the planned turns. |
| Battery and compute | Log current, voltage, temperatures, thermal throttling and processing deadlines under simultaneous camera, storage, inference and scanner load. Verify the return allowance against measured consumption. |
| Controller integration | On a motor-disabled bench verify PX4 version, wiring, V-tail mixing, failsafes, pilot override, command timing and recovery handover. Recheck with the final airframe and supervised tests. |
| Launch and belly landing | Measure the release detector, propeller clearance, touchdown, bounce, deceleration and final rest across actual surfaces. Validate landing-site survey accuracy and clear approach paths. |
| Study quality | Independently measure sound and possible behavioural effects. Validate species, individual continuity and observation quality against independently reviewed footage before relying on flight-derived behaviour statistics. |

The [5.5 simulator](sitl/CAMPAIGN55.md) does not calibrate these values. The actual field setup, test permissions and observation protocol remain site-specific.

## Checks added for 5.4

- Measure time from exposure, scan and aircraft sampling through inference, transport, command receipt and measured response. Exercise late, bursty and frozen packets with the actual flight controller. Confirm that pilot override during a wait prevents further requests.
- Verify the speed margin with the installed pitot, payload and measured speed envelope. Check both the slowest measured speed during a vertical maneuver and the closest approach to an inanimate moving reference. Repeat with wind from different directions.
- Record every interruption through the first correct motion estimate, including simultaneous avoidance. Confirm the identity independently with a labelled sequence. The PX4 simulation uses synthetic observations and cannot establish re-identification accuracy.
- Measure contact, slide and stop on representative surfaces. SIH's ground model cannot determine the required length of a real landing patch. Measure airframe loads and propeller clearance separately.

## Checks added for 5.3

Use the [flight controller test plan](sitl/TEST_PLAN.md) and resolve all unexplained stops before flight trials. Passing the software tests does not establish a field wind limit.

- Measure command delay, actual speed response and minimum airspeed through turns, climbs and tracking interruptions. Repeat the preflight and return checks under peak logging, inference and telemetry load. Record all rejected requests.
- Test the physical launch procedure after loss of each sensor, including signals that are plausible but frozen. The simulated throw can be withheld by the test. The pilot controls a real release.
- Check actual clearances with surveyed obstacles. Compare commanded turns with measured lateral movement and confirm the installed scanner observes both high and low obstructions.
- Confirm the flare and energy settings on the actual firmware. Use independent height, descent speed, contact, slide and load measurements. Surface gusts, slopes, payload and mass distribution are not represented in the current level-plane simulation.

## Checks added for 5.2

- Establish a reliable ground-height reference for the entire straight approach. Compare the downward range and PX4 terrain estimate against surveyed heights over the actual surface. Include changes in attitude, sensor dropout and the transition to flare.
- Record first ground contact and the stopped position independently of the autopilot’s delayed landed indication. Measure both along-track and lateral error. Repeat at representative masses, centre-of-gravity positions and winds. Keep the existing clearance, abort and takeover provisions throughout validation.
- Verify that the tested firmware has the intended response only during the approved phase. Review the [PX4 candidate](px4/README.md#terrain-relative-final) and check terrain loss and go-around behavior with hardware in the loop. The SIH result cannot establish an airframe’s landing dispersion, slide distance, sensor coverage or propeller clearance.
- Reproduce the [sensor timeouts after arming](sitl/incomplete52.json) on an isolated bench with propulsion physically disconnected. Confirm how the controller prevents an unintended launch, how the operator cancels and how disarm is verified if the companion shuts down or telemetry is lost. The last telemetry in both interrupted simulations still showed armed on the ground.
- Compare descent speed just before contact with the actual airframe’s tolerances. The fixed-wing SIH ground model can allow a simulated aircraft to descend below the nominal surface before it stops vertical motion. Review flare, attitude and landing loads separately from horizontal accuracy.

## Checks added for 5.1

- Compare measured stereo distances against independently surveyed positions at multiple depths, angles, light levels and motion speeds. Report camera error separately from the controller’s ability to maintain distance. Test wind, latency and prolonged loss of the selected bird on a controlled substitute.
- Measure the installed scanner’s coverage through pitch and bank. Verify the vertical transform, blind areas, sensor timing and sample spacing with measured obstacles above and below. Verify actual climb, sink, overshoot, speed response and minimum clearance in the intended flight envelope.
- Check every return volume, including intermediate turns, return altitude, approach and slide. Test the reviewed PX4 and ROS 2 configuration on the bench, including pilot override, missing coverage, stale data and conflicting obstacles. Check the true landing footprint over repeated trials. [Simulation](sitl/README.md) cannot measure these properties on the airframe.

## Findings from 5.0

The [simulation records](sitl/README.md) report lateral approach, touchdown, slide and stop separately. The optional [Navigator change](px4/README.md) retained the expected approach tangent in SIH. Three runs missed the target radius despite small lateral errors. Flight five used a second change that forwards the low-height request to PX4 energy control. Its 6.84 m touchdown error is one observation. Repeating an approach across different altitudes, noise and winds is still necessary. Do not copy simulator settings into an aircraft profile.

The [flight review](app/INTEGRATED.md#records-and-verification) compares requested speed, reported speed and stereo distance. The comparison needs an independent distance reference to establish accuracy. Use the [session dashboard](app/RESEARCH.md) to review time gaps and appearance changes before trusting an annotation.

## Can be done before you have a drone

| Need | Evidence to collect |
| --- | --- |
| Bird and behaviour labels | Biologist-reviewed footage with examples of each species and behaviour, lookalikes, groups, occlusions and empty frames. Keep individuals and recording sessions separate between training and evaluation. Use [the training tools](app/RESEARCH.md) with your data. No validated wildlife weights ship with this repository. |
| Recognition accuracy | Report misses and false alarms per class, effective detection distance and identity changes per sighting. Compare automatic behaviour suggestions with independent human annotations. You can begin with existing recordings. |
| Installation | [Check the host](app/DEPLOYMENT.md), build and test the ROS 2 node, and exercise the real DDS transport on a compatible Linux host. The [PX4 test](sitl/README.md) uses a native simulator adapter in place of ROS 2. |
| Site preparation | Survey the intended release and recovery locations and obstacles. Generate a [candidate mission](app/SITE_BUILDER.md) and [review the corridors](app/CORRIDOR_REVIEW.md). Final acceptance needs aircraft measurements. |
| Additional engineering | Live hardware gimbal driver, validated vertical avoidance, and live obstacle-aware replanning during launch and landing remain outstanding. Gaps in lidar returns can stop the survey. Loading the final mission and fence still requires QGroundControl. |

## Need real components, even before assembly

| Equipment | What the simulator cannot measure |
| --- | --- |
| Flight controller and receiver | Exact board support, firmware, independent pilot mode switch, link-loss behaviour, serial and DDS rates, mission and fence readback, and actual external mode entry and exit. Exercise hardware-in-the-loop before flying. |
| Stereo pair | Sensor synchronisation, focus, camera calibration, usable range and error at multiple independently measured distances. Repeat on moving inanimate targets. Test low contrast and different light conditions. |
| Livox sensor | Exact model and driver compatibility, timestamp behaviour, blind regions, sample density and reliable clearance evidence. Collect native scans of known obstacles, open sky, grass, foliage and narrow objects. |
| Companion computer | Sustained processing latency with both sensors, inference, recording and guidance running together. Measure frame gaps, storage speed, heat, power consumption, boot behaviour and link recovery. |
| Optional second camera | Mount offsets, mechanical stops, stabilisation, feedback and response delay. The [pointing utility](app/TRACKING.md) outputs requests only. Keep the calibrated stereo pair fixed. |

## Need the assembled aircraft

- [ ] Weigh the complete aircraft with the battery, sensors, computer, antennas, cables and mounts. Check balance, structural loads, cooling, vibration and power draw. The early 700 mm span and 3 kg estimate do not establish payload capacity.
- [ ] Verify the actual V-tail control allocation, deflection directions, servos, motor controller, power supply, GPS, airspeed and terrain-height sensor. Keep propulsion disconnected for bench checks.
- [ ] Establish rear-propeller clearance throughout release, flight, touchdown and slide. A low throttle request cannot tell you whether the propeller has stopped.
- [ ] Validate alignment of the installed camera and scanner against the aircraft body. Measure timing offsets, vibration effects, blocked sectors and the effect of banking on scan coverage.
- [ ] Establish a supported launch method and measured detector behaviour, motor timing, release heading error, distance to stable climb and missed-launch handling. The simulated force is specific to the simulator.
- [ ] Measure controllable airspeeds, ground speeds in wind, turn radius, bank, sustained climb and descent, response delay and actual tracking error. Use these measurements to check whether the scanner can see far enough to turn. A 45 m software cap is not a measured working range.
- [ ] Determine endurance, reserve and return energy with the full payload, including an aborted approach. Verify independent pilot takeover and recovery on the installed system.
- [ ] Validate recovery on the intended surface. Measure approach path, terrain height accuracy, touchdown scatter, slide distance, propeller clearance, stop and automatic disarm. The simulated ground contact cannot establish any of these.
- [ ] Compare requested and actual speed, height, course and separation using PX4 logs and independently measured moving test objects. Verify missed detections, conflicting detections, sensor dropouts and abort behaviour under supervision.
- [ ] For the research protocol, verify any claimed acoustic performance with measurements, establish observation distances and stopping criteria, and record responses independently of the tracker.

## Evidence to retain

Save the station fingerprint, approved mission and fence, PX4 parameters and ULog, guidance log, original stereo recordings, calibration and reference measurements, raw lidar captures, association and sighting tables, annotations, test conditions and pilot observations. Keep exact site coordinates and wildlife records in private storage. Recheck affected measurements after hardware, software or payload changes.
