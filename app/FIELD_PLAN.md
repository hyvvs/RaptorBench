# Hand launch and belly landing

This guide is for the technician preparing the **Hand + belly** profile. The aircraft begins at a surveyed launch point and recovers on a separate, level patch. The approach bearing and touchdown elevation can differ from the launch bearing and elevation. There is no runway or wheel-steering requirement.

**Start can arm PX4. Acceleration can start the propeller.** Disconnect propulsion physically for bench checks. A motor-delay setting or a detector message cannot establish that the propeller is clear. Verify the approved release method with the actual airframe, payload and propulsion system. A rear propeller can intersect the release path or strike the ground during the slide. Do not select this mode for an aircraft without demonstrated hand-launch and belly-landing capability.

## What the operator sees

Open the [Field workflow](INTEGRATED.md) with a saved hand-launch station. The operator chooses **Hand + belly**, reviews the session checks and presses **Start · Arm launch detection** once. The controller reads the mission, fence and parameters before the countdown. The flight command is a standard PX4 Mission start. The onboard fixed-wing detector handles acceleration and motor timing. The app never issues a throttle command for the release.

| Report | Interpretation |
| --- | --- |
| Arming countdown | Stop can cancel the request before it is sent. |
| Armed, detector status unconfirmed | The aircraft is armed. The app lacks a recent detector notification. Do not rely on this as a release cue. |
| Detector reported running | A recent PX4 notification arrived during the active takeoff item. A notification can lag the actual state. |
| Launch detected | The detector reported acceleration or motor enable. The propeller may already be turning. This provides no evidence of liftoff. |
| Monitoring climb | PX4 reports takeoff or flight. The controller still requires confirmation at the survey hold before entering the survey. |
| Disarmed before flight | This session ends. The app sends no second arming request. Verify the actual aircraft before retrieval. |

Detector notifications are optional. The receiver checks the source, packet integrity, boot time and sequence of supported broadcast events. A missing notification cannot create a detector confirmation. The flight transition relies on independent PX4 telemetry. The app can continue a flight already confirmed at the hold if an event was lost. The displayed waiting window starts at the command request, while the actual preflight disarm timer is owned by PX4. A timeout never guarantees stopped motors.

## Final approach warning

**APPROACH DEVIATION** means at least one sampled position reached or exceeded the lateral limit on final approach. The display retains the warning and largest observed displacement through landing. Patch arrival and disarm confirm the reported outcome at rest only. An aircraft may arrive on the patch after a substantial deviation.

The [passive monitor](approach_watch.py) starts after an acknowledged Return and a confirmed PX4 mode change. It checks recent positions received after the return request while airborne or landing, on mission item index 4. To avoid reporting the recovery orbit as a deviation, the aircraft must be below the approach altitude by more than both the surveyed vertical tolerance and `NAV_FW_ALTL_RAD`. The projection must fall between the orbit exit and the end of the landing patch. The monitor measures displacement perpendicular to the planned tangent through touchdown. The limit is half the clear approach width minus the plan's horizontal margin.

The first crossing adds a separate `approach_alert` event to `guidance.jsonl`. Positive cross-track values are right of the inbound path. The landing event contains an `approach_review` summary with a sample count, peak absolute displacement and a status of `deviation`, `sampled` or `unobserved`. Missing or stale evidence can leave part or all of the final approach unobserved. Even a sampled approach can miss excursions. Review the actual aircraft logs.

The alert cannot steer, abort the landing or send additional requests. It leaves the existing landing monitor active. An independent pilot must monitor recovery and respond to deviations.

## Landing height reference

Under **Hand + belly**, the optional **Use terrain-relative glide** checkbox selects which PX4 configuration the station expects. Existing stations keep the original setting. Changing this option clears the site and launch approvals. Save the choice with the station for repeated visits. The separate automatic runway workflow is unchanged.

| Setting | What PX4 uses | Site requirement |
| --- | --- | --- |
| Unchecked | The planned landing altitude for the approach and the terrain estimate for flare | A surveyed launch and landing height reference and reliable terrain sensing for flare |
| Checked | The terrain estimate for both descent and flare | Reliable downward range and level, clear terrain throughout final, including the area before the patch |

A level patch at the end of a slope is insufficient for the second option. An abrupt change in terrain can change the altitude request. Trees and tall grass can change what a downward sensor measures. The forward bird cameras and survey obstacle map cannot provide this height reference. The operator must establish which sensor and mounting support the estimate for the actual aircraft.

**Check local hand-launch plan** displays the expected terrain and abort settings. Start reads them from PX4 and rejects a mismatch. The desktop app does not set gains, install firmware or move the landing coordinate. The requested profile and measured parameter values appear in the hand-launch review record. The simulation also uses a [separate PX4 candidate for final approach](../px4/README.md#terrain-relative-final). Checking the box alone cannot establish that the autopilot includes this change.

First contact and final stopped position have different meanings. Continue to allow for dispersion and the measured slide distance. A confirmed stop near the mark cannot establish touchdown accuracy.

## What the site survey must establish

- Mark the launch point and measure its elevation in metres above mean sea level (AMSL). Check actual PX4 home and GNSS against this mark. Keep the release corridor clear for the full width and length of the initial flight and climb.
- Survey a **separate** landing patch with a level, unobstructed surface suitable for the airframe. Measure its own elevation. Locate the intended touchdown point and mark clear distances before and after it along the final approach direction. Check the full lateral width, including expected touchdown scatter, slide and wing clearance.
- Verify that the complete orbit, tangent approach, flare, slide and missed approach clear the launch crew, observers, vegetation and terrain. Keep the recovery area unoccupied. Check wind suitability independently for both headings.
- Use one fixed convex polygon or circle with no exclusions and no rally points. A return from any survey location may involve a climb in an orbit followed by direct flight towards the landing pattern. Survey the whole volume across the permitted altitude band and the lower launch and recovery paths. If obstacles require exclusions, keep them and select another site for this workflow.
- Confirm an independent RC pilot takeover mode, functioning physical airspeed sensor, GNSS, surveyed height reference, accurate attitude, battery health, communications and a tested downward terrain estimate for flare. Test missing terrain data, abort behaviour and independent pilot takeover. The forward Livox survey stream does not supply a landing altimeter. During PX4 launch and recovery the survey planner does not steer around new obstacles.

## QGroundControl mission

Use the PX4 fixed-wing vehicle type. Save a QGroundControl Plan v1 with mission v2 and geoFence v2. The planned home is the **launch point**, with its surveyed AMSL elevation. The local plan, PX4 mission, fence and empty rally set must agree. Raptor Bench reads the installed plan. It does not write mission items, parameters or the fence.

All navigation heights in the mission use **metres relative to home**. The app's elevation and flight-band entries use **metres AMSL**. For Takeoff, Loiter Unlimited and Loiter to Altitude, subtract launch elevation from the intended AMSL height. For Land, subtract launch elevation from the **surveyed landing patch elevation**. Zero relative landing altitude is correct only when the two elevations agree.

| PX4 sequence | Item | How to place it |
| --- | --- | --- |
| 0 | Takeoff (22) | Ahead on the true throw bearing, after the release segment with enough distance for the measured climb. Set the mission pitch field to zero. PX4 controls takeoff pitch separately. |
| 1 | Loiter Unlimited (17) | Centre beyond the climb with a nonzero signed orbit radius. Use the same height as Takeoff, at the study's survey elevation. PX4 holds here until the controller changes mode. |
| 2 | Land Start (189) | Mission frame with all seven parameters zero. This marks the recovery sequence used by Return. |
| 3 | Loiter to Altitude (31) | Centre of the descending approach orbit. Use heading required, signed radius, unused field zero and tangent exit enabled. |
| 4 | Land (21) | Nominal touchdown inside the surveyed patch at its own relative elevation. Use normal landing, with no precision-landing option. |

Five simple items or two simple items followed by a QGroundControl v5 relative fixed-wing landing pattern are supported. For the latter, use `fwLandingPattern` version 2 with Loiter to Altitude enabled. Disable speed changes and photo/video stop actions. Check that the generated sequence is exactly the five commands above. Extra actions interrupt the expected readback.

For technicians checking the saved JSON, simple items use `type = SimpleItem`, `autoContinue = true` and a seven-entry `params` array. Use frame 3 for relative coordinates and frame 2 for the non-position marker. A blank yaw is JSON `null`. It must match the onboard readback.

| Command | Params 1–4 | Params 5–7 |
| --- | --- | --- |
| 22 | 0, 0, 0, blank or 0 | Takeoff latitude, longitude, relative height |
| 17 | 0, 0, signed radius, blank or 0 | Hold latitude, longitude, relative height |
| 189 | 0, 0, 0, 0 | 0, 0, 0 |
| 31 | 1, signed radius, 0, 1 | Orbit centre latitude, longitude, relative height |
| 21 | 0, 0, 0, blank or 0 | Contact latitude, longitude, relative height |

Positive radius means clockwise. Looking towards touchdown along the final approach, the orbit centre is on the right for clockwise travel and on the left for counterclockwise travel. **Compare the computed approach bearing with the actual surveyed direction.** The line from the orbit centre to Land does not give the final heading. The tangent depends on the radius and its sign.

## Measurements for the field profile

Use measurements for this specific aircraft, payload, site, surface and wind envelope. The test data in this repository are synthetic.

| Fields | Meaning |
| --- | --- |
| Throw bearing and alignment error | Degrees clockwise from true north, and maximum allowed angular error in degrees. The estimated aircraft heading at launch is checked against this bearing. |
| Distance before steady climb and clear launch width | Maximum forward distance in metres from release through acceleration detection, motor delay and transition to established climb. Width is the full unobstructed corridor in metres. Include position uncertainty, body dimensions, wing sweep and likely drift. |
| Climb and landing slope | Demonstrated sustained climb and maximum approved final descent in degrees. Convert any percentage grades to angles before entry. |
| Worst slide and scatter radius | Maximum distance travelled on the ground after contact, and the radial uncertainty of the contact location. Include surface variability and observed lateral deviation. |
| Clear width and patch lengths | Full unobstructed width in metres from the orbit exit through the landing patch. Measure clear patch distances both before and beyond the intended touchdown, along the computed bearing. |
| Patch elevation, position and height tolerances | Patch elevation in metres AMSL. Horizontal start tolerance and vertical uncertainty in metres. Include actual estimation and survey error. |
| Return battery | Percentage above the study's minimum reserve. Budget for the farthest return, wind, climb, descending orbit, go-around and reserve. |
| Launch and recovery timeouts | Seconds through confirmed survey handover, and through Return, contact, stop and disarm. Allow for real flight, setup, orbit and verification time. A timeout does not stop the aircraft. |
| Trigger, motor delay and preflight disarm | Use the installed, independently tested forward-acceleration threshold in m/s² and times in seconds. Review the [launch monitor](hand_launch.py) separately. |

## What the software checks

**Departure.** Launch uncertainty and drift over the release distance at the allowed heading error must fit inside the corridor. PX4 v1.17 can use the launch yaw when the Takeoff point is 10 m away or closer. The check requires more than 10 m remaining after the declared release distance and start tolerance. This firmware threshold applies independently of the required climb distance. The rise must fit the measured gradient and vertical-rate limit at the bounding ground speed. The nearest downrange edge of the hold orbit must lie beyond Takeoff by more than one response interval of travel.

**Timing.** The launch budget includes preflight auto-disarm time, trigger duration, motor delay and the shortest transit to the orbit at maximum ground speed. The connected comparison also includes PX4 spool time. These checks can reject clearly insufficient time. They cannot establish that the aircraft will reach the hold or complete the survey handover in time.

**Approach and slide.** For centre-to-contact distance D and absolute radius R, the nominal tangent length is `sqrt(D² − R²)`. The slope calculation reduces available length by twice the start tolerance, touchdown scatter and the full PX4 nudge allowance. It increases the vertical drop by the pre-landing altitude acceptance and height tolerance. The result must fit the tested and PX4 slope limits. The patch must contain the study margin, start tolerance, scatter and nudge on both sides and before contact. The distance beyond contact must also cover the slide. The entire approach, slide and orbit are checked against the declared crew corridor. Position confirmation after stopping checks the oriented rectangle with clearance and the surveyed elevation.

**Return.** The planner reserves the study margin plus start tolerance, travel during one response interval and a complete turn diameter using the larger of the measured turn radius and PX4 default loiter radius. The geometry review additionally checks orbit discs and patch corners. Both orbits must fit the survey height band with their applicable vertical tolerances. The loaded file preview cannot include onboard settings. A connected readback may therefore reject a plan that passed the preview.

## PX4 installation checks

| Parameters | Required by this workflow |
| --- | --- |
| `FW_LAUN_DETCN_ON`, `COM_THROW_EN` | 1 and 0 respectively. Use the fixed-wing acceleration detector. The multicopter throw feature has a different arming sequence. |
| `FW_LAUN_AC_THLD`, `FW_LAUN_AC_T`, `FW_LAUN_MOT_DEL` | All positive and matched against the technician's tested acceleration, duration and delay. The software supplies no default release settings. |
| `FW_THR_IDLE`, `FW_THR_MIN` | Both 0. Verify the actual ESC, output mapping, propeller clearance, flare and power behaviour. A zero command can still map to an armed motor minimum. |
| `COM_DISARM_PRFLT`, `COM_SPOOLUP_TIME` | The measured preflight timeout must be enabled and match the station. The app includes PX4 spool time in the launch budget. Cancelled or missed launches always require an independent disarm check. |
| `RWTO_TKOFF`, `FW_W_EN` | Both 0. Hand-launch detection and wheel-free landing are separate from the runway profile. |
| `FW_LND_TD_TIME` | −1 to disable the timed transition to runway pitch clamping. The airframe must support staying in flare through belly contact. |
| `FW_LND_USETER`, `FW_LND_ABORT` | Terrain mode 1 for flare only or 2 for the reviewed terrain-relative glide. Both require abort mask 3 for missing and lost terrain. |
| `FW_LND_FL_TIME`, `FW_LND_FLALT`, `FW_LND_FL_SINK`, `FW_T_SPDWEIGHT` | With terrain-relative glide enabled, read the configured flare time, minimum starting height, sink request and speed weighting. Review them against the tested airframe profile. The station checks ranges and displays the values. A configured sink request cannot establish the measured impact speed. |
| `FW_T_HRATE_FF`, `FW_T_ALT_TC`, `FW_LND_THRTC_SC` | Read for terrain-relative glide. The log records the configured height-rate feedforward, time constant and low-height multiplier. The flight review checks parameter ranges. This cannot verify the actual response. |
| `FW_LND_ANG`, `FW_LND_TD_OFF` | PX4 landing angle limit in degrees must accommodate the screened slope. Allow for the entire configured lateral touchdown offset in metres. |
| `RTL_TYPE` | 1, with a valid mission landing and empty rally set. |
| `RTL_RETURN_ALT`, `MIS_LND_ABRT_ALT` | Metres above the **landing point**. The planned minimum return must clear the approach and remain below the ceiling with tolerances. The minimum go-around altitude must fit the surveyed band. PX4 can retain a higher current altitude. |
| `NAV_LOITER_RAD`, `NAV_FW_ALT_RAD`, `NAV_FW_ALTL_RAD` | Default orbit radius must accommodate the tested turn. Ordinary and pre-landing altitude acceptance consume vertical clearance. All use metres. |
| `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST` | Any active home-distance limits must contain the area and altitude envelope with home tolerances. The onboard fence geometry and action are checked separately. |
| `COM_DISARM_LAND` | Positive automatic post-landing disarm delay shorter than the recovery timeout. Independently confirm actual propeller stop before collection. |

The geometry tests use [invented plans and encoded packets](test_field_plan.py). They cannot determine surface quality, validate a release or prove launch, landing or recovery performance. Verify the integrated system in an isolated test environment before relying on any flight behaviour.

Reference implementation and documentation include PX4 v1.17 [takeoff](https://docs.px4.io/v1.17/en/flight_modes_fw/takeoff), [mission landing](https://docs.px4.io/v1.17/en/flight_modes_fw/mission), [return](https://docs.px4.io/v1.17/en/flight_modes_fw/return), [parameters](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference), [fixed-wing mode manager](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/fw_mode_manager/FixedWingModeManager.cpp), [RTL destination selection](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/rtl.cpp) and [QGroundControl landing item expansion](https://github.com/mavlink/qgroundcontrol/blob/v5.0.8/src/MissionManager/LandingComplexItem.cc).


The hand-launch status monitor follows the PX4 v1.17 [launch detector](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/fw_mode_manager/launchdetection/LaunchDetector.cpp) and [Commander auto-disarm logic](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp). Review [the scripted flight tests](test_hand_launch.py) for the distinction between detector activity, flight, landing and disarm.
