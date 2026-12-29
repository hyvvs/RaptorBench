# Runway mission setup for a field technician

The experimental runway workflow targets a conventional fixed-wing aircraft on PX4 v1.17.0. **Start can arm the aircraft and spin the propeller.** Keep propulsion physically disconnected during bench checks. A successful file check means the supplied numbers satisfy the checks below. It provides no evidence that the aircraft can fly the mission.

## Decide whether the site and aircraft fit

Use a level runway with the same departure and landing direction, a steerable wheel, tested wheel control and an independent pilot takeover switch. Verify the pitch, steering direction, landing gear, V-tail mixing, acceleration, rotation, climb, turns, flare, braking and automatic disarm on this aircraft. Measure performance with the intended payload, surface and wind envelope. Confirm the runway direction is suitable for the actual wind.

The mission assumes calibrated position and altitude, true heading, measured airspeed, independent RC, battery monitoring and a working terrain estimate for flare. Test the terrain source and both terrain-loss landing aborts on the aircraft system. The forward Livox integration does not provide PX4 landing height. Check the [separate MAVLink and ROS 2 links](INTEGRATED.md) to the same controller, including mission identifiers, home elevation, acknowledgement timing and operator takeover.

**Survey the whole return volume.** PX4 can climb in an orbit at the point where Return begins, then fly towards the landing pattern from any permitted survey position. Use one convex polygon or fixed circle, with no exclusions and no rally points. The flight band between the lower and upper AMSL limits must be clear across that area. Survey the departure, both orbits, final descent, rollout and missed approach down to runway level as appropriate. Reject sites with obstructions in those volumes. Keep existing exclusions where needed and choose another site for this workflow. The live survey planner does not steer around obstacles during PX4 takeoff or recovery.

## Build the local and onboard plans

In QGroundControl select a **PX4 fixed wing**, create a mission, and set planned home at the surveyed start position on the runway centreline. Use the actual elevation in metres above mean sea level (AMSL). Align the physical aircraft there. Confirm PX4 home, the measured aircraft position and the plan agree, including after arming. A change of home can shift every relative mission altitude.

Save a QGroundControl Plan v1 with mission v2 and geoFence v2. Enter all navigation heights **relative to home**, in metres. The application's low, survey and high limits use **AMSL**. For an item at relative height `z`, the geometry check uses `planned home AMSL + z`. Put the fence, mission and empty rally set on the aircraft separately. Select the matching local file in Raptor Bench. The program does not upload the plan or alter PX4 parameters.

Use the following five commands in order. All require auto-continue. The sequence numbers shown are the zero-based PX4 numbers. The unlimited loiter waits for a separate mode change.

| Sequence | QGroundControl item | Required settings |
| --- | --- | --- |
| 0 | Takeoff (22) | Place ahead on the extended runway centreline beyond the usable runway. Set pitch to zero in the mission item. PX4 controls takeoff pitch separately and reads this field back as zero. |
| 1 | Loiter Unlimited (17) | Place the centre farther downrange. Set an explicit nonzero signed radius. Use the same height as Takeoff, corresponding to the chosen survey AMSL. |
| 2 | Land Start (189) | Mission frame, all seven parameters zero. This marks the recovery sequence. |
| 3 | Loiter to Altitude (31) | Heading required, signed radius, unused field zero, tangent exit enabled. Set the orbit centre beside the extended runway centreline on the approach side. |
| 4 | Land (21) | Normal landing with relative altitude zero. Put touchdown far enough along the strip for position uncertainty, with room remaining for the worst measured rollout. |

For a QGC v5 fixed-wing landing pattern, use the relative-altitude, loiter-to-altitude option. Turn off speed changes and photo/video stop commands. The reader accepts the v2 `fwLandingPattern` item when it expands to rows 2–4. Alternatively use five simple items. Check the saved file if QGC inserts extra actions. The supported simple navigation parameters are below. A blank yaw is JSON `null` and must match NaN in the readback.

| Item | Param 1 | Param 2 | Param 3 | Param 4 |
| --- | --- | --- | --- | --- |
| Takeoff | 0 | 0 | 0 | blank or 0 |
| Loiter Unlimited | 0 | 0 | signed radius (m) | blank or 0 |
| Loiter to Altitude | 1 | signed radius (m) | 0 | 1 |
| Land | 0 | 0 | 0 | blank or 0 |

Positive radii mean clockwise. With a clockwise landing orbit, the centre is to the right of the inbound path when facing the landing direction. With a counterclockwise orbit it is to the left. The **tangent** from the orbit to touchdown must enter before the runway start, aligned with the strip. The line from the orbit centre to touchdown is longer than the actual final approach.

## Enter measured runway values

| Fields | Interpretation |
| --- | --- |
| Bearing, length and width | Bearing in degrees clockwise from true north, from 0 up to but excluding 360. Length is usable distance ahead of the start. Width is the full clear width in metres. Allow space behind the start for positioning error. |
| Takeoff roll and landing roll | Worst measured distances in metres from start to liftoff and from touchdown to a complete stop. Account for touchdown scatter in the clearance budget. |
| Climb and landing slope | Demonstrated sustained climb and maximum approved final descent angles in degrees. A percentage gradient must be converted to an angle before entry. |
| Heading, start and height errors | Maximum allowed alignment error in degrees, horizontal start error in metres and elevation tolerance in metres. Include measurement uncertainty. |
| Return battery | Percentage at which a planned return should begin, strictly above the study's minimum battery reserve and below 100%. Establish this from worst-case recovery energy including climb, wind, go-around and reserve. |
| Launch and recovery timeouts | Seconds allowed for launch through survey handover, and for Return through touchdown and disarm. Include checks and orbit time. A timeout ends monitoring or requests and requires pilot intervention. It does not stop the aircraft. |

## Check PX4 parameter readback

These are compatibility checks for this workflow. An aircraft technician must independently configure and verify the actual airframe. The settings below do not determine the correct rotation speed, throttle, steering gains, battery margins or flare behaviour.

| PX4 parameter | Required by the reader |
| --- | --- |
| `RWTO_TKOFF`, `FW_W_EN` | Both 1 for runway takeoff and wheel steering. |
| `RTL_TYPE` | 1 with a valid mission landing and no rally points. The app separately checks that the uploaded rally count is zero. |
| `FW_LND_USETER`, `FW_LND_ABORT` | 1 and 3, respectively. Terrain estimate for flare, with both missing and lost terrain abort conditions enabled. |
| `COM_DISARM_LAND` | Positive delay in seconds shorter than the recovery timeout. |
| `FW_LND_ANG` | Maximum landing angle in degrees, within PX4's 1–45° range and sufficient for the screened final slope. |
| `FW_LND_TD_OFF` | Maximum touchdown offset in metres, within PX4's 0–10 m range. The full allowance is charged against width and final approach distance. |
| `NAV_LOITER_RAD` | Signed default orbit radius. Its magnitude and both mission orbit radii must be at least the demonstrated turn radius. |
| `NAV_FW_ALT_RAD`, `NAV_FW_ALTL_RAD` | Positive vertical acceptance distances in metres, for normal and pre-landing waypoints respectively. Both consume clearance. |
| `RTL_RETURN_ALT` | Minimum return height above the landing point. With this flat strip the minimum AMSL is planned home elevation plus this parameter. PX4 may stay higher if already above it. |
| `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST` | Any active home-distance limits must contain the entire surveyed area and altitude envelope including the specified home tolerances. Match the plan to the installed protections. |
| `GF_ACTION`, `FW_AIRSPD_MIN`, `FW_AIRSPD_TRIM`, `FW_AIRSPD_MAX` | The separate aircraft review requires an accepted fence action and ordered airspeed settings. The application's airspeed band must fit strictly inside PX4's minimum and maximum. Independently check the actual breach response. |

## How to interpret a rejected geometry check

- **Runway and climb.** The horizontal allowance is the study margin plus start error. Half the runway width must cover that allowance and the lateral drift over the ground roll at the specified heading error. The climb distance available is the along-runway distance to Takeoff less the measured roll and start error. The required climb, including height error, must fit the measured gradient and the vertical rate at maximum ground speed. The nearest downrange edge of the anchor orbit must lie beyond Takeoff by more than one response interval of travel.
- **Height.** Planned runway elevation including height error must be below the lower survey limit. Both orbit heights must fit strictly inside the AMSL band after allowing for the checked half-height, elevation error and applicable vertical acceptance. The upper approach tolerance must lie below both the lower takeoff and lower return tolerances. Minimum return altitude must leave the same upper clearance as the anchor.
- **Final approach.** If the orbit centre is distance D from touchdown and radius R, the nominal tangent length is `sqrt(D² − R²)`. The slope test subtracts twice the start tolerance and the full PX4 touchdown offset from that length. It adds landing acceptance and elevation tolerance to the vertical drop. The resulting angle must fit both the tested and PX4 limits. Entry, touchdown and projected rollout must fit laterally with allowances.
- **Return.** The required survey edge reserve equals horizontal allowance plus maximum ground speed times measured response time plus twice the larger of the tested turn radius and absolute PX4 default loiter radius. The check additionally covers each full mission orbit and the runway width. Convexity keeps straight segments between interior points inside the boundary. This does not predict actual flight paths.
- **Readback.** The local preview lacks the aircraft's actual tolerances. The connected comparison checks five mission items, the fence and the parameter set. Navigation coordinates allow one unit of the MAVLink 10⁻⁷ degree encoding for rounding. Geometry is recalculated from onboard coordinates.

## Evidence and limits

[Runway tests](test_runway_plan.py) exercise invented geometry and encoded MAVLink 2 packets, including both orbit directions, incorrect plan fields, changed parameters, impossible slopes and bad runway alignment. These tests contain no aircraft-specific settings to reuse. They do not demonstrate a working installation, a feasible autopilot response or reliable touchdown. Check mode acceptance, home behaviour, sensor loss, return from the boundary, pilot takeover, landing aborts and disarm with the actual PX4 configuration in an isolated test environment.

Relevant references include the PX4 v1.17 guides for [fixed-wing missions](https://docs.px4.io/v1.17/en/flight_modes_fw/mission), [takeoff](https://docs.px4.io/v1.17/en/flight_modes_fw/takeoff), [return](https://docs.px4.io/v1.17/en/flight_modes_fw/return) and [parameters](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference). The implementation follows [PX4 mission feasibility checks](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/navigator/MissionFeasibility/FeasibilityChecker.cpp), [PX4 mission readback](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/mavlink_mission.cpp) and [QGroundControl landing item expansion](https://github.com/mavlink/qgroundcontrol/blob/v5.0.8/src/MissionManager/LandingComplexItem.cc).
