# Local avoidance during integrated survey

[Integrated survey](INTEGRATED.md) plans a fresh, short path on each new scanner sweep. It checks room for a turn inside the fence and samples the full height interval the aircraft might occupy during a climb, descent or level manoeuvre. This feature is only active during external survey guidance. PX4 controls departure and recovery on the prepared mission.

## What's checked

- [Scan processing](horizon_scan.py) retains the nearest measured horizontal position from each occupied 5° sector before spreading uncertain contacts into neighbouring sectors. A tagged echo can veto a path. Missing returns provide no clearance.
- Each sampled station needs witnesses in every height layer and every angular subdivision. Version 5.0 also checks the actual distance between those witnesses. Two adjoining occupied cells can still have a gap larger than the chosen sampling interval. A gap at one station ends positive evidence along that sector. Reversed estimated sweep times interrupt the session even when host receipt times increase.
- [Motion screening](avoidance_motion.py) places those returns in a common map using the estimated sweep midpoint, pose history and configured position error. Only mutually closest, distinguishable observations form a series. At least four observations across at least 0.25 seconds must show displacement exceeding endpoint errors and a consistent straight-line trend.
- A stationary object can start moving. If the full series fails that motion check, the tracker tests shorter uninterrupted sequences ending at the latest observation. The same minimum time, sample count, displacement and consistency checks apply. The previous projection remains until expiry when a new direction emerges from a shorter sequence.
- A projected region covers the straight-line movement from the latest observation through the estimated response and path travel time. The projection allows for a reduction toward the lower airspeed. It widens with elapsed time according to endpoint errors. A lost or ambiguous series retains its last projection until that forecast expires. All recorded static contacts remain in the map.
- [Guidance](local_guidance.py) tests the desired turn, previous course and a grid of alternatives. If none pass, it tries the angles in between. Each candidate has the same clearance checks. The model tests immediate, half-delay and full-delay turns. If the desired turn intersects a projected contact, the log can report **Projected moving contact**. If no candidate qualifies, this sweep produces no command. A separate [automatic recovery decision](ROUTE_RECOVERY.md) can end the survey and request Return.
- When the preferred path is blocked, the alternative score favours leaving an extra map cell plus measurement uncertainty beside recorded contacts. This is a preference among already feasible turns. It does not change the required margin or force a turn through a blocked sector. A later sweep may still leave no route.
- The bird velocity estimate gives less weight to imprecise measurements. A damped curve tangent can respond to turns and dives when a curve fitted to earlier observations predicts two held-out fixes better than the straight path. Both velocity estimates must pass separation screening. A lost observation stops steering from that sighting. The planner retains an expanding exclusion around uncertain prior locations and can request takeover when separation remains unresolved.

## Close contacts in the 3D map

An occupied grid cell can overlap the current aircraft position after rounding even when its returns are farther away. Every proposed route starts at that same position. In [one tailwind test](../sitl/prerelease54.json) the planner rejected every route near a post. The separate Return check also rejected the request.

Version 5.4 stores the extreme east, west, north and south coordinates of every return in each height column. When a rounded column overlaps the aircraft, the planner can test the circle enclosing those recorded extents. It retains the largest sensor and timing allowance seen in that column and the original aircraft margin. It can only substitute a smaller circle that clears the aircraft. A later sweep cannot shrink the stored extents. Tagged returns, unbounded columns and flat scans keep the coarse exclusion.

This case uses AVOID, prefers the measured course, prohibits increasing the airspeed request and still requires the ordinary scan, path, height, separation and fence checks. The independent Return check keeps the original coarse map. The log records the number of adjusted columns in `feedback.refined_columns`. This calculation bounds the observations. It cannot determine the unobserved shape of a real obstacle.

## How a change of height works

1. [Scan processing](horizon_scan.py) retains levelled returns, including points above and below the present band. [The height map](vertical_guidance.py) combines all returns in each horizontal cell into one persistent interval. Position error and timing enlarge the occupied space. Tagged or out-of-range points can block the whole column. Missing data cannot erase a contact.
2. An obstacle below the aircraft can trigger a climb. An overhead obstacle can trigger descent. A point at aircraft height, conflicting directions or insufficient altitude reserve leaves the lateral checks in charge. The controller does not guess the height of a wall. It limits altitude movement at each step and leaves room for movement between sweeps during normal tracking.
3. Every supported sector must have sampled rays across the interval spanning the scan origin, the current and previous commanded heights, measured height and the short projection of the measured climb rate. The scanner adds the protected half-height and measurement uncertainty. Missing support can lead to a checked hold or rejection. A requested altitude does not prove clearance. Until the measured and projected interval clears the obstacle the aircraft also needs a lateral route around it.
4. The horizontal fence, turn response, motion projections, exit space and bird separation checks remain active. No speed increase is requested during a vertical diversion. Guidance records `vertical_action`, `vertical_goal_amsl_m` and `screened_sectors` in the feedback for each sent request. The goal can take several steps to reach.

## Review a session

Open **Analysis → Environment review**. The [scanner review](SCANNER.md#review-a-recorded-environment) shows which bearings fell short of the planning horizon. It reconstructs a sparse 3D surface map for inspection and can compare samples with measured terrain. It never authorises a route.

## Remaining limits

The controller checks a bounded, sampled interval on each sweep. It has no proof of the complete shape of a surface or of future aircraft response. It cannot commit to a climb through unknown space. The return guard conservatively treats remembered contacts as occupying every altitude. A clear-looking sky may yield insufficient returns for any route. The inner region needs an independent site survey.

Motion screening adds exclusions only. A 5° bin can hide a second contact. Echoes can switch between parts of an object, fail to match, or move too little to distinguish from uncertainty. Rapid acceleration, abrupt turns, wires and occlusions can escape this model. Conservative forecasts can also block otherwise clear paths. There is one attitude per sweep. Validate the timing and error allowance with the actual installation, including motion distortion, sensor mounting and position uncertainty. The projection cannot establish an all-direction collision-avoidance capability.

Run these software tests from the app directory.

```sh
python3 -m unittest test_environment_review test_avoidance_motion test_horizon_scan test_local_guidance test_guidance_flight test_integrated_session
```

These tests use generated points, time series, geometry and a local socket. They do not measure sensor reliability or flight dynamics.
