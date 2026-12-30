# Local avoidance during integrated survey

[Integrated survey](INTEGRATED.md) plans a fresh, short path on each new scanner sweep. It checks room for a horizontal turn inside the fence and samples the protected height band along the path. This feature is only active during external survey guidance. PX4 controls departure and recovery on the prepared mission.

## What's checked

- [Scan processing](horizon_scan.py) retains the nearest measured horizontal position from each occupied 5° sector before spreading uncertain contacts into neighbouring sectors. A tagged echo can veto a path. Missing returns provide no clearance.
- Each sampled station needs witnesses in every height layer and every angular subdivision. Version 5.0 also checks the actual distance between those witnesses. Two adjoining occupied cells can still have a gap larger than the chosen sampling interval. A gap at one station ends positive evidence along that sector. Reversed estimated sweep times interrupt the session even when host receipt times increase.
- [Motion screening](avoidance_motion.py) places those returns in a common map using the estimated sweep midpoint, pose history and configured position error. Only mutually closest, distinguishable observations form a series. At least four observations across at least 0.25 seconds must show displacement exceeding endpoint errors and a consistent straight-line trend.
- A stationary object can start moving. If the full series fails that motion check, the tracker tests shorter uninterrupted sequences ending at the latest observation. The same minimum time, sample count, displacement and consistency checks apply. The previous projection remains until expiry when a new direction emerges from a shorter sequence.
- A projected region covers the straight-line movement from the latest observation through the estimated response and path travel time. The projection allows for a reduction toward the lower airspeed. It widens with elapsed time according to endpoint errors. A lost or ambiguous series retains its last projection until that forecast expires. All recorded static contacts remain in the map.
- [Guidance](local_guidance.py) tests the desired turn, previous course and a grid of alternatives. If none pass, it tries the angles in between. Each candidate has the same clearance checks. The model tests immediate, half-delay and full-delay turns. If the desired turn intersects a projected contact, the log can report **Projected moving contact**. Guidance stops if no candidate qualifies.
- When the preferred path is blocked, the alternative score favours leaving an extra map cell plus measurement uncertainty beside recorded contacts. This is a preference among already feasible turns. It does not change the required margin or force a turn through a blocked sector. A later sweep may still leave no route.
- The bird velocity estimate gives less weight to imprecise measurements. A damped curve tangent can respond to turns and dives when a curve fitted to earlier observations predicts two held-out fixes better than the straight path. Both velocity estimates must pass separation screening. A lost observation stops steering from that sighting. The planner retains an expanding exclusion around uncertain prior locations and can request takeover when separation remains unresolved.

## Review a session

Open **Analysis → Environment review**. The [scanner review](SCANNER.md#review-a-recorded-environment) shows which bearings fell short of the planning horizon. It reconstructs a sparse 3D surface map for inspection and can compare samples with measured terrain. It never authorises a route.

## Remaining limits

The controller does not attempt to fly over or under an obstacle. A return at any height can restrict horizontal travel. The scanner supplies evidence within a single band, with no validated trajectory model for climbing outside it. A clear-looking sky may yield insufficient returns for any route. The inner region needs an independent site survey.

Motion screening adds exclusions only. A 5° bin can hide a second contact. Echoes can switch between parts of an object, fail to match, or move too little to distinguish from uncertainty. Rapid acceleration, abrupt turns, wires and occlusions can escape this model. Conservative forecasts can also block otherwise clear paths. There is one attitude per sweep. Validate the timing and error allowance with the actual installation, including motion distortion, sensor mounting and position uncertainty. The projection cannot establish an all-direction collision-avoidance capability.

Run these software tests from the app directory.

```sh
python3 -m unittest test_environment_review test_avoidance_motion test_horizon_scan test_local_guidance test_guidance_flight test_integrated_session
```

These tests use generated points, time series, geometry and a local socket. They do not measure sensor reliability or flight dynamics.
