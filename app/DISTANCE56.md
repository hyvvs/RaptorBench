# How RaptorBench controls distance in 5.6

The **desired distance** is the straight-line separation from aircraft to bird, including any difference in height. The **minimum separation** is a separate limit used when checking routes. The aircraft can drift either side of the desired distance. Record the measured distance and its uncertainty alongside any behaviour you study.

For example, suppose the desired distance is 55 m and the cameras estimate 57 m with an uncertainty of 3 m. The estimate spans 54–60 m, so the aircraft could already be closer than requested. The planner holds back acceleration. These numbers illustrate the calculation only.

## What changed

- **Slowing earlier.** If the latest estimate and the recent trend both show the gap closing, the planner estimates how much closer the aircraft may get before it can respond. It accounts for the age of the observation, aircraft response time and how quickly it can reduce a previous speed request. This estimate can only reduce the speed request.
- **Taking the outside of a turn.** When the aircraft is too close and already requesting nearly its lowest permitted speed, it can favour a longer arc around a turning bird. It compares two periods of observed motion over the last three seconds. The preference fades when the bird straightens and can switch sides when it reverses its turn. The planner still checks the viewing angle, geofence, obstacles and minimum separation before selecting a route.
- **Keeping height in a headwind.** An aircraft struggling to reach the requested airspeed can lose height. After at least two seconds of sustained speed shortfall and a measured, unrequested drop, the planner estimates how much farther the aircraft could descend while reducing the speed request. It limits acceleration progressively as the remaining height margin shrinks. A commanded descent clears this correction.
- **Starting fresh after an interruption.** If the track becomes ambiguous or is lost, the planner clears the distance corrections and turn preference. Earlier sightings may still rule out a route near the last known position.

## Reading the flight record

The planner records these fields under `feedback`. A requested change may be limited by another flight check. Compare it with the aircraft's measured motion.

| Field | How to interpret it |
| --- | --- |
| `range_error_m` | Measured distance minus desired distance. Negative means closer than requested. |
| `range_uncertainty_m` | Estimated uncertainty in the distance measurement, in metres. |
| `range_rate_mps` | Change in separation per second. Negative means closing. |
| `range_preview_m` | Predicted closing distance used to reduce acceleration. |
| `pace_adjustment_rad` | Change in preferred course, in radians, before route checks. |
| `height_guard_fraction` | Strength of the height correction, from 0 (inactive) to 1 (full). |
| `slowdown_limited` | True when a flight limit restricted the requested slowdown. |

## What the tests cover

From the `app` directory, run the focused tests with the project's Python dependencies installed.

```bash
python3 -m unittest -v test_distance56
```

The turning test starts a simulated bird 55 m ahead, moving at 8 m/s. The simulated aircraft cannot slow below 8.5 m/s. The test runs for 30 seconds at ten updates per second in each turn direction, with and without the outside-turn preference. It checks both mean and worst absolute distance error, minimum separation and viewing angle. Other cases cover straight flight, reversed turns, repeated observations, interrupted tracking, earlier slowing, and planned versus unintended descents.

These are synthetic tests of [flight_dynamics.py](flight_dynamics.py) and [local_guidance.py](local_guidance.py). The turning test uses ideal observations, still air and a simplified level-flight model. The descent tests supply artificial height and speed readings. They do not measure camera accuracy or demonstrate performance on a physical aircraft.

## Fixed-wing limits

A fixed-wing aircraft needs airflow over its wings. With a tailwind it may still overtake a slow bird at its lowest allowed airspeed. With a headwind it may fall behind even at full power. It also needs space to turn. A longer arc helps only when the bird's motion, available space and camera view allow it. When reviewing a recording, distinguish time spent near the requested distance from time spent simply keeping the bird in view.
