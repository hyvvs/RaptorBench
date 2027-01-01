# How wind affects the requested distance

The controller measures how fast the separation is changing from the estimated bird velocity and the aircraft's ground velocity. Wind is already reflected in that measurement. As the heading changes, the controller can reduce an acceleration request if the new course would add a tailwind. The software still checks the [existing speed restrictions](DISTANCE56.md), height, geofence, obstacles and separation.

## Two changes to the airspeed request

- **Persistent lag.** If the whole distance estimate lies beyond the requested distance and measured airspeed keeps falling short, the controller can add a small correction. It uses a filtered speed difference, bounded before filtering by the configured airspeed change rate times the response interval. The extra correction cannot exceed 70% of that bound. The correction fades as the aircraft catches up or the gap approaches the camera's uncertainty band. It is withheld during a measured descent of more than 0.15 m/s or an identified loss of height in the speed response window.
- **Closing while accelerating.** If separation is shrinking and the aircraft is still gaining speed, the controller reduces the request according to its filtered acceleration. This helps account for the response delay between sending a request and seeing a change in measured speed.

These corrections require a trusted estimate of ground drift. Uncertain tracking, a new track, a long observation gap, an avoidance command, the height guard or hitting a speed limit clears the correction history. A new acceleration or lag sample requires both a later aircraft pose and a later frame. The updates have no authority over the flight envelope. See [the speed controller](flight_dynamics.py) and [the planner](local_guidance.py).

For a flight review, compare `feedback.range_trim_mps` (added speed) and `feedback.accel_damping_mps` (subtracted speed) to `feedback.range_error_m`, `feedback.range_rate_mps`, `command.eas` and `pose.eas`. Both corrections are in m/s before request smoothing, speed limits and path checks. The final airspeed can differ substantially from the request.

## Separate software experiment

The [wind response tests](test_wind59.py) compare the same controller with the two new corrections disabled and enabled. A single-axis motion model follows a 55 m test range with a 0.4 s command delay and 1 s speed response. The speed estimate has a fixed loss relative to the delayed request. Measurements include simulated radial noise, a 1.5 m uncertainty bound and a velocity estimate from a rolling window. Each row includes four paired runs of 45 s with independent noise seeds 41–44. Odd seeds add gusts. A fixed wind has magnitude 0.7 m/s, except in the zero mean wind row. Both crosswind directions give equal results because the model assumes exact compensation for sideways drift.

| Wind | Mean absolute distance error with corrections off | With corrections on |
| --- | ---: | ---: |
| Zero mean | 2.537 m | 2.444 m |
| Headwind | 2.770 m | 2.747 m |
| Tailwind | 2.300 m | 2.089 m |
| Crosswind from either side | 2.564 m | 2.460 m |
| All 20 pairs | 2.547 m | 2.440 m |

The table uses a 0.7 m/s speed loss, the difference between the test request floor of 7.7 m/s and the test aircraft's minimum speed of 7 m/s. All attempts stayed within the speed limits.

An initial stress test at **0.8 m/s loss** exposed a limit. With that larger loss the request floor alone cannot maintain minimum speed. The full comparison at 0.8 m/s includes **five measured speed violations in 20 runs with corrections off and six with corrections on**. The additional violation occurred in tailwind on seed 42. Fourteen paired completions remained. Their mean error fell from 2.772 to 2.697 m, while the paired headwind error rose from 2.907 to 2.930 m. Counting the speed violations is essential to interpreting that result.

This is a diagnostic of the speed controller with a simplified model of request smoothing. It omits heading changes, steering constraints, obstacle handling, full flight dynamics and the integrated planner's speed monitor. None of these exercises counts towards the PX4 campaign. The fixed loss is hypothetical and has not been measured on a physical aircraft.

Run from the app directory. The second command reports both speed losses, paired errors and all failed seed numbers.

```bash
python3 -m unittest test_wind59
python3 test_wind59.py --compare
```
