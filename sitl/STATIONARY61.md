# Rolling away from a fixed post

The [6.0 flight study](RESULTS60.md#steering-at-the-fixed-post) recorded four flights in which PX4 accepted a leftward course change but the aircraft moved too little to the left before passing the post. All four entered the encounter banked to the right, toward the post. At the sixth scan, measured aircraft positions still showed 0.96–1.44 m/s of average travel to the right of the incoming ground track. The aircraft can already be rolling left while it continues moving to the right.

## What changed

Two [ranking preferences](../app/steady61.py) address different parts of the approach. The [planner](../app/local_guidance.py) skips them while a moving forecast, early crossing alert or retained crossing diversion is active.

**First one to three scans.** The aircraft can already be banked toward a new return. The early preference requires at least 15° of bank toward a single return on a definite side, close to the course line. With the test settings this means no farther than 7 m to the side and between 22.1 and 42.05 m ahead. The planner estimates how much farther the heading could swing if that bank persisted for one response interval. Only if the projected line consumes the margin can the preference favour rolling away. Its angle is capped at 0.42 rad. This gives no evidence that the object is stationary and cannot clear a path.

**After confirmation.** The second preference requires a bank toward the obstacle at entry and measured drift in that same direction. It runs only when the planner already has a direction for a persistent point. It checks for a single uninterrupted series, consistent echo positions, a confirmed side at both ends, and at least 0.25 s of position history.

The first pose at or after the initial echo defines the incoming line. The preference uses lateral travel relative to that line divided by elapsed time. Drift projected over the planning length after the maximum turn delay must exceed one scanner uncertainty radius. Below that level the earlier preference remains unchanged. Above it the ranking angle increases by four times the excess drift angle, up to 0.18 rad (10.3°) extra. The gain and cap are experimental. A position estimate that drifts can also trigger the preference.

This only changes the ranking among turns. The original turn grid, view weighting, altitude and collision checks, and speed limits remain in place. A route rejection still blocks guidance.

## Offline comparison with 6.0

We matched the retained traces to their `trace_sha256` in the [original archive](records60/summary.json), projected the recorded centimetre-level returns into the survey frame at scan midpoint and applied the preferences to the same poses. In case 66 the first three scans gave an early preference of about 23° left. In case 686 the first two gave about 21° left. The other four cases below had no early preference.

Each row uses the sixth guidance request after post appearance. Angles below are magnitudes of the leftward preference before scoring. The logged positions are unchanged. These calculations cannot determine which heading PX4 would fly or how much clearance it would achieve.

| Case | Elapsed (s) | Entry bank right (°) | Drift right (m/s) | Entry speed (m/s) | 6.0 preference (°) | With compensation (°) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | 0.525 | 12.10 | 1.116 | 13.060 | 12.5 | 22.8 |
| 66 | 0.520 | 21.13 | 1.442 | 14.107 | 13.8 | 24.1 |
| 686 | 0.525 | 15.89 | 1.201 | 13.461 | 13.8 | 24.1 |
| 738 | 0.535 | 6.75 | 0.963 | 12.595 | 11.5 | 20.2 |
| 69 | 0.525 | −0.79 | 0.056 | 12.842 | 8.0 | 8.0 |
| 873 | 0.515 | −2.96 | −0.196 | 12.309 | 6.0 | 6.0 |

Two other failures were independent of the roll preference. Case 69 measured too little airspeed change to demonstrate the requested wind effect. Case 873 recorded a height-band echo at 0.010 s, but the original post check required a levelled return at exactly zero centimetres of vertical offset within 0.35 s. The first matching return occurred at 0.415 s. Both remain failures under the original scoring.

## Tests

The [unit and planner tests](../app/test_steady61.py) exercise mirrored encounters, wrapped headings, drift after a roll reversal and exclusion of insufficient or conflicting evidence. A strongly banked approach changes the ranking at the first return. A moderately banked approach retains the original commands until the fourth scan. A motion veto can still reject every candidate.

```bash
cd app
python3 -m unittest test_steady61 test_recovery60 test_timed_motion60
```
