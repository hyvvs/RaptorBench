# How the aircraft responded to a late crossing

[Interactive replay](Flight_study60.html) · [30 flight records](crossings60.json) · [Measured paths](paths60.json) · [Original challenge](CROSSING59.md) · [Full campaign](RESULTS60.md)

**18 of 30 crossings passed in PX4 simulation.** The [5.9 controller](CROSSING59.md) verified 0 of 10 on this challenge. The 6.0 controller passed 7, 7 and 4 in three complete repetitions of the same ten scenarios. The tilt toward one crossing direction is substantial. The aircraft passed 13 of 15 attempts when the point moved from right to left. Only 5 of 15 in the opposite direction passed. The tailwind profile passed once in six attempts.

All 30 flights used the existing synthetic Livox input, 45 m range setting and 1 m position uncertainty. There was no separate warning feed, new sensor, reduced margin or future trajectory input. This measures a response to an isolated, idealised point. No physical scanner or aircraft took part.

## What actually flew

The [unchanged crossing fixture](crossing59.py) introduces a second object 14 s into the active survey, after the usual fixed post. The object starts 43 m ahead along the aircraft's incoming ground track and offset to the side. It moves at 4 m/s across that track for eight seconds. It would meet a point travelling straight at the original ground speed. Placing the encounter this way gives 3.21–3.48 s to the nominal meeting. Each trial uses a fresh PX4 process. Initial roll, velocity and timing can differ even with the same case ID.

A verified pass requires a matching observed echo, a motion-based rejection of a route, an avoidance request matched to a PX4 lateral setpoint before closest approach, clearance greater than 4 m throughout the encounter, resumed following and a passing mission through landing and disarm. The [audit](trials60.py) preserves the 5.9 grading. The [replay](paths60.py) independently rotates the recorded simulator ground positions into the incoming course frame. It checks the closest point between successive relative positions against that audit.

For each verified flight the aircraft moved **10.46–15.15 m sideways** in the direction of the crossing object's motion, from the start to closest approach. The smallest measured horizontal separation from the point was **9.56 m**. The first FOLLOW request after closest approach came within **1.116 s** for all verified flights. That delay measures controller state, not the quality of an image.

Open the HTML file locally to select a flight, inspect the path and move the time slider. Each number below is the minimum measured distance in metres. A word means the trial ended without a complete verified pass.

| ID | Wind | Point moves | Run 1 | Run 2 | Run 3 |
| --- | --- | --- | ---: | ---: | ---: |
| 1001 | Calm | Right to left | 13.23 | 10.76 | 11.42 |
| 1002 | Calm | Left to right | 11.68 | View | Route |
| 1003 | Headwind | Right to left | 10.65 | 9.56 | 10.46 |
| 1004 | Headwind | Left to right | View | View | View |
| 1005 | Crosswind | Right to left | 11.46 | 12.29 | 12.47 |
| 1006 | Crosswind | Left to right | 10.43 | 11.93 | Route |
| 1007 | Tailwind | Right to left | Route | 12.58 | Route |
| 1008 | Tailwind | Left to right | Route | Route | Route |
| 1009 | Gusts | Right to left | 13.11 | 12.93 | 12.53 |
| 1010 | Gusts | Left to right | 10.48 | 9.81 | Route |
| **Verified** | | | **7/10** | **7/10** | **4/10** |

**Route** occurred eight times. The flight lost all admissible local options and the Return check could not establish enough coverage or space around the contact. Every final review included motion and coverage rejections. Six included a static-contact rejection as well. Ground-truth records ended 0.604–0.764 s into the encounter. Sideways progress along the intended direction was between −0.53 and +0.19 m at the last fix. The early command gave the aircraft little time to change its path before the forecast tightened.

**View** occurred four times. After a diversion the controller could no longer establish separation from the bird following visual loss. The four traces end 4.504–4.779 s into the encounter. Case 1004 repeated this in all three trials. The 12 early stops leave the rest of the trajectory unknown. None establishes a collision or a completed crossing.

## Why the response changed

1. **Begin turning before a full motion estimate is possible.** A single unambiguous series can provide a direction preference using two or more returns. The planner checks for inward lateral motion off the nose that could reach the aircraft's course before the point passes. An early hint can rank otherwise admissible turns for 1.7 response intervals, or 0.595 s in this setup. It cannot certify clearance. A noisy pair can cause an unnecessary turn.
2. **Check the time of a potential overlap.** The [motion estimator](../app/avoidance_motion.py) still requires at least four consistent samples over at least 0.25 s with displacement greater than the sum of endpoint errors. Previously a spatial overlap with any part of the projected motion excluded the route even if arrival times differed. For one fresh uninterrupted forecast, the new test bounds where both objects can be during the same time interval. Multiple, stale or orphaned forecasts retain the spatial exclusion.
3. **Regain the survey line after a diversion.** When a confirmed moving obstruction costs the view, the [planner](../app/local_guidance.py) can use the aircraft's own incoming line and lateral displacement for a short intercept. This preference expires after two planning horizons at the initial speed, subject to the speed floor. It supplies no predicted bird position or bird-based speed request. Held observations, scanner visibility, the fence, turn limits and the original separation checks remain active.

All 30 attempts recorded a matching echo at 0.100–0.110 s, a hint on a sent request at 0.254–0.274 s and a corresponding PX4 AVOID course at 0.259–0.299 s. The first confirmed motion veto occurred at 0.610–0.735 s. In the previous ten trials only three had a matching course request before the encounter ended. The early command alone is insufficient to establish avoidance.

### What the time check covers

The simulator uses a 34 m horizon, 22 m turn radius, 0.35 s response allowance and 23 m/s maximum ground speed. The lower speed bound uses the current ground speed plus the minimum equivalent airspeed minus the measured equivalent airspeed, with a 0.1 m/s floor. For each modelled trajectory speed is constant. The object follows a constant-velocity estimate. The extrapolated error at time `t` from the last return is `last_error + t × (first_error + last_error) / fit_span`.

The test divides the trajectory into intervals of distance and turn delay distance. On a turn smaller than 90 degrees, forward and lateral displacement in the turn frame are monotone in distance. Delay increases forward travel and reduces lateral travel. Those extrema bound the path within a rectangle in each cell. The lower bound on speed also accounts for the time needed to cover the delay distance. A separating direction must put both endpoint uncertainty discs outside the rectangle on the same side, including the 3 m margin and 0.012 m numerical allowance. Linear centre motion and linear error growth then separate the whole interval. Every cell must pass. An unsupported turn or a forecast that expires too soon retains the veto.

This model does not bound changes of wind, roll transients, acceleration, sensor dropout or target manoeuvres beyond its assumptions. The short [moving-screen exercises](SENSING60.md) had exactly the same 258 outcomes as 5.9. The point-crossing improvement cannot be generalised to clutter or extended moving objects.

## Development and reproduction

[Development records](development60.json) keep 59 exploratory crossing attempts separate from these 30. Different candidates used different subsets of the ten cases. Five attempts on candidate D stopped on an initialization error before the point appeared. Candidate H, using the final motion logic, verified 7/10 in development. Those flights contribute nothing to the three repeat scores. The same file preserves both 19-case replay sets and the two landing calibration flights.

Use the [campaign environment](CAMPAIGN60.md). To check the packaged measurements from the repository root, run the following.

```bash
python3 sitl/trials60.py --development --check-source
python3 sitl/trials60.py --check-source
python3 sitl/paths60.py
python3 sitl/brief60.py --check
node sitl/test_replay60.js
```

For a new simulation use an empty output directory, the pinned simulator binary and a frozen checkout. This collector expects a copy of that checkout in a sibling folder named `trial60` so it can fingerprint the tested modules. The original controller and fixture must be present in that copy. The layout below uses an empty parent directory referenced by `RUN`. Each batch gets all ten scenarios.

```bash
mkdir "$RUN/trial60" "$RUN/full60"
cp -R app sitl ros2 px4 "$RUN/trial60/"
OUT="$RUN/full60"
(
    cd "$RUN/trial60"
    for i in 1 2 3
    do
        python3 sitl/crossing59.py "$OUT/cross$i" --build "$BUILD" --instance 61 --jobs 3
    done
)
python3 sitl/trials60.py --root "$OUT" --check-source > "$RUN/crossings60.json"
```

The measured paths in the published file refer to the specific 30 log hashes. To reconstruct new paths from a fresh run, place its new `crossings60.json` in the disposable checkout under `sitl/`, then run `python3 "$RUN/trial60/sitl/paths60.py" --root "$OUT"`. This checks the raw PX4 log for each recording. The public archive includes the clipped ground tracks and fingerprints, without the full binary logs.
