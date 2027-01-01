# Could PX4 steer around a late crossing?

**No direct crossing completed in 10 attempts at the original 1 m scanner uncertainty.** In each, a moving-contact forecast ruled out turns and the controller found no acceptable path. The automatic Return check also refused. The last confirmed phase was active survey. The simulator stopped before it could show how close the aircraft would ultimately come to the obstruction.

[Crossing runner](crossing59.py) · [Flight measurements](extra59.json) · [Geometry check](turn_room59.py) · [Early warning comparison](warning_review59.json) · [Short geometric exercises](SENSING59.md)

## Why this test is separate

The [900-case campaign](CAMPAIGN59.md) checks lateral avoidance of a stationary post. The moving-screen exercises use a short geometric model that can turn immediately after a specified delay. This study runs separate PX4 SIH processes and uses a new synthetic moving point. Each sensor setting covers both directions in calm, headwind, crosswind, tailwind and gust cases. The wind labels use the eastbound landing approach as their reference. Direction relative to the aircraft changes during survey.

Every trial starts with the normal hand-launch, tracking interruption and post. Fourteen seconds into the requested 30 s survey, the second point starts 43 m ahead, offset to one side. It moves sideways at 4 m/s, timed to cross the original ground track when a straight flight at unchanged speed would reach it. It then continues on its own course for eight seconds. Only the generated body-frame echo is supplied to the primary scanner processing. The planner gets no object identity or scheduled trajectory.

| Scanner assumption | Attempts | Reached moving point fixture | Started AVOID after appearance | No route after appearance | Verified passes |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 m uncertainty | 10 | 10 | 3 | 10 | 0 |
| 0.50 m uncertainty | 10 | 10 | 9 | 10 | 0 |
| 0.25 m uncertainty | 10 | 9 | 9 | 9 | 0 |
| 1 m with interpolated sweep pose | 10 | 10 | 5 | 10 | 0 |

One 0.25 m trial stopped at the earlier fixed post. Changing the scanner uncertainty changes several internal tests. Neither sensitivity assumption is measured. All four sets keep the separate 4 m evaluation margin, which includes 1 m of measurement allowance. In the first three sets the echo uses a half-sweep position correction and the latest attitude. The last set interpolates position and attitude at the midpoint. This checks how a turn during the 98 ms sweep affects the result. Even with correction, every route search still ended in refusal.

The audit separates measurement, proposed avoidance, an actual matching PX4 lateral setpoint and ground-truth clearance. It interpolates relative motion between SIH samples and checks the full exposure period, ordinary flight audit and return to tracking. An AVOID request alone cannot establish that the aircraft cleared an obstacle. A missing ground-truth interval after an early stop is explicitly marked.

## When did the controller respond?

In the ten nominal trials the first matching return appeared on a scan centred **0.100–0.105 s** after the fixture started. The scanner could see the point. In every case the first recorded turn rejection for projected motion came on the same scan that left no acceptable route. Three flights had already sent an avoidance request. All three had a corresponding PX4 course setpoint, 10–30 ms after the request. The earlier requests preceded any recorded rejection for projected motion, so they cannot establish a response to that forecast.

| Uncertainty | Matching echo | PX4 course matched an AVOID request | First motion veto on final scan |
| --- | ---: | ---: | ---: |
| 1 m | 10/10 | 3/10 | 10/10 |
| 0.50 m | 10/10 | 9/10 | 1/10 |
| 0.25 m | 9/9 | 9/9 | 0/9 |
| 1 m with interpolated sweep pose | 10/10 | 5/10 | 10/10 |

These denominators include only the 39 trials that reached the crossing. The [event review](turn_room59.py) matches the logged return inside the scanner height band to the known horizontal position within 1.5 m, allowing for pose timing. The 43 m is a forward offset. Initial slant range can exceed 45 m. Return and veto times use the scan midpoint. Requests and setpoints use their send and PX4 publication times. A match requires less than 0.0001 radians of difference and a delay below 150 ms. This review works on partial traces and cannot award a pass. Earlier motion vetoes in the two groups with smaller assumed uncertainty still left no route later.

## Why extra turn angles would not suffice

The first nominal refusals occurred 0.605–0.715 s after the point appeared. The motion estimator has to allow for error at both ends of a short observation interval. Projecting it over several seconds can make the area the aircraft must avoid much larger than the original point.

For nine nominal refusals the previous forecast and aircraft pose establish a stronger result than a count of rejected turns. **Every continuous choice of turn angle** in the configured model would fail the moving-contact check at that instant. The tenth is inconclusive. The separate midpoint series gave the same obstruction across all ten. The calculation uses the logged projected disc and the required path with the full response delay. At a given distance along that path the maximum left turn, maximum right turn and straight segment bound all possible positions in a rectangle. If its farthest corner is still inside the padded forecast, there is no turn available at that pose. The calculation leaves 2 cm for sampling and rounding. It cannot rule out a better earlier manoeuvre or prove a physical collision.

## Separate experiment with earlier warning

The [advance warning experiment](early59.py) starts the crossing three seconds farther along the initial tangent on **both** arms. The point now persists for 11 s. Both arms still evaluate ordinary scanner evidence only within 45 m. The experimental arm additionally receives idealized positions between 45 and 95 m. After a consistent crossing forecast, it adjusts the preferred bearing within the same tracking cone. The ordinary rate, range, separation, obstacle and turn checks still apply.

| Additional PX4 set | Passed | No verified route | Missing pose bracket |
| --- | ---: | ---: | ---: |
| Ordinary scanner only | 1/10 | 8 | 1 |
| With earlier synthetic observations | 4/10 | 5 | 1 |

All passes occurred in one direction. The four passes with a warning had a minimum horizontal distance of 21.84–27.17 m from the moving point, with tracking after closest approach. This measures a completed flight with separation. It cannot prove the warning caused the clearance. The initial aircraft state varies, the aircraft is already turning, and an earlier course preference can change the encounter before the scanner sees the point. In two runs, one per arm, the fixture lacked two poses bracketing the scan timestamp. They remain failures. The optional warning is a simulator experiment only. No available hardware has demonstrated that extra observation stream.

## Reproduction

Use the [PX4 build and environment](CAMPAIGN59.md) and an empty output directory. Commands below run sequentially. The flight runner retains unsuccessful attempts. Read the audit files even when the process exits successfully. No part of these additional 60 flights changes the score of the 900 cases.

```bash
python3 sitl/crossing59.py "$OUT/crossing" --build "$BUILD"
python3 sitl/crossing59.py "$OUT/crossing50" --build "$BUILD" --uncertainty .5
python3 sitl/crossing59.py "$OUT/crossing25" --build "$BUILD" --uncertainty .25
python3 sitl/crossing59.py "$OUT/aligned" --build "$BUILD" --align --jobs 1
python3 sitl/early59.py "$OUT/early" --build "$BUILD" --jobs 2
python3 sitl/warning_review59.py --root "$OUT/early"
python3 sitl/warning_review59.py
python3 -m unittest discover -s sitl -p test_crossing59.py
```
