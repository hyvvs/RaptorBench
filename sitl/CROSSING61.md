# Moving crossings in Raptor Bench 6.1

[All 30 attempts](crossings61.json) · [Measured positions](paths61.json) · [Speed and interruption review](arrival61.json) · [Reproduce the study](CAMPAIGN61.md) · [6.0 baseline](CROSSING60.md)

**28 of 30 crossings verified in PX4 simulation**, up from 18 of 30. The three runs scored 9, 9 and 10. Ten of the twelve previously failed slots passed. The same two slots failed again, and all 18 previously passing slots passed again. Slots identify wind, crossing direction and repetition. Each flight was flown independently, so entry pose, timing and speed can differ.

| Wind | 6.0 verified | 6.1 verified | 6.1 right to left | 6.1 left to right | Smallest verified separation in 6.1 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Calm | 4/6 | 6/6 | 3/3 | 3/3 | 16.96 m |
| Headwind | 3/6 | 5/6 | 3/3 | 2/3 | 13.83 m |
| Crosswind | 5/6 | 6/6 | 3/3 | 3/3 | 16.40 m |
| Tailwind | 1/6 | 5/6 | 3/3 | 2/3 | 14.54 m |
| Gusts | 5/6 | 6/6 | 3/3 | 3/3 | 14.42 m |

Each [verified crossing](trials61.py) required a passing mission, matching echo, motion veto, matching PX4 avoidance course before closest approach, over 4 m continuous separation and resumed following. The check uses line segments between recorded positions. On verified passes the closest separation was 13.83–20.83 m, and the next FOLLOW command occurred within 1.484 s of closest approach. By closest approach the aircraft had moved 13.23–23.26 m sideways from its initial line in the direction the point was travelling.

## Two encounters ended early

**Tailwind, run 2, case 1008.** The point moved left to right. The first matching echo came at 0.105 s, the first avoidance request at 0.264 s and the corresponding PX4 course at 0.269 s after the point appeared. At the scan centred at 0.615 s, 58 candidate turns failed the motion check, 28 lacked coverage and 3 failed the static contact check. At 0.674 s the planner withheld guidance. Automatic Return was also unavailable with the nearby contact. This is a route failure even though the aircraft started a turn. In the other two repetitions it completed the encounter with 16.96 m and 17.41 m minimum separation.

**Headwind, run 1, case 1004.** PX4 received a matching avoidance course at 0.284 s. The vision state changed from tracking to searching at 1.594 s. At 4.774 s the frame indicated tracking again, but the planner could not confirm separation from the bird after the visual loss. It stopped guidance. Runs 2 and 3 verified 13.83 m and 16.85 m minimum separation.

Neither interrupted recording establishes clearance for the full eight seconds. A guidance stop alone cannot establish a collision, either. Both remain failures under the same rules as 6.0.

## What changed in flight

The [planner](../app/local_guidance.py) receives the same body-frame returns as in 6.0. Two compatible off-axis observations can bias the first turn. A moving forecast still needs at least four actual observations, a quarter second of history, consistent positions and displacement greater than the combined endpoint uncertainty. The controller does not receive the fixture's future path.

- **Arrival time.** In 6.0 the latest possible arrival could assume an immediate drop from the measured ground speed to the slowest modelled speed. The extra time let projected uncertainty grow enough to block a turn. In [6.1](../app/avoidance_motion.py) one uninterrupted, direction-consistent forecast and a steady approach can narrow that window. The gate requires at least 0.5 s of speed history with gaps at most 0.25 s, a latest pose at most 0.1 s old and no excess speed loss over the history. Ambiguity, stale data and conflicting forecasts keep the stricter checks.
- **Turn duration.** The initial preference lasts up to 1.7 response intervals. A confirmed crossing continuing in the same direction can retain the turn preference for up to 4.5 intervals, or 1.575 s in this study. After that preference expires, the planner can test four finer heading choices between an admissible turn and the preferred course. Each candidate gets the full review.
- **Returning to the survey.** During an interruption, a confirmed diversion can favour an intercept of the aircraft's own incoming line while the visual track recovers. Prior bird observations continue to limit possible turns. An unresolved separation still blocks guidance.

The simulated scan limit remains 45 m, the measurement allowance 1 m and the base horizontal margin 3 m. The look-ahead is 34 m, the turn radius 22 m and the response allowance 0.35 s. The [fixture](crossing59.py) starts 43 m ahead **along** the incoming course. Its initial slant range can exceed 45 m. The point moves across the incoming course at 4 m/s and crosses where a straight flight at unchanged speed would meet it. It then continues on the same line.

## Testing the speed assumption

The revised calculation assumes ground speed can drop by up to 1.5 m/s² after an initial allowance of 0.2 m/s, down to the original floor derived from the current difference between ground speed and equivalent airspeed. These are experimental model values. The acceleration assumption is independent of the rate limiter on airspeed requests. The maximum ground speed stays at 23 m/s. All delays up to the response allowance remain in the calculation. The first second retains the old slowest arrival allowance.

For a distance already reached after the delay, the model can also use the lower edge of the delay-distance bin divided by the full response allowance as a lower bound on earlier mean speed. The calculation integrates linear slowdown until the floor is reached, followed by travel at that floor. This bounds the latest modelled arrival. The [existing rectangle and uncertainty-disc test](CROSSING60.md#what-the-time-check-covers) still has to separate the complete distance and delay intervals.

The independent [travel check](arrival61.py) measures horizontal distance by integrating PX4 ground-truth speed after each eligible command in the first eight seconds. It compares distance at each available sample and just after the one-second transition. It uses measured travel in the first 0.35 s as a continuous approximation to the delay bin. It stops at 34 m or the end of the log. The eligibility flag alone cannot establish that the check decided a particular turn.

**The speed estimate did not cover every observation.** The model was eligible for 1,358 sent requests across 29 flights. There were 1,331 complete 34 m windows and 27 partial windows. In 18 windows the measured travel fell below the lower estimate. All 16 deviations in headwind case 1003 began after closest approach, with the largest shortfall of 0.316 m. Two deviations in run 1 of gust case 1010 began before closest approach and peaked at 0.00148 and 0.00269 m. All four flights still passed the separate clearance audit. The analysis retains these deviations without changing any grades.

These windows overlap. The controller can replan during a window. The test only checks speed along the flown trajectory in this simulation. It cannot establish that a commanded arc was executed exactly or that the slowdown bound holds on another aircraft. A constant-velocity point is a limited model of a moving obstacle. The experiment leaves acceleration of the obstacle, extended objects, clutter and physical scanner performance unresolved.

## Separate runs and restart

The [development archive](development61.json) contains 66 exploratory attempts with different versions of the planner and different subsets of the scenarios. Of these, 53 verified, including 10/10 on candidate M. These do not count toward the 30. During the scored campaign a workspace restart interrupted run 3 of 1010 before it returned. The [interruption record](interrupted61.json) keeps that partial log identifier separate. We flew the scheduled slot again from launch on the same frozen controller and used its complete outcome. No completed crossing was replaced.
