# Moving crossings in Raptor Bench 6.2

[30 attempts](crossings62.json) · [Measured paths](paths62.json) · [Timing audit](arrival62.json) · [Reproduction](CAMPAIGN62.md) · [6.1 study](CROSSING61.md)

**29 of 30 crossings verified in PX4 simulation.** The three sets scored 10, 9 and 10. Both slots that failed in 6.1 passed. Another left-to-right headwind flight stopped after visual loss. The headwind total is unchanged.

| Wind | 6.1 verified | 6.2 verified | Right to left | Left to right | Smallest 6.2 separation on a pass |
| --- | ---: | ---: | ---: | ---: | ---: |
| Calm | 6/6 | 6/6 | 3/3 | 3/3 | 16.16 m |
| Headwind | 5/6 | 5/6 | 3/3 | 2/3 | 13.62 m |
| Crosswind | 6/6 | 6/6 | 3/3 | 3/3 | 16.83 m |
| Tailwind | 5/6 | 6/6 | 3/3 | 3/3 | 14.20 m |
| Gusts | 6/6 | 6/6 | 3/3 | 3/3 | 13.58 m |

Each [verified attempt](trials62.py) had to pass the mission, detect the return, exclude a candidate because of motion, show a matching PX4 avoidance course before closest approach, stay over 4 m from the moving point throughout the encounter and resume following. The check interpolates between recorded positions. The 29 complete passes had 13.58–20.27 m minimum separation and 13.33–23.27 m lateral travel by closest approach. The longest interval from closest approach to the next FOLLOW request was 1.6774 s.

A [separate candidate](FOLLOWUP62.md) verified 30/30 in a further comparison with a longer turn preference. Its 30 flights are separate from the primary study and the 900-case campaign.

## The two difficult directions

The table shows minimum measured separation from the crossing point. Every number represents a separate successful flight. Timing and entry conditions vary across runs.

| Left-to-right crossing | Run 1 | Run 2 | Run 3 |
| --- | ---: | ---: | ---: |
| Headwind 1004 | 17.50 m | Stopped early | 13.62 m |
| Tailwind 1008 | 17.14 m | 18.11 m | 18.85 m |

**Headwind.** Run 1 was the 6.1 failure. In 6.2, PX4 received a matching avoidance course at 0.259 s and following resumed 0.2714 s after closest approach. In run 2, the camera lost the bird at 1.609 s. The vision state indicated tracking again at 4.494 s. At 4.804 s the separation check withheld guidance and requested pilot takeover. Four frames spanned only 305 ms of the 350 ms needed for a new velocity estimate. The aircraft was 32.983 m from the last observed position and the growing exclusion around that position required 33.193 m. At 4.389 s the simulated bird lay 35.081° off axis, just outside the 34.992° horizontal half-angle. The [reconstruction](recovery62.json) compares all three attempts. The interrupted record proves neither clearance for the full eight seconds nor collision.

**Tailwind.** In 6.1 run 2, all 89 candidate turns were rejected. In this repeat the first accepted avoidance course matched PX4 at 0.254 s. Fifteen scans rejected at least one route because of motion. The aircraft passed the point 4.4944 s after it appeared and resumed following 0.0446 s later.

## Changes to the controller

The [planner](../app/local_guidance.py) reserves more room in the camera frame when the bird is continuously observed, the track is trusted, the aircraft has enough separation and there is no nearby contact. It uses the measured difference between ground course and nose direction, and accounts for bank already bringing the view back toward the centre. The extra heading correction is capped at 0.14 radians.

For a confirmed crossing, the aircraft can hold the initial turn preference longer if its nose is offset into the turn, displacement is still below the 5 m study threshold and ground course has changed less than 0.70 radians in that direction. This preference lasts at most 2.1 s from the first hint, compared with 1.575 s for a normal confirmed crossing. The aircraft then favours an intercept of its original survey line while checking possible positions of the unseen bird. The separation and reacquisition criteria still apply.

When every ordinary route fails and a moving contact blocks a turn, the [motion check](../app/avoidance_motion.py) can consider holding the exact previous course. A single continuing forecast, a steady approach, three closely spaced avoidance requests within one degree, an active track and fresh observations showing increasing bank and a turning ground track are required. The model credits at most 0.10 s of response already under way, with at least 0.25 s remaining. New commands use the full 0.35 s allowance. Static clearance, scan coverage, fence, turn room and bird separation still receive the full review.

**No scored crossing used that shorter allowance.** The [original tailwind replay](../app/test_continuing62.py) exercises the motion check on the 6.1 measurements. The prior course passed the continuing-turn calculation but failed with the full delay. Straight flight and increased uncertainty still failed. This isolated test does not establish that the aircraft would have completed the original flight. The new response model remains an empirical assumption. The 6/6 tailwind result cannot be attributed to that fallback.

## What the simulation measures

The [fixture](crossing59.py) starts a point 43 m ahead along the incoming course and offsets it sideways to intersect an unchanged flight path. Initial slant range can exceed 45 m. The point moves at 4 m/s in a straight line. The controller receives synthetic body-frame observations. It has no access to the scheduled trajectory. The simulated Livox Mid-360L settings retain a 45 m scan limit and 1 m nominal uncertainty. The controller uses 34 m of look-ahead, a 22 m turn radius and a 3 m base margin. This test does not measure a physical scanner, airframe, extended obstacles, clutter or an accelerating crossing.

The [independent speed check](arrival62.py) kept the [6.1 comparison](CROSSING61.md#testing-the-speed-assumption) with the same 0.35 s delay approximation. Of 1,407 overlapping windows across 30 flights, 1,381 covered 34 m and 26 ended early. Travel fell short of the model's lower estimate in 23 windows, up from 18 of 1,358 in 6.1. The largest shortfall grew from 0.316 m to 0.755 m.

| Attempt | Windows outside estimate | First deviation by closest approach | Largest shortfall |
| --- | ---: | ---: | ---: |
| Run 1, headwind 1003 | 10 | 0 | 0.755 m |
| Run 2, gusts 1010 | 4 | 0 | 0.170 m |
| Run 3, headwind 1003 | 5 | 5 | 0.252 m |
| Run 3, headwind 1004 | 4 | 4 | 0.242 m |

All four flights passed the independent position check. These overlapping windows are evidence of limits in the speed assumption. They do not represent 23 separate flights or change the crossing grades.

## Development evidence

The [pilot archive](development62.json) includes 26 exploratory crossings across candidate controllers. Sixteen verified. Ten stopped in headwind case 1004. The final candidate passed all three of its exploratory repetitions. The subsequent scored run still had an interruption in that case. No pilot attempt is included in the 30, and no completed flight was replaced.
