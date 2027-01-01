# Raptor Bench 5.6 development · PX4 flight comparison

[Paired distance chart](range56.svg) · [Attempt records](comparison56.json) · [Verification script](review56.py) · [5.5 archive](RESULTS55.md)

## What changed

- **Distance.** The aircraft can start slowing as the gap closes, take a longer arc around a sustained turn and ease an unattainable speed request when height is running out. [How to read the controller feedback](../app/DISTANCE56.md)
- **Recovery.** The planner considers clearance on the next sweep. If the ordinary turn search fails, it can check measured three-dimensional point extents once before giving up on a local route. The separate automatic Return check still requires sufficient evidence and can require pilot takeover. [Planner and recovery](../app/INTEGRATED.md#flight-behaviour-in-56)
- **Telemetry.** A verified initial hold can wait once for a synchronized clear sweep. When pose data lag during the survey, empty reads yield briefly within the original time limit. Offline analysis can ignore exact duplicate samples without discarding conflicting measurements. [Live and postflight tests](TELEMETRY56.md)
- **Obstacle evidence.** The scanner can restrict a possible gap in a span or a crossing with a single lost echo. [Paired Livox tests](LIDAR56.md)

## Flight results

**37 of 38 selected flights passed in the final run. All 38 landed and disarmed.** The fresh 5.5 comparison passed 25 of the same 38 and confirmed 27 landings. The new controller completed all 16 cases that ended without a confirmed landing in the historical 900-case campaign. Several of these also completed when 5.5 was flown again.

The improvement combines flight behaviour, log handling and run-to-run variation. For example, two baseline flights landed but failed their telemetry audits. In the 37 passing final flights, the largest interval between active requests was 115 ms and the lowest logged survey airspeed was 9.41 m/s. All four earlier incomplete obstacle or tracking exercises passed on both the fresh baseline and the final run.

Case 653 landed and disarmed. Two position setpoints at 105.705 s in the same PX4 log recorded different target altitudes of 512.989 and 533.878 m. The postflight check rejected the conflict. These are commanded values, not evidence that the aircraft suddenly changed altitude.

## Distance at the 55 m test setting

| Measure across 25 paired passes | 5.5 | 5.6 development |
| --- | ---: | ---: |
| Mean of flight errors | 9.36 m | 9.09 m |
| Median of flight errors | 4.83 m | 4.32 m |
| Time within 55 ± 5 m including uncertainty | 721.5 of 1,572.1 s | 759.8 of 1,570.7 s |
| Share of follow time within that band | 45.89% | 48.37% |
| Time too far away with a sustained airspeed shortfall | 586.6 s | 589.3 s |
| Closest horizontal pass to the test post | 6.18 m | 6.06 m |

Distance error improved in 15 cases and increased in ten. The speed shortfall persisted. Across **all 37 passing final flights**, including the harder cases missing from the paired comparison, mean error was 9.20 m and 46.46% of follow time met the distance band.

![Distance error by paired flight](range56.svg)

Only flights that passed **both** the fresh 5.5 run and the final development run contribute to this chart. Each point is the mean absolute difference between the simulated reference separation and 55 m during FOLLOW. The comparison gives each flight equal weight. Averages from all passes can move in the opposite direction when more difficult flights finish.

The time measure pools seconds across those same flights. A counted interval needs two consecutive FOLLOW samples less than 250 ms apart. At both ends the reported distance **and its uncertainty interval** must fit within 50–60 m. A longer flight contributes more time. The metric excludes searching, reacquisition and diversion. It is not the fraction of total air time spent near the bird.

There were real tradeoffs. In case 648 the average error fell from 7.625 to 4.579 m. In case 795 it rose from 20.63 to 22.81 m. Case 711 completed in the final run after a timeout in B, yet averaged 24.57 m error. It spent 51.2 seconds too far away with reported airspeed at least 2 m/s below the request. This diagnostic cannot determine whether available thrust, the speed response or other effects were responsible. Passing the mission checks does not guarantee accurate distance control.

## Wind, recovery and release tests

| Final test | Passed | What happened |
| --- | ---: | --- |
| Interruptions during a 120 s survey | 5/5 | All 15 interruptions ended in verified reacquisition |
| Vertical obstacle exercises | 5/5 | Every flight recorded climb and descent and recovered all three interruptions |
| No local route during search | 5/5 | PX4 confirmed Return after 0.12–0.475 s. No further local guidance was sent after rejection |
| Ground faults | 5/5 | Two GPS dropouts, loss of airspeed, low charge and heartbeat loss all prevented takeoff |

The 15 wind missions covered calm, headwind, crosswind, tailwind and gusts. All landed and disarmed. The ten following missions averaged 3.10 m absolute error. These shorter, standardized tests are separate from the deliberately difficult 38-flight comparison. They did not exercise a blocked return with an unresolved bird nearby.

## Test design

The same patched PX4 SIH airplane build ran in isolated local processes. The [5.5 test harness](CAMPAIGN55.md) and its fixture version, wind profiles, 55 m distance setting and 12 m separation check stayed fixed. These settings are simulator inputs. The vehicle model is a generic fixed wing, and the camera and LiDAR inputs are synthetic. No real aircraft, scanner or image detector participated. No model or model selection code changed.

The 38 cases include all 16 previously incomplete flights, four incomplete obstacle or tracking exercises, eight difficult distance cases and ten additional comparisons. The [case lists](review56.py) are explicit. Selected survey durations were 30, 60 and 180 seconds. This is a deliberately difficult development set. The same seeds permit a paired comparison, but PX4 timing and sensor noise can vary. The controller was developed against these cases, so the results cannot estimate a general success rate.

### Iterations and regressions

| Source | Passes | Landed and disarmed | Interpretation |
| --- | ---: | ---: | --- |
| [5.5 baseline](https://github.com/hyvvs/RaptorBench/commit/66a4221f7042bdb9c9024577ab3d595d21d59d4d) | 25/38 | 27 | Fresh comparison with the original replay checks |
| A | 28/38 | 35 | Early diversion sometimes sent the aircraft around the wrong side of the exercise post |
| B | 35/38 | 35 | Revised turn selection and height control. Separation remained unresolved in 662 and 830. Pose synchronization failed in 711 |
| C | 11/12 | 11 | Separate subset experiment on a slower decay of the outside-turn preference. Case 662 still failed. This change was left out |
| D, current code | 37/38 | 38 | B plus a brief yield on unchanged pose reads. Case 653 failed its log audit |

B also passed five blocked returns, ten tracking and vertical missions and five ground challenges. The baseline passed all five blocked returns as well. A successful blocked return demonstrates the existing fallback. The new point-extent retry is covered separately in [synthetic route tests](../app/test_recovery56.py). It did not trigger during the 38 B flights. A subsequent pass of an intermittent case alone cannot identify the cause of the earlier failure.

The 209 attempt records include all development passes, failures and ground challenges. Each has a distinct ULog digest. Previous revisions remain visible, including the 5.5 replay failures. The 45 retained logs in the separate [telemetry audit](TELEMETRY56.md) are historical recordings and add no new flights. The 312 scanner pairs are offline sensor tests. In those tests, 48 partially observed spans restricted clearance and 24 intermittent crossings were flagged. The same logic blocked 24 real openings with indistinguishable echoes and could not detect any of 24 wires entirely between beams against a background.

## Check the evidence

Run from the repository root with Python 3.11 or newer. These commands check the published calculations, identities, paired denominators, current source fingerprints and chart. They do not reconstruct raw telemetry.

```bash
python3 sitl/review56.py --check-source
python3 sitl/range56.py --check
python3 -m unittest discover -s sitl -p test_review56.py
```

For a fresh comparison, first prepare the [patched PX4 build](CAMPAIGN55.md). Point BUILD to that build directory and OUT to a new output directory. Each invocation runs locally. A nonzero outcome can mean a recorded case failure. Preserve all attempt records.

```bash
ids=$(python3 sitl/review56.py --ids)
python3 sitl/sweep55.py "$OUT/follow56d" --build "$BUILD" --only $ids --jobs 3 --instance 11
python3 sitl/campaign.py "$OUT/winds56d" --build "$BUILD" --modes weak_track vertical blocked_return --sim-speed 4 --jobs 3 --instance 61
python3 sitl/sweep55.py "$OUT/ground56d" --build "$BUILD" --only 381 385 388 421 471 --jobs 2 --instance 81
```

For the baseline use the same IDs and build with the linked 5.5 revision and a separate output directory. The published run used up to ten workers per sweep and five per wind batch. Raw ULogs, build products, intermediate controller snapshots and full per-request traces are outside the repository. Some trials used compact mode. Rebuilding the exact compact report with `python3 sitl/review56.py --root DIR` requires the original named run directories and snapshots trial56a through trial56d. Its digest checks include the retained sweep ULogs when present. New flights will produce different digests.
