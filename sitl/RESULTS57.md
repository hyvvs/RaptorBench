# Raptor Bench 5.7 development flight study

[Plan and open work](../ROADMAP.md) · [Flight dashboard](Flight_study57.html) · [Attempt records](qualification57.json) · [Software exercises](GRID57.md)

**63 of 65 final flight attempts passed.** The two remaining cases stopped without a confirmed landing and disarm. The five separate PX4 ground checks all prevented takeoff. Distance accuracy improved slightly on average, with mixed results across flights. This branch remains experimental.

These local PX4 simulations used the generic SIH airplane, simulated bird observations and simulated scan geometry. No physical aircraft, camera, bird, scanner, ROS 2 network or YOLO model participated. The 55 m goal, ±5 m analysis band and 12 m exclusion in this study are simulator fixtures. The application still uses the researcher's flight settings.

## What changed

The [speed controller](../app/flight_dynamics.py) compares a sustained airspeed shortfall with recent acceleration and height loss. Under stable tracking and wind estimates it can ease excess demand and reduce unnecessary lateral motion before [route checks](../app/local_guidance.py). It smooths brief gaps in turn evidence and clears its response history on a track interruption. Repeated frames or aircraft poses cannot add speed response evidence. It does not measure available motor thrust.

The [telemetry watchdog](../app/WATCHDOG58.md) accounts for increases in source-to-receipt delay before each guidance send. It records the limiting deadline. It does not extend an existing deadline. [Flight review](../app/OBSERVATION60.md) now reports continuous periods and why each ended. This work adds sensor and recovery tests. The scanner geometry and Return eligibility rules remain those of 5.6.

## First attempts on the final controller

| PX4 exercise | Passed | Confirmed landing and disarm | Observation |
| --- | ---: | ---: | --- |
| Difficult scenarios from 5.6 | 37/38 | 37 | Case 767 ran out of paths during a tracking interruption |
| Separate weather, surface, camera, airframe and mixed scenarios | 11/12 | 11 | Case 59 reached a telemetry deadline during airborne review |
| Interrupted tracking across five wind profiles | 5/5 | 5 | All 15 interruptions ended in verified recovery |
| Vertical avoidance across the same profiles | 5/5 | 5 | Both climb and descent confirmed on every flight. All 15 interruptions resolved |
| Blocked route during search | 5/5 | 5 | Return confirmed in 0.050–0.505 s, with no further local guidance after rejection |
| Separate ground fault checks | 5/5 | Not applicable | Two GPS dropouts, lost airspeed, low charge and lost heartbeat all prevented takeoff |

The 5.6 D reference also passed 37 of the same 38 difficult flights, but all 38 landed. Its failure in case 653 was a postflight log conflict. Case 653 passed on 5.7 B. The 12 separate cases passed 12/12 on a fresh 5.6 run. **The similar pass count hides a loss of confirmed completions.** This result does not justify replacing the earlier controller for field use.

## Distance during following

Each comparison includes the same flights on each side. The two sets have different difficulties. The 12 separate scenarios were outside the 38 development cases but had appeared in the earlier 900-case campaign.

| Metric | Difficult 5.6 D | Difficult 5.7 B | Separate 5.6 D | Separate 5.7 B |
| --- | ---: | ---: | ---: | ---: |
| Flights passing on both versions | 36 | 36 | 11 | 11 |
| Mean absolute distance error per flight | 9.35 m | 9.14 m | 4.53 m | 4.26 m |
| Median flight error | 4.47 m | 4.14 m | 1.83 m | 2.87 m |
| Follow time | 2,132.56 s | 2,134.97 s | 446.50 s | 447.01 s |
| Time supported within 50–60 m | 986.94 s | 1,029.21 s | 226.95 s | 230.30 s |
| Share of follow time in band | 46.28% | 48.21% | 50.83% | 51.52% |
| Time too far away with a sustained airspeed shortfall | 776.28 s | 731.64 s | 129.40 s | 125.83 s |
| Minimum logged survey airspeed | 9.41 m/s | 9.30 m/s | 9.38 m/s | 9.69 m/s |
| Closest horizontal pass to the test post | 6.06 m | 5.97 m | 7.37 m | 7.35 m |
| Longest interval between active requests | 115 ms | 120 ms | 115 ms | 120 ms |

Mean error improved in 22 of the 36 difficult pairs and five of the 11 separate pairs. The separate median worsened by about a metre. Flights receive equal weight in the error comparison, which uses simulated reference positions. The band percentage pools time. An interval needs two consecutive FOLLOW samples less than 250 ms apart. At each end the entire reported distance uncertainty interval must fit the band. Search, diversion and lost observations do not count as follow time. Small differences can arise from scheduling and sensor noise.

### What the speed measurements mean

The [throttle audit](THRUST57.md) found motor requests of at least 99% at 2,444 of 2,777 sampled shortfall instants in the 12 highest-error passing flights from the retained **5.6 B** run. The controller had little additional simulated motor output available. A lower speed request can also reduce the reported shortfall without helping distance, so compare both measurements.

The 5.6 D raw traces were unavailable for the height study. Across the 34 common passes with 5.6 B, mean maximum height loss from the start of active guidance changed from 8.42 to 8.03 m. In the 12 highest-error flights it changed from 17.87 to 17.30 m and mean distance error fell from 21.78 to 20.60 m. That level of error remains substantial. The [V-tail estimates](AIRFRAME59.md) use separate assumptions and have no effect on these flight results.

## Observation periods in the wind tests

[Per-flight clip evidence](clips57.json) · [Rebuild the observation study](clips57.py)

The ten 120-second tracking and vertical avoidance exercises included calm, headwind, crosswind, tailwind and gusts. Their average flight error was 2.79 m. Each had at least one continuous observation of five seconds meeting the distance, timing, tracking and uncertainty criteria. The five blocked-route searches had no bird to observe and are excluded.

| Exercise | Qualifying periods | Qualifying time | Active survey time | Share |
| --- | ---: | ---: | ---: | ---: |
| Interrupted tracking | 13 | 382.60 s | 599.495 s | 63.82% |
| Vertical avoidance | 20 | 354.68 s | 599.490 s | 59.16% |
| Together | 33 | 737.28 s | 1,198.985 s | 61.49% |

The denominator includes searching, tracking loss and diversions. It measures the opportunity to observe during these standardized exercises. The harder paired set above uses a different denominator and different missions. The simulator provided observations directly, so these results cannot establish real video quality or correct identity.

## What failed and what repeated

- **Case 59.** A newer packet superseded the reviewed packet. At the 20 ms limit the controller withheld transmission. An immediate repeat passed. Three further runs on each version also passed. The telemetry stop was intermittent. A later successful run cannot establish its cause.
- **Case 767.** The original and immediate repeat both failed. Each controller then passed only one of three additional runs. In the five failed repeats with complete traces, the last pre-interruption fix was 0.535–0.945 s old at rejection. Each final frame said tracking, but one previous position was still held. The [continuity rule](../app/local_guidance.py) retains it for at least one second. Local planning exhausted its choices, and [Return review](../app/route_recovery.py) rejected the unresolved observation. The recorded scans had 72 sampled sectors and a nearest return at 56 m. The traces do not identify which check ruled out every individual turn. Removing the previous position on the first new frame would assume identity without evidence.
- **Earlier trial A.** The difficult set passed 36/38. Case 662 stopped on unresolved separation and case 828 failed its airspeed evidence check after landing. All 12 separate cases passed. Of 15 wind trials, 14 passed. The vertical tailwind flight landed but its position timestamps failed validation. In three additional 662 runs per version, 5.6 D passed zero and A passed three. Revision B stopped a repeated pose or frame from advancing the speed response estimate. The available results cannot isolate its effect on mission success.

Separate [software exercises](GRID57.md) produced 4,416 passes and 84 failures. In a sensitivity check on the 700 combined exercises, ideal evidence linking the same simulated individual across an interruption resolved 74 of 78 failures. No missing frames were supplied. This is a diagnostic experiment. Real birds do not provide known identities.

## Accounting and reproduction

The [archive](qualification57.json) includes **162 PX4 flight attempts** across controllers, exploratory runs and repeats, plus **five PX4 ground tests**. Each record has a distinct ULog digest. The main 65 are included once. The additional 97 are 65 A trials, 12 fresh 5.6 comparisons, six repeats of case 662, two immediate repeats of 59 and 767 and 12 further paired repeats of those cases. The historical 5.6 reference, offline log replays, second software run and sensitivity exercises add no new PX4 flights.

From the repository root, verify the recorded totals and current source fingerprints. The dashboard can be opened locally without a network connection.

```bash
python3 sitl/qualification57.py --check-source
python3 sitl/clips57.py
python3 sitl/brief57.py --check
python3 -m unittest discover -s sitl -p 'test_*57.py'
```

For fresh flights, prepare the [same PX4 SIH build](CAMPAIGN55.md). Use a new output directory and set BUILD to the build directory. Run each command separately and keep the failed runs. A recorded failure can produce a nonzero exit status.

```bash
ids=$(python3 sitl/review56.py --ids)
python3 sitl/sweep55.py "$OUT/batch57b" --build "$BUILD" --only $ids 59 127 195 286 532 611 671 695 723 746 821 877 --jobs 3 --instance 11
python3 sitl/campaign.py "$OUT/winds57b" --build "$BUILD" --modes weak_track vertical blocked_return --sim-speed 4 --jobs 3 --instance 61
python3 sitl/sweep55.py "$OUT/ground57b" --build "$BUILD" --only 381 385 388 421 471 --jobs 2 --instance 81
```

For paired repeats run the sweep with `--only 59 767` three times in each checkout using a different directory each time. The [5.6 reference](https://github.com/hyvvs/RaptorBench/commit/7670b5e657a917be41271965f105b6be671d51a0) used the same PX4 binary. All these trial settings belong to a simulator. Timing, sensor noise and worker count affect repeatability.

The published records contain compact results, source fingerprints and hashes. Full ULogs, command traces and intermediate build folders are outside Git. Some trials used compact mode. Regenerating the exact original archive with `qualification57.py --root DIR` requires the original named run folders and frozen source snapshots. New flights have new digests. The 4,500 software cases have [separate reproduction instructions](GRID57.md).
