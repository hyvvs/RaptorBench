# Raptor Bench 6.2 · Supplementary PX4 experiments

[Primary results](RESULTS62.md) · [13 exploratory crossings and 3 landing trials](followup62.json) · [30 fresh crossings and trajectories](rollout62.json)

These tests investigate two failures observed during the main run. Each used a different configuration. None replaces a completed result. The default controller and the PX4 build in the [900-case campaign](CAMPAIGN62.md) are unchanged.

## Headwind recovery

The 6.2 controller verified 29 of 30 crossings. During [headwind case 1004](CROSSING62.md#the-two-difficult-directions), the aircraft regained sight of the bird too late to confirm its motion before reaching the exclusion around its last known position. We explored three changes on that left-to-right case.

| Controller change | Verified | Finding |
| --- | ---: | --- |
| Recalculate clearance from the last sighting during the return instead of using its original range | 0/3 | All three stopped at the separation check. |
| Allow the initial turn preference below 6 m of lateral travel and 45° of heading change | 4/5 | One flight still stopped after visual loss. |
| Allow one extra response interval and more lateral room before turning back | 5/5 | Selected for a fresh test on the complete crossing schedule. |

The [candidate patch](rollout62.patch) acts only on a continuing crossing with a nose offset into the turn greater than 0.10 radians. It changes the limits on a **preference** among screened turns. The lateral threshold becomes the 3 m base margin plus the distance at maximum modelled ground speed over one 0.35 s response interval, 11.05 m total. The heading threshold becomes 60°. The time limit increases from 2.10 to 2.45 s after the first hint. It leaves motion, coverage, bird separation and reacquisition criteria unchanged.

### Full crossing comparison

**The separate candidate verified 30/30.** This is a new set of 30 flights using the original PX4 binary, scanner settings and crossing fixture. The three headwind 1004 results were 15.58 m, 14.44 m, 15.91 m, in run order. The original controller recorded 17.50 m, incomplete, 13.62 m in its three runs.

| Wind | Primary 6.2 | Longer turn | Smallest verified separation with longer turn |
| --- | ---: | ---: | ---: |
| Calm | 6/6 | 6/6 | 15.76 m |
| Headwind | 5/6 | 6/6 | 14.44 m |
| Crosswind | 6/6 | 6/6 | 16.29 m |
| Tailwind | 6/6 | 6/6 | 15.99 m |
| Gusts | 6/6 | 6/6 | 13.38 m |

The latest return to following among passes was 1.870 s after closest approach, compared with 1.677 s in the primary study. The shorter continuing-turn response allowance was used on 0 of the candidate flights. There were 30 complete eight-second position recordings. All 30 met the original crossing criteria.

The candidate was selected after observing case 1004. The comparison uses new flights on the same scenarios and the simulator can vary between runs. There is no independent validation on a different set of obstacle trajectories, on the full 900-case campaign with this candidate or on physical hardware.

## Landing marker

All three trials on the [separate PX4 simulator build](../px4/LANDING_MARKER62.md) passed. This experiment used the primary 6.2 Raptor Bench controller. It did not include the longer turn preference.

| Case | Marker time | Next approach command | Landing contact error | Final stop error |
| --- | ---: | ---: | ---: | ---: |
| 532 | 75.705 s | 75.755 s | 2.890 m | 4.569 m |
| 533 | 73.040 s | 73.090 s | 2.670 m | 5.695 m |
| 773 | 103.610 s | 103.660 s | 2.428 m | 1.714 m |

In each recording the marker issued no redundant position command. The new approach setpoint followed 50 ms later, with LAND as the next setpoint and an actual LAND command later. The same-tick scheduling of cases 532 and 533 did not recur. Case 773's earlier altitude conflict happened during climb entry, outside the marker change.

## Mixed case 809

The main flight passed its fixed post, then stopped at 93.780 s after losing sight of the bird. Its failure in 6.1 had been a conflicting airspeed timestamp. The 6.2 issue is different from the moving crossing because it happened well after the fixed post without a confirmed moving obstruction.

We flew [six further trials](ambiguity62.json) in pairs with the same scenario and original PX4 binary. The control used the scored controller. The alternative added a small penalty to an initial diversion that would increase the existing nose offset relative to the ground course just after the bird was lost. All candidate turns still required the original checks.

The unchanged controller passed 3/3. The alternative passed 2/3 and stopped on visual loss in the second trial. The runs started independently and had different timing. This small sample does not establish a benefit. The alternative was excluded from the controller and the scored failure remains.

## Verification

Run the following from the repository root in the [simulator environment](CAMPAIGN62.md).

```bash
python3 sitl/followup62.py --joint
python3 sitl/rollout62.py --joint
python3 sitl/ambiguity62.py --joint
git apply --check --whitespace=error-all sitl/rollout62.patch
```

The [collector](followup62.py) checks the source changes, study settings, retained flight identifiers and marker sequence. The [crossing audit](rollout62.py) checks the SHA-256 of every listed controller module against the primary study except the one named in the patch. It matches that file to the selected variant. It also recomputes closest approach and requires distinct logs for each study.

To repeat the candidate test, use a disposable copy of the scored checkout with no prior experimental changes. Set `BUILD` to the same original PX4 simulator build and `OUT` to a new directory. Use the same simulator environment as the main study and a free range of instance numbers.

```bash
set -e
git apply --whitespace=error-all sitl/rollout62.patch
export RAPTOR_SIM_AFFINITY=1
mkdir "$OUT"
for i in 1 2 3
do
    python3 sitl/crossing59.py "$OUT/cross$i" --build "$BUILD" --instance 54 --jobs 3
    python3 sitl/rollout62.py --batch "cross$i" --root "$OUT" --source "$PWD" > "$OUT/cross$i.json"
done
python3 sitl/rollout62.py --root "$OUT" > "$OUT/study.json"
```

For the independent marker experiment, start from the unmodified 6.2 controller and the [patched simulator build](../px4/LANDING_MARKER62.md). Set `MARKER_BUILD` to its build directory and `MARKER_OUT` to a new directory.

```bash
export RAPTOR_SIM_AFFINITY=1
python3 sitl/sweep55.py "$MARKER_OUT" --build "$MARKER_BUILD" --only 532 533 773 --instance 61 --jobs 2
```
