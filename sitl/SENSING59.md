# Recovery after a moving obstruction

[Previous study](SENSING58.md) · [Paired records](sensing59.json) · [Comparison](sensing59.py) · [Planner](../app/local_guidance.py)

**42 of 72 late crossings finished with tracking, up from zero.** On the original 162 exercises, 113 finished with tracking compared with 71 on 5.8. The same 47 routes remained blocked. The change helped recover a view after the aircraft turned away. It did not prevent the original interruptions or increase the number of paths that passed the clearance checks.

## What changed

After a sharp diversion the camera sometimes lost the bird. Once the separation hold cleared, the aircraft searched along its new heading. That could lead it farther from its original survey direction for the rest of the exercise.

The [planner](../app/local_guidance.py) now remembers the measured ground course when the direct path fails a visibility, static obstacle or moving obstacle check. It can prefer that course again only if a moving-contact forecast ruled out a candidate during such a diversion. The preference expires after two local path lengths at the initial ground speed, using at least the configured minimum airspeed for the time calculation. Additional obstructions cannot extend the original timer.

The preference applies only during search, after prior sightings have cleared and with no fresh fix, unresolved visual state or refined height column. It uses no predicted bird position. The planner tests the new turn against current scanner coverage, obstacle history, projected contacts, the fence, turn space and separation. If no path qualifies, the usual refusal still applies. Following requires fresh visual evidence and a motion fit. The flight log exposes the preference as `feedback.resume_survey_course`.

## Original exercises

| Scene | Cases | Completed on 5.8 | Completed on 5.9 | No route on 5.9 | Tracking incomplete on 5.9 |
| --- | ---: | ---: | ---: | ---: | ---: |
| No objects, with or without a scan gap | 18 | 15 | 15 | 3 | 0 |
| Crossing at 2.0 s | 72 | 56 | 56 | 16 | 0 |
| Crossing at 4.7 s | 72 | 0 | 42 | 28 | 2 |
| Total | 162 | 71 | 113 | 47 | 2 |

Both controllers lost the view after the scripted gap in 44 cases. The new controller recovered in 42 of those and kept all 71 earlier completions. All 24 crossings without a mask finished. In the two remaining incomplete tracks, the 4 m/s screen crossed at 4.7 s, the gap started at 1.4 s and the scan mask was 20° off the nose. One ran in each direction.

The 27 exercises with a forward gap still ended with no route. In the other 20 refusals, projected obstacle motion ruled out at least one path. Individual sector checks still showed four false open readings out of 1,306 occupied samples. In all four the visibility polygon clipped the occupied section. The 604 blocked readings out of 12,019 clear samples also remain. Minimum sampled horizontal distances were 13.242 m to the moving screen and 7.639 m to the terrain footprint. Minimum bird distance was 55.000 m.

## Additional crossing times

After freezing the controller, we compared both revisions in 96 more scenes. Each crossing time used both travel directions, speeds of 3.5 and 5.5 m/s, interruption starts at 1.2 and 1.6 s, and either no mask or a three-sector mask centred 30° left or right. Every other part of the sensing and motion fixture stayed the same. These are additional variations on the same simulated geometry. The case mix differs from the original schedule, which also includes forward gaps.

| Crossing | Cases | Completed on 5.8 | Completed on 5.9 | No route on 5.9 | Tracking incomplete on 5.9 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2.4 s | 24 | 22 | 22 | 2 | 0 |
| 4.2 s | 24 | 0 | 20 | 4 | 0 |
| 4.5 s | 24 | 0 | 14 | 4 | 6 |
| 5.1 s | 24 | 0 | 14 | 10 | 0 |
| Total | 96 | 22 | 70 | 20 | 6 |

The planner recovered tracking in 48 of the 54 cases that lost the view. All 22 prior completions and all 20 refusals kept their outcomes. Of the 32 cases without masks, 28 completed. The six incomplete tracks involved the 3.5 m/s crossing at 4.5 s. A replay of all eight incomplete tracks across the two studies found moving forecasts but no turn for which motion was the first failed condition. The new preference therefore stayed inactive. Earlier clearance checks can conceal additional reasons for rejection. The records cannot establish that a different turn would have been clear.

There were four false open readings out of 1,106 occupied samples. Again none overlapped the occupied geometry inside the final visibility polygon. There were 578 blocked readings out of 7,844 clear samples. Minimum sampled distances were 12.993 m to the screen, 8.078 m to the terrain footprint and 55.000 m to the bird.

## Scope and reproduction

These are seven-second geometric exercises using the [existing sensor fixture](sensing58.py). They include the real planning code, synthetic Livox cloud processing, a synthetic camera and a delayed geometric aircraft response. They are separate from PX4 flight attempts. Completion requires following before and after the interruption, passage beyond the crossing, a final FOLLOW request and no sampled margin violation. Samples are 0.1 s apart and stop at refusal. The results cannot establish physical detection rates, continuous clearance or what happens after a route refusal.

From the repository root, verify the saved comparison and run the focused tests.

```bash
python3 sitl/sensing59.py --check-source
python3 -m unittest discover -s app -p test_motion_resume.py
python3 -m unittest discover -s sitl -p test_sensing59.py
```

For a new comparison set `BASE` to an independent [5.8 checkout](https://github.com/hyvvs/RaptorBench/commit/d9674f6a53d1fc362f1e940c831c0c6bd1a14353) and `OUT` to a new directory. The baseline uses its published 162 original results and runs the 96 new scenes. The candidate runs both sets. Both commands import the fixture and planner from their respective checkouts.

```bash
python3 sitl/sensing59.py --simulate baseline --root "$BASE" > "$OUT/before.json"
python3 sitl/sensing59.py --simulate candidate > "$OUT/after.json"
python3 sitl/sensing59.py --pack "$OUT/before.json" "$OUT/after.json" > "$OUT/paired.json"
cmp sitl/sensing59.json "$OUT/paired.json"
```
