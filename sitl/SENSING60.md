# Moving screens and gaps in scanner coverage

[5.9 comparison](SENSING59.md) · [6.0 records](sensing60.json) · [Verifier](sensing60.py) · [Scene definitions](sensing58.py)

**All 258 exercises ended with the same outcome as in 5.9.** The planner completed 183, found no acceptable route in 67 and finished with incomplete tracking in eight. In 32 completed scenes the aircraft passed closer to both the screen and terrain. No sampled separation limit failed.

These seven-second geometric exercises use synthetic Livox scans, a scripted camera interruption and a delayed aircraft response. The simulated obstacles are a moving screen and a rising terrain wedge. The aircraft samples the scene every 0.1 s. Completion requires following before and after the interruption, passing the crossing and ending in FOLLOW. A refusal stops sampling. The separate [direct PX4 crossing study](CROSSING60.md) uses a moving point and flight dynamics from the PX4 simulator.

| Scene | Cases | 5.9 complete | 6.0 complete | No route | Tracking incomplete |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original, no objects | 18 | 15 | 15 | 3 | 0 |
| Original, 2.0 s | 72 | 56 | 56 | 16 | 0 |
| Original, 4.7 s | 72 | 42 | 42 | 28 | 2 |
| Shifted, 2.4 s | 24 | 22 | 22 | 2 | 0 |
| Shifted, 4.2 s | 24 | 20 | 20 | 4 | 0 |
| Shifted, 4.5 s | 24 | 14 | 14 | 4 | 6 |
| Shifted, 5.1 s | 24 | 14 | 14 | 10 | 0 |
| **Total** | **258** | **183** | **183** | **67** | **8** |

## What changed in flight

Of the 168 completed scenes with objects, 136 retained the same minimum distances to the nearest millimetre. The remaining 32 had less horizontal clearance. These comprised 20 crossings at 4.7 s with a 4 m/s screen, plus six each at 4.2 s and 4.5 s with a 5.5 m/s screen. The largest reductions were 0.716 m to the screen and 1.012 m to terrain. The lowest sampled distances across all 168 completions stayed at 12.993 m to the screen and 8.078 m to the terrain footprint. These measurements cannot establish continuous clearance between samples.

All 27 original exercises with a forward scan gap still ended without a route. Two other refusals occurred one step later. During the camera interruptions, the original set produced two false open readings among 1,312 occupied sectors, down from four among 1,306. Blocked readings in clear sectors rose from 604 of 12,019 to 614 of 12,063. The shifted set retained four false opens among 1,106 occupied sectors and 578 blocked readings among 7,844 clear sectors. None of the false opens overlapped occupied geometry inside the final visibility polygon. The aircraft paths and sample counts changed, so these differences alone cannot establish improved sensor accuracy.

## Reproduce the comparison

Use the [simulator Python environment](TEST_PLAN.md) from the repository root. The first two commands verify the saved comparison and run the focused tests. The last two run all 258 scenes again and compare the resulting archive byte for byte.

```bash
python3 sitl/sensing60.py --check-source
python3 -m unittest discover -s sitl -p test_sensing60.py
OUT=$(mktemp -d)
python3 sitl/sensing59.py --simulate candidate --jobs 1 > "$OUT/scenes.json"
python3 sitl/sensing60.py --check-source --pack "$OUT/scenes.json" | cmp - sitl/sensing60.json
```

The archive stores changed fields by row number, counting from one within each schedule in the [5.9 records](sensing59.json). The verifier reconstructs all 258 rows, checks both schedules and the original scoring rules, then compares the full rerun digest and summary. The source check compares the listed modules with this checkout. Only the motion forecast and local planner changed among those modules.
