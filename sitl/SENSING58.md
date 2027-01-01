# What happens when the view breaks during avoidance?

[Runner](sensing58.py) · [Per-case records](sensing58.json) · [Tests](test_sensing58.py) · [Earlier software exercises](GRID57.md)

**71 of 162 short exercises finished with the bird back in view and the planner following it.** In 47 others the planner rejected every available turn. In the remaining 44 the simulated bird went outside the camera view after an avoidance manoeuvre. These are new geometry and sensor exercises, separate from the PX4 missions and the 4,500 earlier software checks.

## Where the runs stopped

| Exercise | Complete | No local route | Tracking incomplete |
| --- | ---: | ---: | ---: |
| Camera interruption alone | 3 | 0 | 0 |
| Interruption and missing scan sectors | 12 | 3 | 0 |
| Interruption, moving screen and rising terrain | 12 | 0 | 12 |
| All conditions together | 44 | 44 | 32 |
| Total | 71 | 47 | 44 |

The moving screen crossed the original course after either 2.0 or 4.7 seconds. In the earlier group 56 of 72 exercises finished. In the later group none finished. A late crossing forced a choice between retaining a continuous view and finding a path past the obstacles. In 28 of these cases no turn passed review. In 44 the aircraft continued but lost the view. A route refusal ends the exercise immediately. It counts against completion even when stopping guidance is the intended response.

Each evaluated turn records its first rejection reason. Across the 47 exhausted searches, 27 had only coverage vetoes, two had only projected moving-contact vetoes and 18 had both. Of the 4,919 rejected candidates in those searches, 4,501 failed the visibility check and 418 failed the moving-contact check. Coverage includes the effects of measured contacts and blind regions. Earlier checks can hide additional reasons to reject the same turn. A moving-contact forecast can also result from a changing series of nearby terrain echoes.

All 27 cases with three missing sectors centred straight ahead stopped, including three without objects. A later unobstructed sweep cannot be assumed while the current route lacks evidence. Of the 73 exercises that resumed FOLLOW after the scripted gap, two later exhausted their routes.

## Did the scanner see the obstruction?

For each camera-gap frame reached before stopping, the test compares 25 forward sectors with the known scene geometry. The independent check intersects each five-degree sector out to the 29 m horizon with the portion of the screen and wedge inside the level flight band. The curved outer boundary uses half-degree chords. The scanner receives synthetic first returns and has no access to this reference.

| Reference geometry | Supported to the horizon | Blocked by return or span | Insufficient evidence |
| --- | ---: | ---: | ---: |
| Occupied | 4 | 1,078 | 224 |
| Clear | 10,232 | 604 | 1,183 |

Four of 1,306 occupied sector readings falsely appeared open. All four occurred next to the masked scan region. The [visibility polygon](../app/local_guidance.py) uses the smaller range at each shared edge. Intersecting that polygon with the affected sectors excluded the occupied parts in all four instances. The planner also checks the swept corridor, altitude, stored contacts and motion. The sector result alone cannot establish that a course was accepted or would collide.

Of 12,019 geometrically clear readings, 604 were blocked. These conservative restrictions include uncertainty margins and the effect of nearby returns. Unsupported sectors form a separate category. All counts describe repeated readings in a small set of synthetic scenes. They cannot establish field detection rates.

Minimum sampled horizontal distances to the screen and the terrain footprint were 13.242 m and 7.639 m. The minimum three-dimensional bird distance was 55.000 m. Measurements stop at the last simulated pose, including for rejected cases. No sample violated the test margins. These observations are spaced 0.1 seconds apart and provide no guarantee for continuous motion or what happens after rejection.

## Reproduction and limits

The [planner](../app/local_guidance.py), [scan and height checks](../app/horizon_scan.py), [vertical map](../app/vertical_guidance.py) and [motion vetoes](../app/avoidance_motion.py) run against generated measurements. There is no vehicle connection, detector, real scanner, handover to PX4 or simulated landing. All scanner times, speeds and distances below are test inputs.

- Each case runs for at most seven seconds. The fixed-wing geometry integrator applies commands after two steps. The bird flies north, initially 55 m ahead. The camera has a limited view and reports four ambiguous frames starting at 1.0, 1.4 or 1.8 s. The planner receives no synthetic identification shortcut during or after the interruption.
- The scanner has 72 sectors and 42 rays in each. The fixture models first intersections with a moving vertical screen and a solid terrain wedge. Other returns come from an ideal background at 46 m. The levelled ray pattern is rotated into the sensor frame for roll. It does not reproduce Livox beam timing, reflectance or motion distortion.
- The 1.3 m wide screen travels east or west at 4 or 6 m/s. A four-metre-wide terrain wedge rises 4.5 m over nine metres on the opposite side from the screen's initial position. In masked cases the scanner loses three adjacent sectors for the same four frames as the camera. The masked centre is straight ahead, 20° left or right, or 40° left or right. Every applicable combination runs once.
- Completion requires FOLLOW before and after the interruption, passage beyond the north coordinate of the crossing, a final FOLLOW request and no sampled margin violation. The simulation tests recovery within this window. It does not model an extended search.

From the repository root, the first command verifies the saved matrix, counts and summary. The next two run focused tests and generate an independent copy. Use an unused output path.

```bash
python3 sitl/sensing58.py
python3 -m unittest discover -s sitl -p test_sensing58.py
python3 sitl/sensing58.py --run --jobs 3 > /path/to/fresh-study.json
cmp sitl/sensing58.json /path/to/fresh-study.json
```
