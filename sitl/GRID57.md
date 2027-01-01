# The 4,500 software exercises

[Summary](grid57/summary.json) · [Seeds and runner](grid57.py) · [Sensitivity check](continuity57.json) · [Flight comparisons](RESULTS57.md)

**4,416 of 4,500 passed.** Repeating the entire suite after the duplicate-reading correction produced byte-identical CSVs. These are deterministic checks of individual components and short simulated paths. The separate PX4 flight campaign uses the full launch-to-landing simulator. The totals answer different questions.

| Exercise | Outcomes | What counts as a pass |
| --- | ---: | --- |
| [Distance](grid57/distance.csv) | 497/500 | Complete a delayed 10 s track with mean absolute error at most 3 m over the final ten FOLLOW samples |
| [Wind](grid57/wind.csv) | 500/500 | Maintain command limits and finish in FOLLOW with changing wind |
| [Bird movement](grid57/bird.csv) | 500/500 | Finish in FOLLOW through simulated horizontal turns and height changes |
| [Post avoidance](grid57/obstacle.csv) | 497/500 | Maintain clearance, pass the post by a full horizon and finish in FOLLOW |
| [Sensor faults](grid57/sensor.csv) | 400/400 | Accept valid measurements and reject the specified scan, camera or alignment faults |
| [Recovery](grid57/recovery.csv) | 400/400 | Check exhausted routes and accept or veto the independent Return review for the expected reason |
| [Launch and landing](grid57/launch.csv) | 400/400 | Recognize expected release settings, launch failures, slide and body contact outcomes |
| [Battery](grid57/battery.csv) | 300/300 | Exercise charge, elapsed time, power, temperature and reserve checks |
| [Telemetry](grid57/telemetry.csv) | 300/300 | Accept healthy sequences and latch relevant stale evidence or timing faults |
| [Combined](grid57/combined.csv) | 622/700 | Vary the bird path, sensor interruption, speed ceiling, delay, wind, post and goal together |

The 2,700 geometric exercises use the actual planner with the [test integrator](kinematics57.py). The aircraft turns at a bounded rate, receives delayed speed and course commands and experiences a simple wind field. The geometric model includes no motor dynamics or calibrated V-tail. Each trajectory checks both bird and post separation with one step of travel deducted. Missing visual evidence cannot support FOLLOW. These small fixtures use idealized observations. Passing a tracking case does not require the full flight to be within the distance band.

The other 1,800 tests use [fault sequences](fault_grid58.py) and [launch and energy checks](flight_grid59.py). In these tests the correct outcome may be a stop. A controller refusal in a geometric exercise counts as a failed completion even if the refusal was appropriate.

## Interpreting the failures

- Three distance trials exceeded 3 m mean error over the last ten following samples. Three post trials ran out of screened routes.
- Of 78 combined failures, 38 had unresolved separation after loss, 36 ended outside FOLLOW and four had no screened route. None of those was recorded as a simulated collision.
- The [5.6 reference](grid_reference57.json) produced the same pass/fail outcome on every paired geometric seed. The mean absolute error of passing combined paths changed from 3.2890 to 3.2876 m. This small change offers little evidence of a practical gain in the simple model.
- In the [separate sensitivity run](continuity57.py), a synthetic tracker gave consistent encounter evidence whenever the same simulated bird was visible. All missing observations remained missing. The normal re-entry tests still applied. Of 700 combined seeds, 622 continued to pass, 74 changed from failure to pass and four still failed. These extra runs do not alter the published score. The result shows the value of correct continuity evidence. It does not justify assuming a bird after a gap is the same individual.

## Reproduction

The generator assigns one unique seed per row. Every fifth row in each category carries the reserved label. There were 878 passes among the 900 reserved rows. The split was evaluated in the same software campaign. It is not a blinded external validation.

From the repository root with the usual test dependencies installed, run the following commands. The first command verifies the CSVs and also returns a nonzero status when any exercise failed. The second runs a fresh campaign into a new directory. A single ID prints its result without changing the saved evidence.

```bash
python3 sitl/grid57.py
python3 sitl/grid57.py --run /path/to/empty/output --jobs 4
python3 sitl/grid57.py --case 3815
python3 sitl/continuity57.py --jobs 3
```

For the 5.6 reference place the same grid57.py and kinematics57.py in a separate checkout of the [reference revision](https://github.com/hyvvs/RaptorBench/commit/7670b5e657a917be41271965f105b6be671d51a0) under sitl. Run only the groups `distance wind bird obstacle combined` with the `--groups` option. The reference summary stores the CSV digests. The profile, battery and watchdog tests need the newer code.
