# Separating the landing aim from the scored mark

In the [5.9 campaign](records59/results59.csv), first contact in cases 75 and 104 was within 1.80 and 2.34 m of the surveyed mark. The simulated aircraft kept sliding. Its stopping errors reached 10.348 and 10.102 m, outside the 10 m radius.

For the next PX4 comparison, the [SIH test mission](mission.py) commands an aim 1.4 m earlier along the eastbound approach. Every wind and surface uses the same adjustment. The survey point for evaluating first contact and final stop remains 47.3962129° N, 8.5479784° E. Rounding the commanded longitude to PX4 readback resolution gives 8.5479599° E, a westward shift of 1.397 m.

[The helper](landing_aim60.py) checks the original landing geometry and changes the command before the usual mission and fence review. The trial records the aim, mark and requested shift in the scenario. The [flight review](validate.py) confirms the uploaded command against PX4's LAND setpoints and reconstructs the original approach tangent and mark for scoring. [The independent landing review](landing_series.py) still measures both endpoints against its original fixed coordinate. All existing thresholds and the PX4 executable stay the same.

This is a simulator-specific adjustment. The app does not change an operator's plan. A real landing would require aircraft and surface measurements. A different aim can change the approach dynamics and landing time. It does not shorten the physical slide.

## Choosing the adjustment

[The calibration](aim_study60.py) used the 660 [signed contact and stop vectors](landing_vectors60.json) available in the compact records of the [5.5 expansion](results55.csv). These include 617 passes and 43 failed mission checks. The four additional landing-only summaries for cases 622, 643, 774 and 813 contained radial distances only. The calculation checks the original file hash and each vector's magnitude against the archived radial error.

We translated the two endpoints of each flight westward by the same amount, leaving the measured north coordinate unchanged. For each lead from 0 to 10 m in 0.1 m steps, we took the larger error in each flight and scored the worst of those. The lowest value occurred at 1.4 m. The numbers below are translated historical measurements. They assume the whole trajectory shifts without changing the slide or aircraft response.

| Earlier aim (m) | Mean first contact error (m) | Mean stop error (m) | Worst first contact error (m) | Worst stop error (m) | Worst of both (m) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.0 | 2.121 | 4.330 | 7.158 | 9.918 | 9.918 |
| 0.5 | 2.469 | 3.955 | 7.653 | 9.418 | 9.418 |
| 1.0 | 2.870 | 3.625 | 8.149 | 8.919 | 8.919 |
| 1.3 | 3.128 | 3.450 | 8.447 | 8.619 | 8.619 |
| **1.4** | **3.216** | **3.395** | **8.547** | **8.519** | **8.547** |
| 1.5 | 3.305 | 3.342 | 8.646 | 8.419 | 8.646 |
| 2.0 | 3.762 | 3.107 | 9.143 | 7.919 | 9.143 |

There is a tradeoff. This choice increases the estimated mean first contact error by 1.095 m while reducing the estimated mean stop error by 0.935 m. Only a new PX4 flight can establish the actual endpoints.

## Separate PX4 check before the full campaign

The initial repeats below are distinct SIH runs, outside the 900-case campaign. The earlier-aim runs passed the PX4 LAND setpoint check and the independent ground-truth endpoint review. Unchanged 5.9 also passed both repeats. Variability between flights limits causal attribution.

| Case | Command | Contact error (m) | Stop error (m) | Slide (m) | ULog SHA-256 prefix |
| --- | --- | ---: | ---: | ---: | --- |
| 75 | Original | 0.751 | 9.231 | 9.84 | `70e3cab95e3b` |
| 75 | Earlier | 1.565 | 9.041 | 8.42 | `213deb54af20` |
| 104 | Original | 2.290 | 7.733 | 8.31 | `e066aef6e8ff` |
| 104 | Earlier | 3.249 | 6.519 | 9.69 | `5744b6411794` |

Both earlier-aim runs ended closer to the mark but touched down farther away. Slide increased in one and decreased in the other. The simulated model also settled as much as 0.33 m below the ground plane on these four runs. Horizontal error measurements cannot establish the impact or sliding response of the proposed aircraft.

## Verification

Run the following from the repository root with the [simulator environment](TEST_PLAN.md).

```bash
python3 sitl/aim_study60.py
python3 -m unittest discover -s sitl -p test_landing_aim60.py
```
