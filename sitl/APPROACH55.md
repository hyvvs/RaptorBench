# Landing repeatability in the PX4 simulator

**First contact, slide and final stop answer different questions.** The aircraft can touch down close to the planned point and still stop several metres away. First contact and final stop are radial distances from that same point. Slide measures the path travelled after contact. Adding slide to first-contact error would ignore the direction of travel.

## What the 5.4 wind campaign shows

The [archived campaign](wind54.json) contains 44 measured landings in 45 attempts. One tailwind attempt ended before launch. The table compares repeatability and prediction on those 44 observed landings. Lower prediction error is better. All distances are in metres.

| Quantity | Observed mean | Worst observed | Repeat standard deviation | Pooled prediction RMSE | Wind prediction RMSE |
|---|---:|---:|---:|---:|---:|
| First contact | 1.735 | 5.054 | 0.773 | 1.0218 | 0.8698 |
| Slide | 7.919 | 8.910 | 0.423 | 0.4276 | 0.4325 |
| Final stop | 6.869 | 8.459 | 0.790 | 1.1846 | 0.9981 |

Wind helped predict first-contact and final-stop distances here. **For slide, the simpler pooled prediction performed slightly better on root mean squared error (RMSE).** A headwind illustrates why the distinction matters. Mean contact error rose to 2.72 m from 0.96 m in calm air. Mean stop error fell to 5.45 m from 7.40 m. These are simulator measurements on one level-ground model with mild winds.

## Reproduce the comparison

Run from the repository root with Python 3. The reader uses only the standard library. The first command works with the archived 5.4 data. The second takes a 5.5 wind report from `campaign.py` and the separate sweep directory from `sweep55.py`. Either report can be read on its own. Omit `--markdown` for JSON.

```bash
python3 sitl/approach55.py sitl/wind54.json --markdown
python3 sitl/approach55.py sitl/wind54.json path/to/wind55.json \
  --surfaces path/to/sweep55 --markdown
(cd sitl && python3 -m unittest test_approach55)
```

The analysis runs offline and has no access to the controller. It reads reported landing results and checks ULog identities for duplicates across all inputs. Rechecking the original telemetry requires the retained trial logs and the campaign audit.

## How to read the evidence

- **Measurement counts** include independently audited `landing_only` records after unrelated mission failures. They remain failed missions. The report counts records with no landing evidence separately and lists each metric’s sample size. An unattempted or still-running case has no finished record. A partial input produces a partial result. The full design has 45 wind attempts per version and 100 dedicated surface cases.
- **Observed spread** is the sample standard deviation. For repeatability the analysis groups observations by wind and mission mode, or by surface in the calm sweep. It pools variances weighted by the number of observations minus one in each group. A lone observation contributes no variance estimate.
- **Held-out predictions** leave out all rows of one repetition at once. For the dedicated surface sweep a repetition is a preassigned block of six surface indices. The pooled reference predicts the mean of all remaining measurements. The alternative predicts the mean for the planned wind or surface. It uses no approach speeds, touchdown data or other outcomes from the withheld repetition. If fewer than two training rows remain for a condition, the code uses the pooled reference and counts that fallback. With fewer than two training rows overall, the observation remains unscored.
- **Cross-version testing** fits only the 5.4 wind records, then scores every available 5.5 wind landing with that fixed fit. This checks whether estimates transfer to later repetitions of familiar conditions. It cannot establish performance in unseen weather.
- **Coverage** counts observations within one corresponding training standard deviation of the predicted mean. Small samples and outliers can make that band misleading. It gives no guaranteed coverage. The JSON also includes mean absolute error and the mean training spread.
- **Surfaces** use only dedicated calm-air surface trials with measured landing data. The six simulated friction settings are described in [PHYSICS55.md](PHYSICS55.md). The reader ignores mixed cases, hypothetical tilted-plane replay estimates and unflown scenarios. The ordinary wind reports contain no independent surface contrast. Any observed difference belongs to the simulator’s contact model. Real landing margins still require measured airframe and field results.
