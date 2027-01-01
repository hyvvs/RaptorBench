# Reproduce the 5.9 PX4 campaign

[Results](RESULTS59.md) · [Case table](records59/results59.csv) · [Summary and hashes](records59/summary.json) · [Collector](campaign59.py) · [Original test matrix](CAMPAIGN55.md#test-matrix)

## Verify the published comparison

Run from the repository root with the [simulator Python environment](TEST_PLAN.md). This reads all 900 audit records, reconstructs the totals and CSV, and checks the recorded source files against this checkout. It starts no simulator.

```bash
python3 sitl/campaign59.py --check-source
python3 -m unittest discover -s sitl -p test_campaign59.py
```

The archive holds four JSON batches with 225 attempts each. The `columns` entry names the fields in each row. Each case keeps its original outcome, graded outcome, failure detail, available measurements and evidence hashes. The summary includes file hashes and separate lists of the flight and ground source files checked. These checks cover the archived evidence. They cannot reconstruct raw logs or independently verify every sensor sample.

## Run the same 900 cases

Use the [pinned PX4 build](../px4/README.md#build-the-landing-comparison) and [SIH setup](CAMPAIGN55.md#reproduction-on-linux). Use an empty output directory and a clean, fixed source snapshot. Run from the repository root. Set `BUILD` to the absolute path of the PX4 build directory containing `bin/px4`. Set `OUT` to a new absolute directory name. The collector requires the same PX4 executable digest as the replacement 5.5 campaign.

The 175 ground challenges ran first using the ground code from [5.8](https://github.com/hyvvs/RaptorBench/commit/d9674f6a53d1fc362f1e940c831c0c6bd1a14353). The ground source files checked are identical in 5.9. The 725 flight attempts used the frozen 5.9 controller. The commands below use the 5.9 checkout for both. If using separate frozen snapshots, run each script from its corresponding checkout and pass those paths separately to the collector.

```bash
mkdir "$OUT"
SOURCE="$PWD"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact \
    --groups sensor power link --instance 7 --jobs 12
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact \
    --groups mixed airframe extended --instance 11 --jobs 12
python3 sitl/campaign.py "$OUT/regression" --build "$BUILD" \
    --repeat 3 --sim-speed 4 --instance 31 --jobs 9
python3 sitl/speed_audit.py "$OUT/regression" > "$OUT/speed.json"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact \
    --groups weather surface camera --instance 31 --jobs 10
```

Run sequentially or overlap only processes with disjoint PX4 instance ranges. In this study the long expansion batch ran alongside other flights. Wait for the ground cases before starting it. Finish the regression runs before reusing instance 31 for weather, surface and camera. Each simulator starts a fresh process. Worker scheduling and simulated sensor noise can change outcomes even for the same case ID.

A nonzero exit can mean a completed batch with failed cases. Check the records and retain failures. A missing record, a partially written trial or an absent speed audit needs investigation. A later repeat goes in a separate directory and cannot replace a failed case. The expansion runner's `--compact` option saves per-case audits, measurements and hashes before removing the large raw streams. Omit it to preserve raw logs when ample disk space is available. Keep the regression logs and flight traces through speed review and collection.

## Collect and compare

Use `--partial` only for progress. It reads completed expansion records and adds the 45 regression cases once the report and speed audit are available. It cannot export a partial archive.

```bash
python3 sitl/campaign59.py --root "$OUT" --partial
python3 sitl/campaign59.py --root "$OUT" --source "$SOURCE" --ground-source "$SOURCE" \
    --export "$OUT/records59" --check-source
python3 sitl/campaign59.py --archive "$OUT/records59" --check-source
```

The collector checks the scheduled cases, speed audit, scenario identity, retained logs and matching report data. It requires unique ULog hashes and rejects reuse from the 5.5 and focused 5.8 comparisons. A failure without a log remains a failure and appears under `missing_logs`. Collection requires all 900 attempts and writes a new directory. No image inference runs are counted.

## Read the results

- **Outcome.** The 45 regression cases repeat five winds and three scenarios three times. As in 5.5, these require a passing mission, first contact within 10 m and the independent calibrated airspeed audit. The 680 expansion flights additionally require a stop within 10 m and complete physics evidence. The summary lists regression stops beyond 10 m. A confirmed landing can still fail an audit. Ground cases require the planned veto and no takeoff.
- **Distance.** The 55 m goal and 12 m exclusion distance are simulator settings. Compare only common passes with a recorded range error. Each flight contributes one mean absolute error against simulated position truth. A negative `paired_delta_m` means less error in 5.9. Search-only returns, ground checks and failed pairs have no delta. The 5.5 reference covers the full replacement campaign. The 5.8 comparison covers its 50 matching expansion cases only. Changes since 5.5 include logging and audit fixes as well as controller changes.
- **Time and recovery.** Only expansion flights have paired time measurements. `supported_pct` pools following seconds whose consecutive measurements, including uncertainty, are wholly inside 50–60 m. Brief intervals count. `shortfall_s` counts sustained airspeed shortfalls beyond the upper range band. `delays_s` measures each scripted interruption from the first request with an ambiguous sighting to resumed following on passing flights. Report unresolved flights separately to avoid mistaking shorter successful recoveries for higher completion.
- **Winds and obstacles.** `regression_by_wind` holds the five repeated profiles. `by_wind_kind` also includes the other groups and the seven seeded weather types. Seeded types start with `field_` to keep the simulated weather fields separate from the five named profiles. The CSV keeps the original wind labels. Use the weather and mixed groups for seeded tests. The PX4 obstacle fixture uses a stationary post, selected vertical exercises and blocked-route searches. Moving crossings require separate tests. The generic airplane, analytic camera measurements and simulated clearances cannot establish physical performance.
