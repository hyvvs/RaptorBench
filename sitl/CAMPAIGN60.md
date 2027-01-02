# Reproduce the 6.0 PX4 campaign

[All cases](records60/results60.csv) · [Summary and evidence hashes](records60/summary.json) · [Original matrix](CAMPAIGN55.md#test-matrix) · [5.9 comparison](RESULTS59.md) · [Collector](campaign60.py)

## What counts

All 900 case IDs have one scored attempt each. The 725 flight attempts include 45 standard flights and 680 expanded flights. The other 175 cases challenge the launch checks while on the ground. The [5.9 collector](campaign59.py) still owns case matching, flight checks and grading. Repeats and moving crossings are separate from this matrix.

| Group | Cases | Required outcome |
| --- | ---: | --- |
| Standard flights | 45 | Pass the mission and airspeed audits and touch down within 10 m of the fixed mark. Report stops beyond 10 m separately. |
| Weather, surfaces, camera geometry, aircraft variation, extended and combined surveys | 680 | Also stop within 10 m of the mark and have complete physics evidence. |
| Sensor, power and link faults | 175 | Verify the expected fault response without a takeoff. |

The standard flights repeat five wind profiles and three scenarios three times. Fifteen test Return when the survey has no local route and no bird in view. The others include tracking interruptions and a stationary post. Selected cases also require verified vertical manoeuvres. A completed mission in this matrix does not establish clearance of a moving crossing.

These tests use the same PX4 v1.17.0 generic SIH airplane executable as the 5.9 study. The scanner, weather, obstacles, bird and camera measurements are synthetic. The test goal remains 55 m, with a 12 m lower guard. The fixed horizontal post margin remains 4 m. The [commanded LAND aim](LANDING60.md) moves 1.4 m earlier along this simulated approach. Both contact and stop are measured against the original survey mark. [Telemetry changes](TELEMETRY60.md) retain failed checks for unresolved conflicts.

## Check the archived run

Use the [simulator Python environment](TEST_PLAN.md) from the repository root. The following commands start no flights.

```bash
python3 sitl/campaign60.py --check-source
python3 -m unittest discover -s sitl -p 'test_campaign60.py'
```

The archive contains four batches of 225 rows. Each file names the columns once. The verifier regenerates the JSON batches, CSV, aggregate measurements, hashes and references. The extra source check compares the listed flight and ground modules against the current checkout. When inspecting a later checkout, omit that option to verify the historical evidence alone.

## Run the full matrix again

Use the [pinned PX4 build](../px4/README.md#build-the-landing-comparison) and [SIH installation](CAMPAIGN55.md#reproduction-on-linux). Set `BUILD` to the absolute path of the build directory containing `bin/px4` and `OUT` to an unused absolute directory. Use one fixed source snapshot for the duration. Run the following sequentially. Batches can overlap only with disjoint PX4 instance numbers and case IDs.

```bash
mkdir "$OUT"
SOURCE="$PWD"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups sensor power link --instance 7 --jobs 12
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups airframe extended mixed --instance 7 --jobs 12
python3 sitl/campaign.py "$OUT/regression" --build "$BUILD" \
    --repeat 3 --sim-speed 4 --instance 31 --jobs 10
python3 sitl/speed_audit.py "$OUT/regression" > "$OUT/speed.json"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups weather surface camera --instance 31 --jobs 10
```

A batch can exit with a nonzero status after completing all its cases when some failed. Check the records. Do not replace a failure with a subsequent repeat. Keep the 45 standard flight logs and command streams through the speed review and collection. The compact expansion option removes the large raw streams on passing trials after scoring. It preserves case metadata, measurements and hashes. The additional option retains raw failures locally. Omit both options to keep all raw data when disk capacity permits. A digest alone cannot reconstruct a trajectory.

## Collect the run

For a progress check, the collector includes completed expansion records and adds the 45 standard cases once the report and speed audit exist. An incomplete report cannot be exported.

```bash
python3 sitl/campaign60.py --root "$OUT" --partial
python3 sitl/campaign60.py --root "$OUT" --source "$SOURCE" --ground-source "$SOURCE" \
    --export "$OUT/records60" --check-source
python3 sitl/campaign60.py --archive "$OUT/records60" --check-source
```

If ground and flight tests used separate snapshots, supply those actual paths to the collector. The export directory must be new. The collector checks the original PX4 executable digest, original case IDs, seeds, scenario settings, speed records and the pre-upload mission plan. It compares available logs and audit data, verifies the command and fixed mark reported in the landing evidence, and checks recorded signed endpoint vectors against their radial distances. A failed trial with no ULog remains a failure and appears under `missing_logs`. Reusing a log across attempts or from any of the 985 archived 5.9 attempts is rejected.

## Interpreting the comparison

- **Previous failures.** `prior_failures` lists the 19 former failures, their previous reasons and each new outcome when available. `vs59.gained` lists former failures now passing. `vs59.lost` lists former passes now failing. The difference between successful case counts can hide changes in both directions. All 19 passed separate unchanged baseline repeats before the fixes. A pass here alone cannot establish that the issue was fixed.
- **Wind.** `regression_by_wind` covers the five standard profiles. `by_wind_kind` includes all flight attempts. The seven seeded wind fields have a `field_` prefix to distinguish them from the repeated profiles. For example, `gust` and `field_gust` represent different tests.
- **Distance.** The paired comparison includes only tracking cases that passed both versions. Each flight contributes one mean absolute deviation from 55 m using simulator position truth. Negative `paired_delta_m` in the CSV means less error in 6.0. Only expansion flights have paired interval data. `supported_pct` pools following seconds in which both endpoints, including range uncertainty, fit the 50–60 m band. This includes brief intervals.
- **Recovery.** `recovery` counts interruptions on passing tracking flights. The matching before and after comparisons use only shared passes. Delays run from the first request with visual ambiguity to resumed following. The 95th percentile uses nearest rank. Failed attempts stay in the outcome totals.
- **Landing.** `vs59.landings` compares contact, stopping error, slide and downward speed at 10 cm above the simulated plane for shared flight passes. These comparisons exclude ground tests and all failed attempts. The case table retains available landing evidence even when a different check failed.
