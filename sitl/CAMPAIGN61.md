# Verify or reproduce the 6.1 PX4 study

[900 scheduled cases](records61/results61.csv) · [Scheduled summary](records61/summary.json) · [30 direct crossings](crossings61.json) · [Recorded positions](paths61.json) · [6.0 reference](RESULTS60.md)

The [scheduled campaign](campaign61.py) and [direct crossings](trials61.py) have separate scores. The campaign includes 725 flight attempts and 175 ground tests. The direct crossings add three repetitions of ten flight scenarios. The simulator uses a generic fixed-wing aircraft with synthetic camera and scanner measurements.

## Check the archive

Run these commands from the repository root in the [simulator Python environment](TEST_PLAN.md). They read the published files without starting PX4.

```bash
python3 sitl/campaign61.py --check-source
python3 sitl/trials61.py --check-source
python3 sitl/trials61.py --paths --check-source
python3 sitl/trials61.py --joint --check-source
python3 sitl/arrival61.py
python3 sitl/failures61.py
python3 sitl/development61.py --joint
python3 sitl/brief61.py --check
node sitl/test_replay60.js sitl/Flight_study61.html
python3 -m unittest discover -s sitl -p 'test_campaign61.py'
python3 -m unittest discover -s sitl -p 'test_report61.py'
```

The campaign verifier rebuilds the summary, the CSV and four batches of 225 case records. The crossing verifier rechecks the schedule, grading and logged event evidence. The position check recomputes closest approach on the recorded segments. It never extends a recording beyond its last measured point. The joint check compares the flight module hashes and rejects shared log IDs. A scheduled failure without a log stays in the denominator and appears in `missing_campaign_logs`.

The verifiers reject reuse of any of the 1,029 logged 6.0 attempts, including development flights and crossing repeats. The optional `--check-source` also compares the listed modules with this checkout. Omit it when examining historical data from a later code version. The compact records preserve the audit outputs and hashes. Repeating the raw log analysis requires the original PX4 recordings.

The [arrival check](arrival61.py) summarizes complete and partial speed windows independently of the grades. The [development audit](development61.py) checks for overlap with the experimental trials. The [offline report](Flight_study61.html) uses the recorded points and does not need a connection to PX4. The Node test exercises the same viewer used for 6.0.

The [failure review](failures61.py) checks the published list against the failures and corresponding PX4 log identifiers. With the original retained logs, run `python3 sitl/failures61.py --root "$OUT" | cmp - sitl/failures61.json` to regenerate the diagnostic values. This review targets the observed 6.1 failures and assumes all 45 standard flights passed.

## Read the comparisons

- **Previously failed cases.** The ten failures in 6.0 have their prior reasons and current outcomes under `prior_failures`. In `vs60`, `gained` lists former failures now passing and `lost` lists former passes now failing. The same comparison is available by group and wind. Individual outcomes can vary between identical schedules.
- **Flight measures.** Both versions must pass for a case to enter a matched comparison. Distance error measures the mean absolute deviation from 55 m during following. In-band time requires the whole uncertainty interval inside 50–60 m and is available for expansion flights only. Recovery time measures the interval from visual ambiguity to resumed following. Contact and final stop use the [unchanged reference mark](LANDING60.md).
- **Crossings.** Each `cross1`, `cross2` and `cross3` batch contains both crossing directions in five wind profiles. The [fixture](crossing59.py) introduces a point 43 m ahead moving across the initial ground track at 4 m/s. Verification requires a passing mission, matching echo, motion veto, matching PX4 avoidance course before closest approach, clearance above 4 m and resumed following. The scanner uncertainty remains 1 m.
- **Tailwind.** See `summary.by_wind.tail` for the six attempts in each version. The sign of `by_side` describes point motion relative to the incoming course. Negative means right to left. The crossing `vs60` lists changes by repetition and case, such as `cross2/1008`. These identify the same scheduled slot in two different flights.

## Run a new study

Use the [pinned PX4 build](../px4/README.md#build-the-landing-comparison) and [Linux setup](CAMPAIGN55.md#reproduction-on-linux). Set `BUILD` to the absolute directory containing `bin/px4` and `OUT` to a new absolute directory. Use one fixed source checkout throughout. The following commands reproduce the schedule in separate batches.

```bash
mkdir "$OUT"
SOURCE="$PWD"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups sensor power link --instance 7 --jobs 9
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups airframe extended mixed --instance 18 --jobs 10
python3 sitl/campaign.py "$OUT/regression" --build "$BUILD" \
    --repeat 3 --sim-speed 4 --instance 31 --jobs 9
python3 sitl/speed_audit.py "$OUT/regression" > "$OUT/speed.json"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups weather surface camera --instance 31 --jobs 9
for i in 1 2 3
do
    python3 sitl/crossing59.py "$OUT/cross$i" --build "$BUILD" --instance 61 --jobs 3
done
```

Some batches exit nonzero when individual checks fail. Check the records and retain every outcome. The compact setting removes large raw streams on passing expansion trials after grading. Keep the 45 standard and 30 crossing logs through collection. For a progress check use `python3 sitl/campaign61.py --root "$OUT" --partial`. Partial data cannot be exported.

## Restart in the published run

A workspace restart stopped 20 processes before they had written a grade. [Five](interrupted61.json) had recorded landing and disarm. We applied the original `flight55.assess` to their saved logs and kept those outcomes. Fourteen campaign slots and one crossing were incomplete, including one startup without a ULog. We kept partial files separately, used `--resume` for the campaign batches and flew only 1010 again in the third crossing batch. The restart changed process scheduling. The PX4 binary, flight modules, scenario definitions and grading stayed fixed. All completed outcomes, including failures, are in the scored studies.

## Collect and check the new results

The export below uses a new directory so the historical results stay intact. The optional `--ground-source` specifies the actual ground-test checkout if it differed. A crossing collection without `--source` uses the sibling directory `trial61`.

```bash
python3 sitl/campaign61.py --root "$OUT" --source "$SOURCE" --ground-source "$SOURCE" \
    --export "$OUT/records61" --check-source
python3 sitl/trials61.py --root "$OUT" --source "$SOURCE" --check-source > "$OUT/crossings61.json"
python3 sitl/trials61.py --archive "$OUT/crossings61.json" --paths --root "$OUT" \
    --check-source > "$OUT/paths61.json"
python3 sitl/trials61.py --archive "$OUT/crossings61.json" --tracks "$OUT/paths61.json" \
    --paths --check-source
python3 sitl/trials61.py --archive "$OUT/crossings61.json" --records "$OUT/records61" \
    --joint --check-source
python3 sitl/arrival61.py --archive "$OUT/crossings61.json" --root "$OUT" > "$OUT/arrival61.json"
python3 sitl/arrival61.py --archive "$OUT/crossings61.json" --travel "$OUT/arrival61.json"
```
