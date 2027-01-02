# Verify or reproduce the 6.2 PX4 study

[900 scheduled cases](records62/results62.csv) · [Scheduled summary](records62/summary.json) · [30 direct crossings](crossings62.json) · [Recorded positions](paths62.json) · [Crossing report](CROSSING62.md) · [Flight replay](Flight_study62.html) · [6.1 reference](RESULTS61.md)

The [scheduled campaign](campaign62.py) contains 725 flight attempts and 175 ground challenges. The [direct crossings](trials62.py) add 30 separate flights. The generic fixed-wing PX4 simulator receives synthetic scanner and camera observations.

## Check the archive

Run the following from the repository root in the [simulator Python environment](TEST_PLAN.md). No command in this section starts PX4.

```bash
python3 sitl/campaign62.py --check-source
python3 sitl/trials62.py --check-source
python3 sitl/trials62.py --paths --check-source
python3 sitl/trials62.py --joint --check-source
python3 sitl/arrival62.py
python3 sitl/recovery62.py
python3 sitl/development62.py --joint
python3 sitl/followup62.py --joint
python3 sitl/rollout62.py --joint
python3 sitl/ambiguity62.py --joint
python3 sitl/failures62.py
python3 sitl/brief62.py --check
node sitl/test_replay60.js sitl/Flight_study62.html
python3 -m unittest discover -s sitl -p 'test_*62.py'
```

The campaign check regenerates four batches of 225 records, the paired CSV and the summary. It checks case identity, PX4 build, original grades, signed landing coordinates, limits and evidence identifiers. The crossing check verifies the unchanged schedule, fixture, uncertainty and event evidence. The position check recomputes closest approach on the recorded segments and stops at the last measured point. The joint check requires matching flight modules and disjoint log identifiers across the two studies. A campaign failure without a log stays in the denominator and appears in `missing_campaign_logs`.

Both verifiers reject reuse of 1,198 log identifiers from 6.1. These cover 900 campaign cases, 30 crossings, 254 development trials and 14 [partial recordings](interrupted61.json). Source checks compare the listed modules against this checkout, including the clock and launch code for both ground and flight runs. Omit `--check-source` only when inspecting historical records with later source files. The published measurements and hashes allow the summary to be rebuilt. Repeating the raw log analysis requires the original PX4 recordings.

The [headwind replay](recovery62.py) reconstructs the interruption using the compact observations in [recovery62.json](recovery62.json). The [travel check](arrival62.py) compares PX4 speed with the original 0.35 s response model, and counts any shorter response used for continuing an established turn. The [development check](development62.py) separates 12 focused campaign runs and 26 exploratory crossings from the scored sets. The [failure review](failures62.py) matches each diagnostic to its original failed row and PX4 log identifier.

## Read the comparison

- **Previously failed cases.** The 6.1 campaign passed 888 of 900. The `prior_failures` section pairs the 12 previous failures with their new outcomes. In `vs61`, `gained` identifies previous failures now passing and `lost` lists previous passes now failing. The CSV column `prior_61` gives the earlier outcome even for a missing paired measurement.
- **Tracking and recovery.** Both flights must pass to enter a matched comparison. Error is the mean absolute deviation from 55 m while following. In-band time requires the entire uncertainty interval inside 50–60 m and is available for expansion flights only. Recovery time measures the interval from visual ambiguity to resumed following. Contact and final stop use the [unchanged reference mark](LANDING60.md).
- **Direct crossings.** Each batch contains both crossing directions in five wind profiles. The [fixture](crossing59.py) introduces a point 43 m ahead, moving across the initial ground track at 4 m/s. Verification requires a passing mission, matching echo, motion veto, matching PX4 avoidance course before closest approach, clearance above 4 m and resumed following. Nominal scanner uncertainty remains 1 m.
- **Headwinds and tailwinds.** In 6.1 the two failures were `cross1/1004` in a headwind and `cross2/1008` in a tailwind. Both points crossed from left to right. In `summary.by_wind`, each of `head` and `tail` includes six attempts per version. In `summary.by_side`, negative means right to left. The crossing `vs61` compares the same scheduled slot in two independent flights. Entry pose, speed and timing can vary on repeated attempts.

## Reproduce the 6.2 run

Use the [pinned PX4 build](../px4/README.md#build-the-landing-comparison) and [Linux setup](CAMPAIGN55.md#reproduction-on-linux). Install the `zstd` command for log compression. Set `BUILD` to the absolute directory containing `bin/px4` and `OUT` to a new absolute directory. Use one fixed source checkout throughout.

All scored studies used [simulator CPU affinity](TELEMETRY62.md). The ground and direct crossing workers started together. Each group uses its own PX4 instance range. A completed batch can exit nonzero when individual checks fail. Inspect the records and retain every outcome. The commands below assume an interactive Bash session that continues after a failed grade. Stop on infrastructure errors or missing records.

```bash
export RAPTOR_SIM_AFFINITY=1
mkdir "$OUT"
SOURCE="$PWD"

python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups sensor power link --instance 9 --jobs 9 > "$OUT/ground.log" 2>&1 &
ground=$!
(
    for i in 1 2 3
    do
        python3 sitl/crossing59.py "$OUT/cross$i" --build "$BUILD" \
            --instance 54 --jobs 5 > "$OUT/cross$i.log" 2>&1
    done
) &
direct=$!
wait "$ground"
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups airframe extended mixed --instance 36 --jobs 9 > "$OUT/long.log" 2>&1 &
long=$!
wait "$direct"
```

### Verify the three direct crossing batches before compression

Keep the original logs and command streams through all raw crossing and position checks. The crossing collector without `--source` uses the sibling directory `trial62`.

```bash
python3 sitl/trials62.py --root "$OUT" --source "$SOURCE" --check-source > "$OUT/crossings62.json"
python3 sitl/trials62.py --archive "$OUT/crossings62.json" --check-source
python3 sitl/trials62.py --archive "$OUT/crossings62.json" --paths --root "$OUT" \
    --check-source > "$OUT/paths62.json"
python3 sitl/trials62.py --archive "$OUT/crossings62.json" --tracks "$OUT/paths62.json" \
    --paths --check-source
python3 sitl/arrival62.py --archive "$OUT/crossings62.json" --root "$OUT" > "$OUT/arrival62.json"
python3 sitl/arrival62.py --archive "$OUT/crossings62.json" --travel "$OUT/arrival62.json"
```

The run compressed the direct logs offline after the audits. Complete any additional raw-log analysis first. For the same disk-saving step, the following loop retains the uncompressed copy if either compression or byte comparison fails. Decompress those streams before repeating a raw crossing audit.

```bash
set -o pipefail
find "$OUT"/cross{1,2,3} -type f \
    \( -name '*.ulg' -o -name sortie.jsonl -o -name views.json -o -name trace.json \) \
    -size +100k -print0 | while IFS= read -r -d '' file
do
    zstd -q -4 -- "$file" || exit 1
    zstd -qdc -- "$file.zst" | cmp - "$file" || exit 1
    rm -- "$file" || exit 1
done
```

### Finish the 900-case campaign

Start the 300 weather, surface and camera cases after the direct crossing analysis and compression. The compact option removes large streams on passing expansion trials after grading. The 45 standard flights reuse instances 18–26 only after the 300 cases finish. If disk space is tight, wait for the 380 airframe, extended and mixed cases to finish before starting the standard flights.

```bash
python3 sitl/sweep55.py "$OUT/expanded" --build "$BUILD" --compact --keep-failures \
    --groups weather surface camera --instance 18 --jobs 9 > "$OUT/short.log" 2>&1
python3 sitl/regression62.py "$OUT" --build "$BUILD" --instance 18 > "$OUT/reg.log" 2>&1
wait "$long"
```

The [batch helper](regression62.py) uses the original 45-case manifest in five groups of nine. Each batch runs the original mission, landing and speed checks. It compresses the ULogs using Zstandard level 4 and verifies the SHA-256 digest of the decompressed bytes before removing the raw copy. It retains unrounded landing vectors for the final aggregate. Speed rows receive their original 1–45 case numbers. The helper publishes `regression/report.json` and `speed.json` only after all five batches have been checked.

Use `--resume` on the same helper command to continue from completed batches. It checks the campaign and controller fingerprints and refuses to replace an unfinished launch. For an overall progress check use `python3 sitl/campaign62.py --root "$OUT" --partial`. Partial data cannot be exported.

### Collect and check the new results

The 900-case collector reads the compressed logs directly. It runs the original digest checks on decompressed bytes. The export uses a new directory so historical results stay intact. The optional `--ground-source` specifies the ground-test checkout if it differed.

```bash
python3 sitl/campaign62.py --root "$OUT" --source "$SOURCE" --ground-source "$SOURCE" \
    --export "$OUT/records62" --check-source
python3 sitl/trials62.py --archive "$OUT/crossings62.json" --records "$OUT/records62" \
    --joint --check-source
python3 sitl/failures62.py --root "$OUT" --records "$OUT/records62" > "$OUT/failures62.json"
python3 sitl/failures62.py --archive "$OUT/failures62.json" --records "$OUT/records62"
```

The published case-specific replay uses the three original headwind recordings. With those files in `OUT`, reproduce the extract using `python3 sitl/recovery62.py --root "$OUT" | cmp - sitl/recovery62.json`. This comparison requires the matching log hashes. A new PX4 flight generally has a different hash and may have a different outcome.
