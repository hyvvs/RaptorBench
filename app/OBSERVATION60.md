# Reviewing usable observations

In **Analysis → Flight review**, choose a saved flight log, enter the distance tolerance and choose the shortest continuous observation you want to count. The default length is five seconds. Enter zero to keep every positive-length interval. These choices only affect the offline report.

The **Observation clips for review** table provides start and end times, duration, whether each interval qualifies and why it ended. The times are relative to the first active guidance request. Match the first request with the corresponding point in the recording before seeking to a clip. The report does not trim video or identify individuals.

## How to interpret the time

The active survey runs from the first to the last active request, including searching, diversions, lost contact and timing gaps. It excludes launch, priming, return and landing. A flight with a long unsuccessful search can have a low qualifying share even if later following was excellent.

An interval counts only when the guidance state is FOLLOW, the view is usable, and the reported distance and uncertainty fit entirely inside the review band. For a 55 m goal with 5 m tolerance, 59 ± 1 m qualifies while 59 ± 2 m does not. A single reading contributes no time. Each qualifying interval contributes its full duration once it reaches the selected minimum.

The report separates intervals at the following boundaries.

- A weak or interrupted view, a diversion or any other departure from following.
- A missing distance or uncertainty, a measurement outside the band, or uncertainty extending beyond the band.
- A gap of at least 250 ms between requests or camera captures, a missing or repeated request or sweep number, a repeated or reversed camera frame or an intervening rejected request. The camera may produce several frames between guidance requests.
- Any change to a recorded tracking key, encounter or generation, including a key appearing or disappearing. A change prompts review. It does not establish that a different bird entered the frame.

Older logs can lack some counters. The report checks only the available evidence and flags missing tracking keys. An unchanged tracking key does not establish that the same bird stayed in view. Review the footage before assigning an individual or labelling behaviour. The aggregate observation-time counters preserve the earlier definition. The clip table applies the extra continuity and duration checks.

## Aircraft response and timing

Newer logs provide up to four additional measurements. The report omits missing readings.

| Log field | What the overview shows |
| --- | --- |
| `feedback.speed_response_s` | Longest window of observations used to evaluate a persistent airspeed lag |
| `feedback.response_weight` | Highest weight the controller gave its response correction, from 0 to 1 |
| `feedback.measured_acceleration_mps2` | Lowest and highest observed rates of change of airspeed |
| `health.watchdog.margin_ms` | Smallest reported time remaining to a monitored deadline |

These values can help explain an interrupted period. They cannot establish actual motor thrust or a biological response. The HTML contains relative times and numeric summaries. It excludes tracking identifiers, site coordinates, original filenames, user-entered notes and raw fault text.

## Reproduce a report

Run from the application directory. Choose an unused output filename. Include `--synthetic` for simulator logs.

```bash
python3 guidance_review.py sortie.jsonl review.html --synthetic --tolerance 5 --minimum-seconds 5
python3 -m unittest test_observation60 test_observation55 test_guidance_review
```

As a check, review of the 35 passing [5.6 B attempts](../sitl/RESULTS56.md) with those settings yielded 46 qualifying periods totalling 822.815 of 2,306.37 active survey seconds. Thirteen passing flights had no qualifying period. This measures time supported by synthetic observations. It is not a detection rate or a claim that the footage would be biologically useful. Repeating the check requires the full B command traces.

```python
import hashlib
import json
from pathlib import Path
import guidance_review
import observation60

root = Path('/path/to/follow56b')
archive = json.loads(Path('../sitl/comparison56.json').read_text())
results = []
for row in archive['trials']['follow56b']:
    if row['outcome'] != 'PASS':
        continue
    path = root / f"case-{row['id']:03d}" / 'trial' / 'sortie.jsonl'
    if hashlib.sha256(path.read_bytes()).hexdigest() != row['sortie.jsonl_sha256']:
        raise ValueError('Trace mismatch')
    rows, goal = guidance_review.read(path)
    results.append(observation60.segments(rows, goal, tolerance=5., minimum_s=5.))
print(len(results), sum(r['count'] for r in results))
print(round(sum(r['qualified_s'] for r in results), 3), round(sum(r['span_s'] for r in results), 3))
print(sum(r['count'] == 0 for r in results))
```
