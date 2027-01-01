# Partial and intermittent Livox returns

The survey software now treats a short opening in a line of measured returns more cautiously. It can also retain a possible moving obstruction through one missed echo. Both checks can only **remove** apparent clearance. Neither adds a point, fills an unknown sector or grants a flight command.

## What changed

**A gap in a possible span.** The [horizon calculation](../app/horizon_scan.py) looks for two neighboring sectors on each side of an opening that support a common line in three dimensions. If the middle contains only deeper returns or missing data, it clips previously supported ranges to an earlier measured station. It records the affected sector numbers in `span_veto`. Raw hits, nearest returns, motion observations and persistent map points remain the measured ones. The vertical check repeats the calculation on each screened altitude interval.

The check uses up to 72 nearest measurements, a chord of 0.5–12 m and up to five intervening 5° sectors. The flanking baselines must measure 0.25–4.5 m, with at most 0.08 m plus the existing uncertainty allowance in line residual, capped at 0.25 m. It looks for a depth change over 1 m. These are experimental geometric thresholds. They do not model cable sag, transparent materials or the surface hidden behind an object. A wire with no returns at all cannot provide the required witnesses.

**A single missed moving contact.** The [motion screen](../app/avoidance_motion.py) retains the last three actual points of a disappearing track for one additional sweep. If a new echo appears within 250 ms of the last real measurement, it must be geometrically compatible, uniquely matched in both directions and unclaimed by an uninterrupted track. The original displacement, time and consistency checks still require four real observations. An additional time-limited veto does not alter the regular tracker. An ambiguous reappearance, a second missed echo or a broken stream cannot supply the fourth observation.

## Reproduce the comparison

Run from the repository root with the usual Python test dependencies installed.

```bash
python3 sitl/lidar56.py
python3 sitl/lidar56.py --rows > paired-scenes.json
python3 -m unittest discover -s app -p test_livox56.py
python3 -m unittest discover -s sitl -p test_lidar56.py
```

[Summary](lidar56.json) · [Generator and checks](lidar56.py) · [Original 240 scenarios](LIDAR55.md)

The 312 pairs use synthetic Driver 2 messages and the application decoder. Each pair uses identical inputs with one additional veto disabled in the offline control. No model, hardware, ROS network or PX4 instance participates. The 192 static examples rotate the bearing and vary wire depth from 14 to 21 m, signal quality and measurement noise. A 40 m reflective background supplies other rays. The metric counts cases where the supported **centre range stops before the test depth**. It is not a detection rate.

| Static scene | Prior limit | Revised limit |
| --- | ---: | ---: |
| 5 cm wire, central returns lost | 0 / 24 | 24 / 24 |
| Same wire, remaining returns tagged | 0 / 24 | 24 / 24 |
| Wire with direct returns | 24 / 24 | 24 / 24 |
| Wire entirely between beams | 0 / 24 | 0 / 24 |
| Clear background | 0 / 24 | 0 / 24 |
| One edge or staggered edges | 0 / 48 | 0 / 48 |
| Genuine opening between aligned rails | 0 / 24 | 24 / 24 false vetoes |

Two pairs of examples deliberately have identical sensor data. A wire between the beams and a clear background look alike. Both retain apparent background support here. This differs from the original 5.5 wire-gap case, which had no backdrop and provided zero forward support. A wire with missing middle returns and two separate rails with a true opening also look alike. The revised check limits both. It trades a possible missed obstruction for a false veto in that control. A veto can leave fewer routes available.

The 120 moving examples use a fixed sensor, a stationary distractor and five fresh sweeps after startup. They count cases where a projected exclusion covers a potential crossing at the centreline. The software changed from 0/24 to 24/24 on the intermittent crossing, retained all 24 continuous crossings, and generated no centreline veto on 72 stationary, disappeared or ambiguous controls. The original 240 replays also retained their prior outcomes, including the 24 deliberate misses.

These fixtures exercise specific edge cases. They cannot establish field performance, actual wire visibility or the aircraft's ability to complete a turn. Calibrated recordings and trials on the mounted scanner remain necessary.
