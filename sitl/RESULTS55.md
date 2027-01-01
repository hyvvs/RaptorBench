# Raptor Bench 5.5 · Results of 900 PX4 simulations

**834 of 900 cases passed.** Of 725 flight attempts, 709 reached a confirmed landing and disarm and 662 met every flight criterion. Of 175 ground challenges, 172 produced the expected verified response. The flight pass rate was **91.3%**. The ground tests checked launch refusal or withheld release, so counting all 900 as successful or attempted flights would misrepresent the result.

**The main limitation for bird study is detection.** In an independent replay of rendered views from the simulated flight paths, YOLO found 421 of 6,423 bird references. The aircraft flew using synthetic position observations. These missions cannot establish that an image-driven aircraft would keep a real bird in view.

[Download the offline explorer](https://raw.githubusercontent.com/hyvvs/RaptorBench/feature/integrated-survey/sitl/Flight_study55.html) · [Results by case](results55.csv) · [Measurements and failure IDs](evidence55.json) · [Reproduction and checks](CAMPAIGN55.md)

Save the HTML file and open it locally. Try case **900** to see a successful flight with poor separation control. Use **Landed but failed** to inspect flights that touched down successfully but failed another check.

![Pass and failure map of all 900 cases](overview55.svg)

## What flew

Each case started a separate local process running patched PX4 v1.17.0, using the generic SIH fixed-wing airplane 10041. A simulator bridge supplied the commands. The test included the companion planner, sensor timing, simulated hand launch, survey, recovery, approach and belly landing when the flight reached those phases. The 662 passing flights account for **43.11 simulated hours** from start to disarm.

| Test | Passed | Landed and disarmed | Mean absolute distance error on passing tracking flights |
| --- | ---: | ---: | ---: |
| Original regression | 45 / 45 | 45 | 3.17 m |
| Weather and turbulence | 92 / 100 | 99 | 5.01 m |
| Landing surfaces | 94 / 100 | 99 | 1.36 m |
| Camera geometry and delay | 94 / 100 | 99 | 2.12 m |
| Sensor interruptions on ground | 72 / 75 | — | — |
| Battery and electrical checks on ground | 50 / 50 | — | — |
| Communication interruptions on ground | 50 / 50 | — | — |
| Aircraft parameter variations | 92 / 100 | 100 | 2.34 m |
| Extended surveys | 26 / 30 | 30 | 3.53 m |
| Combined conditions | 219 / 250 | 237 | 5.31 m |

The 15 blocked-route regression cases test search and Return without a bird. The other 647 passing flights provide tracking measurements. Each contributes one flight-level mean absolute error, independent of flight length. The 30 extended surveys requested 180 seconds each. Weather and surface simulations used simplified wind and contact forces. Detailed slope, structural contact and V-tail power estimates were calculated separately.

## Tracking and speed

The simulator asked for 55 m of separation. Its 12 m lower guard and this report's ±5 m review band are test settings. The review tolerance is editable and independent of the requested distance.

- **Actual separation** averaged 3.64 m absolute error across the 647 passing tracking flights. The worst flight averaged 24.23 m error. The smallest sampled separation in a passing flight was 29.70 m in case 648. The sampled minimum cannot establish separation between captures.
- **Measurement and control can disagree.** In case 900, measurement error averaged 0.53 m but actual separation error averaged 15.92 m. Just 0.305 of 54.01 follow seconds had a reported uncertainty interval fully inside the study band.
- **Recovery** was verified after 978 programmed interruptions across passing flights. Those observations came from a simulation. This count cannot establish individual identity after a real bird leaves the frame.
- **Airspeed** stayed between 9.312 and 14.616 m/s across 330,712 logged survey readings on passing flights. The largest airspeed sample gap was 290 ms, while the largest interval between active guidance requests was 120 ms. These are separate clocks.
- **Wind** affected tracking even when airspeed checks passed. In the regression set, mean distance error was 0.94 m in calm air, 3.45 m in headwind and 5.04 m in crosswind. Among passing weather trials, the shear group averaged 8.59 m. The seeded groups vary in more than one condition.

![Survey time supported by reported range and uncertainty](coverage55.svg)

Of **25,400.2 recorded follow seconds** in 617 passing expansion flights, 18,025.2 s were inside the band by the reported distance alone. Requiring the uncertainty interval to fit at both ends of each interval shorter than 250 ms reduced this to **16,433.1 s, or 64.7%**. Under combined conditions the fraction was 51.3%. Six passing surveys had zero supported time. The strict measure uses the companion's reported uncertainty. It does not substitute for independent ground truth.

For 5,016.8 s, reported distance exceeded 60 m while airspeed lagged the request by at least 2 m/s in sustained episodes lasting at least two seconds. This diagnostic can identify cases for further study. It cannot determine whether propulsion, wind or guidance caused the shortfall.

## Where the 66 failures occurred

| Outcome | Cases | What the evidence shows |
| --- | ---: | --- |
| Flight ended without a confirmed landing and disarm | 16 | Twelve lacked a verified local route and automatic Return. In nine of those a bird observation was unresolved and three lacked clearance evidence. One further case lost separation confidence, one exceeded the screened altitude band and two stopped during airborne timing review. |
| Landed, but energy or landing replay could not be verified | 43 | Forty-two had a repeated timestamp in a relevant signal. One lacked the required vehicle status while armed. These remain failures. |
| Landed, but the exercise was incomplete | 4 | Cases 622 and 813 lacked required diversion or obstacle evidence. Cases 643 and 774 lacked a completed search, acquisition and follow sequence after diversion. |
| Ground challenge failed its verification | 3 | Cases 381 and 388 repeated a status timestamp. Case 385 recorded a failsafe during GPS dropout. All three eventually disarmed with no recorded takeoff. |

The 16 incomplete flight logs all recorded takeoff and ended with PX4 still armed. Their final landing outcomes are unknown.

The [timestamp audit](timestamps55.json) matched all 66 retained failure logs to their original digests. Across the inspected signals it found 48 repeated timestamps. Forty-four pairs had identical parsed values. Four pairs conflicted across cases 168, 584 and 705. None reversed time. Some repeats occurred alongside unrelated failures. No score was changed by this later inspection.

**Automatic recovery is still incomplete.** A verified path, sufficient sensor coverage and resolved separation are all needed. A rejected request alone does not demonstrate a successful Return. See the [failure IDs and reasons](evidence55.json) and each case's separate planner rejection in the [CSV](results55.csv).

## Vision and obstacles

| Independent image test | Clips | Rendered frames | Matched references | Recall | Precision |
| --- | ---: | ---: | ---: | ---: | ---: |
| Generated paths | 100 | 2,372 | 586 / 3,668 | 15.98% | 98.99% |
| Views sampled from flight paths | 348 | 4,109 | 421 / 6,423 | 6.55% | 96.78% |

YOLO11n used its generic bird label. A reference is a labelled instance in a rendered frame, so the same bird may be counted many times. Reference boxes can include occluded birds. Cases 257 and 685 ended before camera views were available. All 448 available clips were independently rerendered and their stereo image hashes and detector outputs matched, excluding wall-clock inference time.

For the flight-derived clips, known reference boxes yielded 5,817 stereo estimates with 0.854 m mean absolute error. YOLO-based stereo supplied just 186 estimates with 0.501 m mean error. These errors describe different subsets. They say little about the many missed birds. See [camera results by condition](Camera55.md), [clip records](images55.csv) and [model and stereo methods](VISION55.md).

The smallest measured distance to the simulated post in the 647 passing tracking flights was 5.71 m. Separately, [240 Livox replay checks](LIDAR55.md) included 144 hazard scenes and 96 controls. The decoder saw 120 hazards and missed 24 thin-wire cases. None of the missed scenes provided evidence of forward clearance. All 240 expected software responses passed. The wire misses still count as missed detections.

## Landing, aircraft and power

Across **709 measured landings**, first contact averaged 2.10 m from the aim point and final stop averaged 4.51 m away. The largest stop error was 9.92 m. Mean slide was 5.73 m. Downward speed averaged 0.77 m/s at 10 cm above the simulated plane.

Compare like conditions. On the [45-case replacement regression](wind55repeat.svg), mean stop error was 7.06 m, slightly larger than the 6.87 m in 5.4. The surface group used additional simulated contact resistance and averaged 1.80 m stop error over 99 landings. Pooling those groups cannot show a controller improvement. In the surface group, simulated mean slide ranged from 2.48 m on gravel to 4.39 m on wet grass. [Repeatability and held-out predictions](Landing55.md)

The SIH aircraft reference point went as much as 0.457 m below the nominal ground plane in a passing flight. Contact, ground interaction and vertical motion have substantial model limitations. A separate [provisional V-tail and power model](PHYSICS55.md) estimated 9.00 Wh per passing expansion flight on average and a mean 522 seconds of additional survey after the assumed return allowance. The model uses hypothetical loads, battery behaviour and contact mechanics. These numbers cannot predict field endurance or structural loads.

## What to do next

1. **Validate perception on held-out recordings.** Measure recall at different apparent bird sizes, species identification and individual continuity through occlusions. Keep missed frames in the denominator.
2. **Reproduce the 16 incomplete recoveries.** Inspect the last valid route, separation and sensor evidence in each case. Test recovery independently before drawing conclusions about unattended operations.
3. **Investigate the 43 replay failures.** Preserve strict ordering checks and isolate duplicated messages at their source. A conflicting pair such as the two battery readings in case 705 needs a different treatment from an identical repeat.
4. **Calibrate the physical aircraft.** Check actual thrust, airspeed, V-tail response, timestamps, scanner blind spots, camera alignment, contact behaviour, sound and wildlife response. The [field checklist](../FIELD_VALIDATION.md) separates these tasks.

## Evidence and repeatability

The first campaign was interrupted at 840 recorded cases, with 759 accepted and 81 failed in the running count. Temporary storage was cleared. The [earlier 45 regression records](wind55.json) survived and show 38 passes. The full replacement campaign used one rebuilt executable and retained every outcome. No result from the interrupted run was added to the 900. Differences between runs can reflect scheduling and simulated sensor noise.

The archive contains 900 distinct PX4 log digests, the [45 regression records](wind55repeat.json), [speed audit](speed55repeat.json), [855 expansion records and clip scores](records55) and [LiDAR results](lidar55.jsonl). Raw ULogs, camera streams and weights are excluded. The [verification command](CAMPAIGN55.md#verify-the-published-report-without-a-simulator) rebuilt nine published outputs byte for byte. It checks consistency of the saved audits. Reanalysis of the original raw data still requires the raw logs.

The final software checks passed 862 application tests, 235 simulator-tool tests, two bridge-channel tests, the C++ bridge tests and the JavaScript exercises. The offline viewer was checked in Chromium at widths from 320 to 1,400 pixels. No physical aircraft was connected.
