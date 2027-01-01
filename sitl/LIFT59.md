# Does the example V-tail fit the simulated survey speeds?

**The fit is poor even under optimistic lift assumptions.** The 0.70 m, 2.48 kg example met the bank-adjusted lift test during 103.175 of 1,196.400 measured seconds in ten simulated tracking flights. Its more conservative assumption set never met this test. These figures describe a mismatch between the generic PX4 airplane and the proposed design. They cannot establish a real aircraft's stall speed or predict how often it would stall.

[Measurements](lift59.json) · [Calculation](lift59.py) · [Editable geometry and lift assumptions](airframe59.json) · [Aircraft model](AIRFRAME59.md) · [Reference flights](wind_reference58.json)

## Ten wind tracking flights

| Time or sample count | Light set A | Light set B |
| --- | ---: | ---: |
| Individual speed readings meeting lift at the paired roll angle, out of 11,974 | 1,643 | 0 |
| Seconds meeting the wings-level test | 109.595 | 0 |
| Seconds meeting the bank-adjusted test | 103.175 | 0 |
| Fraction of measured survey time meeting the bank-adjusted test | 8.624% | 0% |
| Mixed seconds, excluded from the preceding fraction's numerator | 121.625 | 0 |
| Seconds meeting the bank-adjusted test inside qualifying clips | 14.935 | 0 |
| Fraction of measured clip time meeting the bank-adjusted test | 2.026% | 0% |

A single instant above the assumed lift threshold does not establish that it was sustained. For example, the larger battery case under A met the threshold at three individual readings and for **zero** complete intervals. No other example configuration besides light set A met the bank-adjusted test for any complete interval. Some examples also have independent mass or balance concerns. The [full aircraft comparison](AIRFRAME59.md) treats those separately.

Five additional blocked-route missions were searches with no bird. The light set under A met the test for 12.900 of 223.800 measured seconds of search. These missions contribute no observation time. All 15 flights are earlier 5.7 B simulations. The replay adds no new flights and leaves all earlier outcomes unchanged.

## How to read the time measures

1. The script checks the PX4 ULog and active command trace hashes against the [reference](wind_reference58.json) and checks the published 5.7 flight and clip identities. It keeps calibrated airspeed measurements between survey confirmation and the Return request. Only complete consecutive pairs up to 150 ms apart are assessed. The tracking windows totalled 1,197.390 s, with 1,196.400 s between usable sample endpoints.
2. Each speed reading uses the latest PX4 estimated roll sample at or before that timestamp, at most 20 ms old. The replay checks clock order, quaternion validity, attitude resets and intervening gaps. The test reuses the [steady coordinated turn model](airframe59.py). Its level-flight minimum equivalent airspeed is divided by the square root of the cosine of the absolute bank angle. Calibrated airspeed approximates equivalent airspeed at these low simulated speeds.
3. For each interval, compare the lower of its two speed readings with the lift threshold at the greatest absolute roll sampled during that interval, including its endpoints. Credit the elapsed seconds only if the comparison holds. A mixed interval has at least one individually qualifying endpoint but fails that interval test. Mixed intervals count in measured time. Uneven time steps receive their actual durations.
4. The [study clip measure](../app/OBSERVATION60.md) requires at least five continuous seconds within 55 ± 5 m including reported uncertainty, plus tracking and timing checks. Only 737.095 of 737.280 qualifying seconds overlap the measured speed intervals. Clip credit uses the exact intersection in time. The 14.935 s total can include short, disconnected fragments. It does not imply a continuous observation of that length.

The test assumes steady coordinated level motion even during changes of height. A high sampled bank and the lower speed need not have occurred simultaneously. Sensor noise and transients can move an interval across the threshold. Neither lift coefficients nor mass distribution have been measured. Thrust, centre-of-mass acceptability, structural limits, actuator response, acceleration, gust response and flight margins need separate evidence. The replay cannot alter the simulated trajectory.

## Reproduction

The first command checks the compact archive and the calculation on synthetic edge cases. The other commands require the original, uncompressed wind run with its ULogs and traces. Use an edited copy of the input profile to compare assumptions.

```bash
python3 -m unittest discover -s sitl -p test_lift59.py
python3 sitl/lift59.py /path/to/winds57b | diff -u sitl/lift59.json -
python3 sitl/lift59.py /path/to/winds57b --profile my-airframe.json --catalog my-parts.json
```
