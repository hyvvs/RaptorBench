# Landing repeatability

PX4 SIH measurements only. Distances in metres, conditional on observed landings.

Contact and stop are distances from the planned point. Slide is the path after contact. The observed columns give mean ± sample standard deviation and count. A dash means there is too little evidence.

## Wind campaign 5.4

Measurements are available for 44 of 45 records. Of the 1 failed or incomplete mission, 0 contributed measurements.

| Condition | First contact | Slide | Final stop |
|---|---:|---:|---:|
| All | 1.7351 ± 1.0236 (44) | 7.9189 ± 0.4311 (44) | 6.8688 ± 1.1967 (44) |
| calm | 0.9618 ± 0.4295 (9) | 7.6122 ± 0.3063 (9) | 7.4036 ± 0.7923 (9) |
| cross | 1.5243 ± 0.5765 (9) | 7.9400 ± 0.4619 (9) | 7.3786 ± 0.7938 (9) |
| gust | 2.1011 ± 0.9406 (9) | 8.0656 ± 0.4777 (9) | 7.0248 ± 1.2154 (9) |
| head | 2.7231 ± 1.1344 (9) | 7.8589 ± 0.4166 (9) | 5.4520 ± 1.0351 (9) |
| tail | 1.3190 ± 0.9553 (8) | 8.1425 ± 0.3469 (8) | 7.1124 ± 1.0321 (8) |

For the same condition and mission mode, pooled standard deviations are 0.7730 m for first contact, 0.4232 m for slide, 0.7895 m for final stop.

### Held-out repetitions

| Distance | Scored | Pooled RMSE | By condition RMSE | Within one predicted SD | Pooled fallbacks |
|---|---:|---:|---:|---:|---:|
| First contact | 44 | 1.0218 | 0.8698 | 34/44 | 0 |
| Slide | 44 | 0.4276 | 0.4325 | 30/44 | 0 |
| Final stop | 44 | 1.1846 | 0.9981 | 26/44 | 0 |

## Wind campaign 5.5

Measurements are available for 45 of 45 records. Of the 0 failed or incomplete missions, 0 contributed measurements.

| Condition | First contact | Slide | Final stop |
|---|---:|---:|---:|
| All | 1.7542 ± 0.9149 (45) | 7.9449 ± 0.5387 (45) | 7.0609 ± 1.1932 (45) |
| calm | 2.0726 ± 0.9502 (9) | 8.2856 ± 0.5103 (9) | 6.8892 ± 1.1270 (9) |
| cross | 1.4687 ± 0.7574 (9) | 7.6022 ± 0.4231 (9) | 7.5622 ± 0.5898 (9) |
| gust | 1.7849 ± 1.1991 (9) | 8.0411 ± 0.5616 (9) | 7.2176 ± 1.3177 (9) |
| head | 2.0096 ± 0.9183 (9) | 7.7689 ± 0.5092 (9) | 5.8430 ± 0.7953 (9) |
| tail | 1.4353 ± 0.6716 (9) | 8.0267 ± 0.5165 (9) | 7.7927 ± 1.1085 (9) |

For the same condition and mission mode, pooled standard deviations are 0.9504 m for first contact, 0.5609 m for slide, 0.8208 m for final stop.

### Held-out repetitions

| Distance | Scored | Pooled RMSE | By condition RMSE | Within one predicted SD | Pooled fallbacks |
|---|---:|---:|---:|---:|---:|
| First contact | 45 | 0.9167 | 1.0374 | 24/45 | 0 |
| Slide | 45 | 0.5356 | 0.5275 | 31/45 | 0 |
| Final stop | 45 | 1.1842 | 1.0928 | 28/45 | 0 |

## Predictions from 5.4 tested on 5.5

| Distance | Scored | Pooled RMSE | By condition RMSE | Within one predicted SD | Pooled fallbacks |
|---|---:|---:|---:|---:|---:|
| First contact | 45 | 0.9048 | 1.0584 | 24/45 | 0 |
| Slide | 45 | 0.5333 | 0.5879 | 21/45 | 0 |
| Final stop | 45 | 1.1954 | 1.0571 | 30/45 | 0 |

## Surface sweep 5.5 in calm air

Measurements are available for 99 of 100 records. Of the 6 failed or incomplete missions, 5 contributed measurements.

| Condition | First contact | Slide | Final stop |
|---|---:|---:|---:|
| All | 2.0221 ± 1.0369 (99) | 3.1133 ± 0.7596 (99) | 1.7979 ± 0.8459 (99) |
| dry soil | 1.8909 ± 1.0026 (16) | 2.7106 ± 0.2628 (16) | 1.6848 ± 0.4690 (16) |
| gravel | 1.6582 ± 0.9522 (16) | 2.4844 ± 0.2975 (16) | 1.4147 ± 0.7586 (16) |
| long grass | 2.4139 ± 1.1035 (17) | 2.9353 ± 0.3266 (17) | 1.6283 ± 0.9449 (17) |
| sand | 2.1189 ± 1.0744 (16) | 2.5012 ± 0.2478 (16) | 1.4012 ± 0.6541 (16) |
| short grass | 2.0311 ± 0.9551 (17) | 3.5635 ± 0.3953 (17) | 1.8956 ± 0.7485 (17) |
| wet grass | 1.9965 ± 1.1217 (17) | 4.3882 ± 0.3964 (17) | 2.7102 ± 0.7354 (17) |

For the same condition and mission mode, pooled standard deviations are 1.0380 m for first contact, 0.3280 m for slide, 0.7351 m for final stop.

### Held-out repetitions

| Distance | Scored | Pooled RMSE | By condition RMSE | Within one predicted SD | Pooled fallbacks |
|---|---:|---:|---:|---:|---:|
| First contact | 99 | 1.0401 | 1.0709 | 65/99 | 0 |
| Slide | 99 | 0.7570 | 0.3382 | 70/99 | 0 |
| Final stop | 99 | 0.8495 | 0.7580 | 63/99 | 0 |

Each test compares a pooled mean with a mean for the planned wind or surface. Lower root mean squared error (RMSE) means better prediction. Coverage counts use one training standard deviation around the conditional prediction. These empirical bands have no guaranteed coverage for future landings.
