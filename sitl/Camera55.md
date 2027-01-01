# Vision results by scene condition

Both sets use rendered stereo images. The second uses geometry sampled from PX4 simulations. Only generated paths use the specified bird behaviour. Each grouping counts the same clips again. Several conditions change together, so differences cannot isolate a single cause.

Birds are reference instances across rendered frames. YOLO recall divides matches by birds. Precision divides matches by all detections, including false positives. Both use pooled counts.

Stereo uses known left reference boxes independently of YOLO. Coverage is the share of birds with a range estimate. Mean absolute error (MAE) includes only those estimates and weights each clip’s rounded error by its estimate count. A dash means an undefined rate or missing error data.

## Generated paths

| Group | Condition | Clips | Frames | Birds | Matches | False positives | Recall | Precision | Stereo estimates | Coverage | MAE (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Overall | All | 100 | 2372 | 3668 | 586 | 6 | 15.98% | 98.99% | 3427 | 93.43% | 0.5038 |
| Environment | cliffs | 12 | 286 | 526 | 37 | 0 | 7.03% | 100.00% | 478 | 90.87% | 0.4721 |
| Environment | fields | 13 | 311 | 503 | 116 | 2 | 23.06% | 98.31% | 480 | 95.43% | 0.5729 |
| Environment | forest | 12 | 280 | 472 | 127 | 0 | 26.91% | 100.00% | 433 | 91.74% | 0.5245 |
| Environment | hills | 12 | 284 | 404 | 81 | 3 | 20.05% | 96.43% | 392 | 97.03% | 0.3906 |
| Environment | rocks | 13 | 308 | 488 | 43 | 1 | 8.81% | 97.73% | 457 | 93.65% | 0.4510 |
| Environment | rural | 13 | 305 | 413 | 75 | 0 | 18.16% | 100.00% | 407 | 98.55% | 0.4726 |
| Environment | valley | 13 | 312 | 456 | 24 | 0 | 5.26% | 100.00% | 384 | 84.21% | 0.7847 |
| Environment | wetlands | 12 | 286 | 406 | 83 | 0 | 20.44% | 100.00% | 396 | 97.54% | 0.3684 |
| Weather | clear | 13 | 311 | 527 | 55 | 0 | 10.44% | 100.00% | 527 | 100.00% | 0.4937 |
| Weather | dusk | 12 | 284 | 440 | 114 | 0 | 25.91% | 100.00% | 434 | 98.64% | 0.4353 |
| Weather | fog | 12 | 288 | 576 | 0 | 0 | 0.00% | — | 485 | 84.20% | 0.3342 |
| Weather | glare | 13 | 312 | 504 | 130 | 0 | 25.79% | 100.00% | 443 | 87.90% | 0.8554 |
| Weather | overcast | 13 | 304 | 364 | 65 | 0 | 17.86% | 100.00% | 323 | 88.74% | 0.4627 |
| Weather | rain | 12 | 275 | 299 | 11 | 0 | 3.68% | 100.00% | 274 | 91.64% | 0.6732 |
| Weather | sun | 13 | 312 | 552 | 132 | 0 | 23.91% | 100.00% | 535 | 96.92% | 0.4755 |
| Weather | vibration | 12 | 286 | 406 | 79 | 6 | 19.46% | 92.94% | 406 | 100.00% | 0.3648 |
| Challenge | branches | 13 | 312 | 312 | 11 | 0 | 3.53% | 100.00% | 191 | 61.22% | 1.8073 |
| Challenge | clear | 12 | 288 | 432 | 124 | 0 | 28.70% | 100.00% | 427 | 98.84% | 0.3709 |
| Challenge | crossing | 14 | 336 | 720 | 73 | 1 | 10.14% | 98.65% | 673 | 93.47% | 0.4586 |
| Challenge | dropout | 11 | 236 | 356 | 104 | 0 | 29.21% | 100.00% | 334 | 93.82% | 0.3286 |
| Challenge | latency | 12 | 288 | 360 | 82 | 0 | 22.78% | 100.00% | 356 | 98.89% | 0.4481 |
| Challenge | passing | 11 | 264 | 624 | 69 | 3 | 11.06% | 95.83% | 617 | 98.88% | 0.4594 |
| Challenge | single | 14 | 336 | 408 | 75 | 2 | 18.38% | 97.40% | 405 | 99.26% | 0.4358 |
| Challenge | small | 13 | 312 | 456 | 48 | 0 | 10.53% | 100.00% | 424 | 92.98% | 0.4367 |
| Behaviour | circle | 11 | 260 | 308 | 3 | 0 | 0.97% | 100.00% | 287 | 93.18% | 1.2000 |
| Behaviour | dive | 11 | 264 | 336 | 8 | 0 | 2.38% | 100.00% | 296 | 88.10% | 1.0416 |
| Behaviour | flap | 11 | 264 | 312 | 50 | 1 | 16.03% | 98.04% | 300 | 96.15% | 0.3008 |
| Behaviour | flock | 11 | 256 | 1024 | 453 | 2 | 44.24% | 99.56% | 988 | 96.48% | 0.3751 |
| Behaviour | glide | 16 | 380 | 476 | 0 | 0 | 0.00% | — | 416 | 87.39% | 0.5136 |
| Behaviour | migrate | 11 | 258 | 330 | 51 | 0 | 15.45% | 100.00% | 330 | 100.00% | 0.6416 |
| Behaviour | perch | 17 | 402 | 522 | 12 | 3 | 2.30% | 80.00% | 477 | 91.38% | 0.1570 |
| Behaviour | soar | 12 | 288 | 360 | 9 | 0 | 2.50% | 100.00% | 333 | 92.50% | 0.3386 |

## Flight-derived PX4 samples

| Group | Condition | Clips | Frames | Birds | Matches | False positives | Recall | Precision | Stereo estimates | Coverage | MAE (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Overall | All | 348 | 4109 | 6423 | 421 | 14 | 6.55% | 96.78% | 5817 | 90.57% | 0.8535 |
| Environment | cliffs | 43 | 510 | 840 | 10 | 0 | 1.19% | 100.00% | 714 | 85.00% | 1.0556 |
| Environment | fields | 44 | 521 | 832 | 71 | 3 | 8.53% | 95.95% | 780 | 93.75% | 0.7394 |
| Environment | forest | 44 | 512 | 767 | 122 | 2 | 15.91% | 98.39% | 710 | 92.57% | 0.6297 |
| Environment | hills | 42 | 497 | 749 | 59 | 1 | 7.88% | 98.33% | 646 | 86.25% | 1.2040 |
| Environment | rocks | 44 | 520 | 873 | 39 | 3 | 4.47% | 92.86% | 845 | 96.79% | 0.7684 |
| Environment | rural | 44 | 517 | 790 | 52 | 3 | 6.58% | 94.55% | 715 | 90.51% | 0.7703 |
| Environment | valley | 43 | 510 | 822 | 22 | 0 | 2.68% | 100.00% | 751 | 91.36% | 0.8460 |
| Environment | wetlands | 44 | 522 | 750 | 46 | 2 | 6.13% | 95.83% | 656 | 87.47% | 0.8752 |
| Weather | clear | 44 | 524 | 836 | 56 | 1 | 6.70% | 98.25% | 759 | 90.79% | 0.9211 |
| Weather | dusk | 42 | 490 | 762 | 118 | 4 | 15.49% | 96.72% | 702 | 92.13% | 0.7864 |
| Weather | fog | 43 | 513 | 837 | 3 | 0 | 0.36% | 100.00% | 685 | 81.84% | 0.6239 |
| Weather | glare | 44 | 516 | 762 | 44 | 0 | 5.77% | 100.00% | 687 | 90.16% | 1.0565 |
| Weather | overcast | 44 | 516 | 771 | 66 | 2 | 8.56% | 97.06% | 720 | 93.39% | 0.8256 |
| Weather | rain | 43 | 506 | 793 | 14 | 0 | 1.77% | 100.00% | 728 | 91.80% | 0.9307 |
| Weather | sun | 45 | 533 | 803 | 87 | 5 | 10.83% | 94.57% | 716 | 89.17% | 0.7037 |
| Weather | vibration | 43 | 511 | 859 | 33 | 2 | 3.84% | 94.29% | 820 | 95.46% | 0.9569 |
| Challenge | branches | 47 | 564 | 707 | 23 | 1 | 3.25% | 95.83% | 441 | 62.38% | 2.7288 |
| Challenge | clear | 39 | 468 | 684 | 49 | 2 | 7.16% | 96.08% | 645 | 94.30% | 0.5834 |
| Challenge | crossing | 48 | 576 | 1272 | 56 | 1 | 4.40% | 98.25% | 1208 | 94.97% | 0.7701 |
| Challenge | dropout | 40 | 413 | 569 | 96 | 1 | 16.87% | 98.97% | 528 | 92.79% | 0.6474 |
| Challenge | latency | 40 | 480 | 624 | 58 | 3 | 9.29% | 95.08% | 593 | 95.03% | 0.5906 |
| Challenge | passing | 40 | 480 | 1079 | 61 | 3 | 5.65% | 95.31% | 1043 | 96.66% | 0.6917 |
| Challenge | single | 48 | 576 | 720 | 61 | 3 | 8.47% | 95.31% | 704 | 97.78% | 0.6155 |
| Challenge | small | 46 | 552 | 768 | 17 | 0 | 2.21% | 100.00% | 655 | 85.29% | 0.9282 |
