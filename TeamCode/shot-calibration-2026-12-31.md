# Flywheel calibration from December 31, 2026

All distances are diagonal inches from camera lens to cluster center. The first 18 entries assume the geometry in commit 5073f2d and an unchanged physical camera pose. Recover the vertical angle in degrees with `ty = asin(35 / old) - 29.5°`. Recompute `raw = (49.5 - 42 / 2.54) / sin(24.5° + ty)`. Apply the current empirical correction once, `raw + 0.1188 * clamp(raw, 55.52, 79.22) - 8.034`. Values below about 54 corrected inches are outside the measured calibration range. The final three approximate hand measurements are used directly.

| Notebook in | Estimated in | Hood | Recorded ticks/s | Fit notes |
|---:|---:|---:|---:|---|
| 58.4 | 61.91 | 0.57 | 1420 | Included |
| 54.8 | 56.76 | 0.55 | 1420 | Included |
| 48.3 | 48.37 | 0.53 | 1440 | Excluded, inconsistent |
| 48.2 | 48.25 | 0.53 | 1410 | Included |
| <47 | <46.78 | 0.53 | 1400 | Excluded, upper bound |
| 59.5 | 63.51 | 0.55 | 1440 | Included |
| 55.4 | 57.61 | 0.54 | 1450 | Included |
| 50.3 | 50.84 | 0.55 | 1430 | Included |
| 47.1 | 46.90 | 0.53 | 1410 | Included |
| 61.1 | 65.84 | 0.55 | 1470 | Included |
| 57 | 59.90 | 0.54 | 1480 | Included |
| 52.5 | 53.58 | 0.54 | 1420 | Included |
| 48.5 | 48.62 | 0.53 | 1390 | Excluded, inconsistent |
| 63.7 | 69.69 | 0.55 | 1460 | Included |
| 55.7 | 58.04 | 0.55 | 1450 | Excluded, fluctuating / swap mark |
| 61 | 65.70 | 0.54 | 1520 | Excluded, swap mark |
| 61 | 65.70 | 0.56 | 1500 | Included |
| 51.3 | 52.08 | 0.54 | 1440 | Included |
| ~75.5 | 75.50 | 0.55 | 1530 | Hand measured |
| ~71.5 | 71.50 | 0.55 | 1520 | Hand measured |
| ~67 | 67.00 | 0.55 | 1540 | Hand measured |

For the 16 included rows, the median pairwise slope is 4.16 ticks/s per inch and the median intercept is about 1213 ticks/s. Clamp distances to 46.9–75.5 inches and round predictions to 10 ticks/s. Hood and battery varied between trials. This is an initial speed estimate across hood settings. Check accuracy at each range on the robot. Voltage compensation adjusts feedforward separately.

## Automatic hood

For the same 16 shots, group calibrated lens-to-cluster distances into three bands. Use the median servo command and the median distance rounded to whole inches in each band.

| Range (in) | Shots | Anchor (in) | Servo command |
|---|---:|---:|---:|
| Below 50 | 2 | 48 | 0.530 |
| 50 to under 60 | 6 | 55 | 0.540 |
| 60 and above | 8 | 66 | 0.550 |

Interpolate linearly between anchors and hold the end values outside them. Ignore command changes smaller than 0.001. Missing distance leaves the hood in place. The displayed value is the last command, not measured servo feedback. The 0.57 sample at 61.91 inches used a lower flywheel speed than the fitted curve. Verify the combined hood and speed settings with actual shots.
