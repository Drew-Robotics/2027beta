# The GTSAM sweep, every table

Written by `./gradlew gtsamSweep`; read [`gtsam-comparison.md`](gtsam-comparison.md) first. "Current" is
our vision path as shipped. "Infinity" is an estimate that had not come back under 5 cm, and held
it for 0.25 s, before the next hit or the end of the run.

## Tuning: p95 cm, mean of seeds 101-103

| setting | lap | hits | worn wheels | geometric mean |
|---|---|---|---|---|
| current ×0.3 | 3.02 | 9.91 | 3.29 | 4.62 |
| GTSAM 1.0 mm, 0.20 mrad | 1.07 | 16.54 | 1.65 | 3.07 |
| current ×1.0 | 1.82 | 11.63 | 2.21 | 3.60 |
| GTSAM 1.0 mm, 1.00 mrad | 0.76 | 18.56 | 1.86 | 2.97 |
| current ×3.0 | 1.07 | 17.16 | 1.94 | 3.30 |
| GTSAM 1.0 mm, 3.00 mrad | 0.80 | 18.64 | 2.04 | 3.12 |
| current ×10.0 | 0.52 | 28.34 | 2.33 | 3.24 |
| GTSAM 1.0 mm, 100.00 mrad | 1.09 | 13.22 | 2.53 | 3.32 |
| current ×30.0 | 0.34 | 68.85 | 3.10 | 4.15 |
| GTSAM 2.0 mm, 0.20 mrad | 1.41 | 12.54 | 1.60 | 3.05 |
| GTSAM 2.0 mm, 1.00 mrad | 0.85 | 14.68 | 1.57 | 2.70 |
| GTSAM 2.0 mm, 3.00 mrad | 0.84 | 14.85 | 1.76 | 2.80 |
| GTSAM 2.0 mm, 100.00 mrad | 1.10 | 12.48 | 2.17 | 3.10 |
| GTSAM 5.0 mm, 0.20 mrad | 1.94 | 8.38 | 1.86 | 3.12 |
| GTSAM 5.0 mm, 1.00 mrad | 1.31 | 8.99 | 1.54 | 2.63 |
| GTSAM 5.0 mm, 3.00 mrad | 1.22 | 9.46 | 1.57 | 2.63 |
| GTSAM 5.0 mm, 100.00 mrad | 1.35 | 9.77 | 1.89 | 2.92 |
| GTSAM 10.0 mm, 0.20 mrad | 2.25 | 6.64 | 2.12 | 3.17 |
| GTSAM 10.0 mm, 1.00 mrad | 1.79 | 7.52 | 1.80 | 2.89 |
| GTSAM 10.0 mm, 3.00 mrad | 1.75 | 7.66 | 1.85 | 2.92 |
| GTSAM 10.0 mm, 100.00 mrad | 1.91 | 7.93 | 2.17 | 3.20 |
| GTSAM 100.0 mm, 0.20 mrad | 3.51 | 6.81 | 3.68 | 4.45 |
| GTSAM 100.0 mm, 1.00 mrad | 3.41 | 7.25 | 3.58 | 4.46 |
| GTSAM 100.0 mm, 3.00 mrad | 3.80 | 6.80 | 3.94 | 4.67 |
| GTSAM 100.0 mm, 100.00 mrad | 6.12 | 8.58 | 6.25 | 6.90 |

## Lap: translation, median / p95 / max cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.4 / 1.8 / 12.8 | 0.3 / 1.1 / 7.2 | 0.4 / 1.3 / 3.1 | 0.9 / 5.9 / 14.5 |
| focal length +1 % | 3.0 / 6.1 / 13.1 | 2.5 / 5.2 / 8.9 | 3.1 / 5.3 / 6.5 | 4.1 / 8.3 / 15.1 |
| focal length +3 %, centre 8 px | 8.7 / 17.0 / 23.0 | 7.3 / 14.8 / 22.0 | 8.9 / 15.6 / 18.5 | 11.0 / 17.6 / 24.5 |
| mount 5 mm, 1° | 0.7 / 3.3 / 13.3 | 0.6 / 2.6 / 8.2 | 1.3 / 3.2 / 7.9 | 1.1 / 6.0 / 14.7 |
| mount 15 mm, 3° | 1.6 / 7.0 / 18.1 | 1.4 / 6.1 / 10.4 | 3.4 / 8.4 / 20.8 | 1.9 / 7.4 / 22.5 |
| corner noise 1 px | 1.9 / 9.4 / 59.0 | 1.3 / 6.1 / 34.9 | 1.0 / 5.2 / 11.1 | 5.0 / 31.9 / 77.5 |
| corner noise 2 px | 3.8 / 19.8 / 77.3 | 2.7 / 13.1 / 45.1 | 1.7 / 10.3 / 22.1 | 10.6 / 64.0 / 180.6 |
| 2 % of tags off by 40 px | 0.6 / 9.2 / 452.4 | 0.4 / 12.3 / 337.6 | 0.5 / 6.0 / 143.1 | 3.0 / 715.4 / 726.9 |
| 10 % of tags off by 40 px | 2.1 / 52.1 / 1052.8 | 2.8 / 50.6 / 961.2 | 1.4 / 31.9 / 125.2 | 5.8 / 1254.7 / 9554.8 |
| timestamp jitter 5 ms | 1.1 / 3.9 / 12.6 | 0.8 / 2.4 / 6.9 | 1.3 / 4.7 / 14.6 | 1.5 / 6.5 / 16.6 |
| timestamp jitter 15 ms | 2.7 / 9.6 / 21.2 | 1.8 / 5.5 / 13.6 | 3.4 / 12.0 / 101.2 | 2.7 / 7.9 / 193.6 |
| wheels worn 2 % | 0.5 / 2.0 / 12.4 | 0.5 / 1.8 / 6.6 | 0.5 / 1.6 / 3.8 | 1.0 / 5.9 / 14.7 |
| all the mild ones | 4.8 / 15.4 / 449.6 | 3.8 / 12.2 / 334.2 | 4.6 / 10.6 / 145.1 | 11.2 / 546.9 / 781.5 |

## Lap: heading, median / p95 / max degrees

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.01 / 0.07 / 0.54 | 0.01 / 0.06 / 0.24 | 0.05 / 0.16 / 0.40 | 0.12 / 0.54 / 1.28 |
| focal length +1 % | 0.08 / 0.18 / 0.60 | 0.07 / 0.15 / 0.28 | 0.11 / 0.29 / 0.48 | 0.17 / 0.65 / 1.41 |
| focal length +3 %, centre 8 px | 0.39 / 0.83 / 0.98 | 0.27 / 0.78 / 0.95 | 0.48 / 1.03 / 1.43 | 0.48 / 1.36 / 2.56 |
| mount 5 mm, 1° | 1.21 / 1.25 / 1.45 | 1.20 / 1.23 / 1.31 | 1.19 / 1.38 / 1.62 | 1.21 / 1.65 / 2.50 |
| mount 15 mm, 3° | 3.52 / 3.61 / 3.75 | 3.52 / 3.60 / 3.66 | 3.52 / 3.94 / 4.60 | 3.56 / 4.06 / 5.29 |
| corner noise 1 px | 0.06 / 0.43 / 2.53 | 0.04 / 0.24 / 1.12 | 0.08 / 0.34 / 0.92 | 0.26 / 2.73 / 7.35 |
| corner noise 2 px | 0.12 / 0.80 / 3.29 | 0.07 / 0.52 / 1.47 | 0.10 / 0.66 / 2.03 | 0.54 / 5.49 / 14.99 |
| 2 % of tags off by 40 px | 0.02 / 0.89 / 24.07 | 0.02 / 0.94 / 13.23 | 0.06 / 0.32 / 12.72 | 0.25 / 16.55 / 53.70 |
| 10 % of tags off by 40 px | 0.18 / 6.59 / 149.82 | 0.36 / 5.98 / 118.63 | 0.10 / 2.14 / 12.04 | 0.46 / 80.90 / 178.26 |
| timestamp jitter 5 ms | 0.19 / 0.67 / 1.28 | 0.13 / 0.50 / 1.13 | 0.23 / 0.74 / 2.02 | 0.34 / 0.96 / 2.19 |
| timestamp jitter 15 ms | 0.52 / 1.69 / 3.33 | 0.38 / 1.29 / 2.90 | 0.64 / 1.98 / 8.80 | 0.86 / 2.41 / 15.58 |
| wheels worn 2 % | 0.01 / 0.07 / 0.54 | 0.01 / 0.06 / 0.24 | 0.05 / 0.16 / 0.40 | 0.12 / 0.54 / 1.28 |
| all the mild ones | 1.20 / 2.00 / 25.40 | 1.18 / 2.03 / 14.55 | 1.26 / 1.99 / 11.34 | 1.62 / 161.93 / 178.95 |

## Lap: optimizes that threw

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0 | 0 | 0 | 0 |
| focal length +1 % | 0 | 0 | 0 | 0 |
| focal length +3 %, centre 8 px | 0 | 0 | 0 | 0 |
| mount 5 mm, 1° | 0 | 0 | 0 | 0 |
| mount 15 mm, 3° | 0 | 0 | 0 | 0 |
| corner noise 1 px | 0 | 0 | 0 | 0 |
| corner noise 2 px | 0 | 0 | 0 | 0 |
| 2 % of tags off by 40 px | 0 | 0 | 0 | 1189 |
| 10 % of tags off by 40 px | 0 | 0 | 0 | 1168 |
| timestamp jitter 5 ms | 0 | 0 | 0 | 0 |
| timestamp jitter 15 ms | 0 | 0 | 0 | 0 |
| wheels worn 2 % | 0 | 0 | 0 | 0 |
| all the mild ones | 0 | 0 | 0 | 763 |

## Lap with hits: translation, median / p95 / max cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.6 / 11.6 / 76.1 | 0.4 / 17.9 / 92.7 | 0.5 / 9.4 / 52.6 | 1.2 / 8.8 / 38.3 |
| focal length +1 % | 3.5 / 14.9 / 76.1 | 3.0 / 19.8 / 96.8 | 3.3 / 11.0 / 55.2 | 4.3 / 11.3 / 42.5 |
| focal length +3 %, centre 8 px | 9.7 / 21.9 / 79.7 | 8.3 / 24.0 / 103.9 | 9.4 / 19.8 / 61.8 | 11.5 / 19.0 / 50.6 |
| mount 5 mm, 1° | 0.9 / 12.2 / 77.0 | 0.8 / 18.5 / 93.8 | 1.5 / 9.8 / 51.9 | 1.4 / 9.0 / 38.8 |
| mount 15 mm, 3° | 1.9 / 14.2 / 78.8 | 1.7 / 20.0 / 96.0 | 3.8 / 13.3 / 52.5 | 2.2 / 10.3 / 39.5 |
| corner noise 1 px | 2.9 / 24.9 / 76.2 | 2.0 / 21.2 / 95.0 | 1.3 / 10.3 / 55.0 | 6.4 / 36.8 / 92.0 |
| corner noise 2 px | 5.5 / 33.7 / 119.9 | 3.9 / 34.3 / 96.3 | 2.3 / 15.4 / 58.2 | 12.4 / 72.6 / 181.9 |
| 2 % of tags off by 40 px | 0.8 / 24.4 / 282.8 | 0.7 / 38.5 / 225.5 | 0.7 / 24.1 / 153.4 | 1.6 / 15.9 / 679.0 |
| 10 % of tags off by 40 px | 4.4 / 65.3 / 1054.3 | 6.6 / 86.5 / 979.5 | 2.4 / 38.4 / 227.8 | 109.0 / 92539.2 / 92712.9 |
| timestamp jitter 5 ms | 1.4 / 12.7 / 81.1 | 1.0 / 18.0 / 98.9 | 1.5 / 12.6 / 72.6 | 1.8 / 9.0 / 45.1 |
| timestamp jitter 15 ms | 3.0 / 20.5 / 93.0 | 2.3 / 20.6 / 101.9 | 3.8 / 23.3 / 125.5 | 3.0 / 11.4 / 168.9 |
| wheels worn 2 % | 0.7 / 12.1 / 76.8 | 0.7 / 18.8 / 93.6 | 0.6 / 9.9 / 53.1 | 1.2 / 8.8 / 38.7 |
| all the mild ones | 5.6 / 33.6 / 293.2 | 4.7 / 46.2 / 223.6 | 5.0 / 25.7 / 126.8 | 10.8 / 98955.1 / 109556.4 |

## Lap with hits: heading, median / p95 / max degrees

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.01 / 0.09 / 0.66 | 0.01 / 0.06 / 0.34 | 0.06 / 0.34 / 3.16 | 0.12 / 0.61 / 1.36 |
| focal length +1 % | 0.07 / 0.17 / 0.71 | 0.05 / 0.13 / 0.35 | 0.12 / 0.39 / 3.25 | 0.16 / 0.65 / 1.48 |
| focal length +3 %, centre 8 px | 0.40 / 0.70 / 0.96 | 0.31 / 0.60 / 0.93 | 0.45 / 1.09 / 3.12 | 0.47 / 1.32 / 2.56 |
| mount 5 mm, 1° | 1.21 / 1.26 / 1.53 | 1.20 / 1.24 / 1.34 | 1.20 / 1.45 / 2.08 | 1.21 / 1.68 / 2.66 |
| mount 15 mm, 3° | 3.53 / 3.62 / 3.86 | 3.52 / 3.62 / 3.79 | 3.52 / 3.98 / 4.83 | 3.57 / 4.16 / 5.64 |
| corner noise 1 px | 0.07 / 0.50 / 3.76 | 0.05 / 0.29 / 2.08 | 0.09 / 0.57 / 3.20 | 0.33 / 3.05 / 11.79 |
| corner noise 2 px | 0.14 / 0.99 / 7.10 | 0.10 / 0.60 / 3.97 | 0.11 / 1.03 / 3.23 | 0.63 / 5.97 / 23.67 |
| 2 % of tags off by 40 px | 0.03 / 1.18 / 20.12 | 0.03 / 1.32 / 14.72 | 0.07 / 1.01 / 9.81 | 0.14 / 0.91 / 73.70 |
| 10 % of tags off by 40 px | 0.41 / 4.78 / 163.39 | 0.61 / 9.51 / 169.46 | 0.13 / 2.50 / 13.76 | 2.48 / 68.22 / 173.60 |
| timestamp jitter 5 ms | 0.20 / 1.06 / 2.56 | 0.14 / 0.88 / 1.61 | 0.24 / 1.22 / 4.95 | 0.34 / 1.21 / 5.02 |
| timestamp jitter 15 ms | 0.57 / 3.07 / 7.22 | 0.40 / 2.04 / 5.14 | 0.66 / 2.81 / 13.70 | 0.83 / 3.02 / 13.78 |
| wheels worn 2 % | 0.01 / 0.09 / 0.66 | 0.01 / 0.06 / 0.34 | 0.06 / 0.34 / 3.21 | 0.12 / 0.61 / 1.36 |
| all the mild ones | 1.20 / 2.29 / 21.86 | 1.17 / 2.86 / 16.16 | 1.23 / 2.13 / 11.41 | 1.52 / 50.83 / 174.01 |

## Lap with hits: optimizes that threw

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0 | 0 | 0 | 0 |
| focal length +1 % | 0 | 0 | 0 | 0 |
| focal length +3 %, centre 8 px | 0 | 0 | 0 | 0 |
| mount 5 mm, 1° | 0 | 0 | 0 | 0 |
| mount 15 mm, 3° | 0 | 0 | 0 | 0 |
| corner noise 1 px | 0 | 0 | 0 | 0 |
| corner noise 2 px | 0 | 0 | 0 | 0 |
| 2 % of tags off by 40 px | 0 | 0 | 0 | 0 |
| 10 % of tags off by 40 px | 0 | 0 | 0 | 3580 |
| timestamp jitter 5 ms | 0 | 0 | 0 | 0 |
| timestamp jitter 15 ms | 0 | 0 | 0 | 0 |
| wheels worn 2 % | 0 | 0 | 0 | 0 |
| all the mild ones | 0 | 0 | 0 | 686 |

## After the shove, square: median peak cm, median (worst) s back under 5 cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 20, 0.00 (0.06) | 25, 0.08 (0.08) | 14, 0.00 (0.08) | 15, 0.56 (1.14) |
| focal length +1 % | 23, 0.00 (1.20) | 26, 0.08 (1.20) | 12, 0.00 (0.08) | 15, 2.74 (2.74) |
| focal length +3 %, centre 8 px | 25, Infinity (Infinity) | 30, 1.52 (1.58) | 17, 1.52 (Infinity) | 24, Infinity (Infinity) |
| mount 5 mm, 1° | 20, 0.00 (0.00) | 25, 0.00 (0.08) | 17, 0.00 (0.08) | 16, 0.56 (1.14) |
| mount 15 mm, 3° | 20, 0.00 (0.08) | 25, 0.06 (0.08) | 22, 0.00 (0.08) | 18, 1.64 (2.28) |
| corner noise 1 px | 48, 1.18 (2.12) | 23, 0.76 (1.32) | 13, 0.10 (0.50) | 62, 1.10 (2.64) |
| corner noise 2 px | 87, 2.76 (2.86) | 52, 1.60 (2.32) | 19, 0.72 (0.72) | 116, 2.64 (2.86) |
| 2 % of tags off by 40 px | 54, 0.00 (0.06) | 39, 0.08 (0.08) | 69, 0.00 (0.72) | 126, 1.14 (1.58) |
| 10 % of tags off by 40 px | 972, 0.06 (2.60) | 898, 1.32 (Infinity) | 92, 0.06 (1.48) | 603, Infinity (Infinity) |
| timestamp jitter 5 ms | 20, 0.72 (1.14) | 25, 0.08 (0.58) | 16, 0.72 (0.72) | 15, 0.56 (1.14) |
| timestamp jitter 15 ms | 23, 0.76 (2.84) | 29, 0.88 (1.12) | 23, 0.72 (0.74) | 22, 0.72 (0.78) |
| wheels worn 2 % | 21, 0.00 (0.00) | 26, 0.00 (0.00) | 14, 0.00 (0.08) | 15, 0.56 (1.14) |
| all the mild ones | 51, 4.14 (Infinity) | 41, 3.40 (4.14) | 63, 4.22 (Infinity) | 118, Infinity (Infinity) |

## After the shove, off centre: median peak cm, median (worst) s back under 5 cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 69, 0.84 (0.84) | 91, 0.92 (1.02) | 52, 0.80 (0.84) | 35, 0.78 (0.84) |
| focal length +1 % | 72, 0.84 (0.84) | 93, 1.02 (1.04) | 54, 0.80 (0.82) | 38, 0.84 (3.24) |
| focal length +3 %, centre 8 px | 72, 4.52 (Infinity) | 98, 1.26 (3.16) | 58, 4.52 (Infinity) | 46, Infinity (Infinity) |
| mount 5 mm, 1° | 69, 0.84 (0.84) | 92, 0.92 (1.02) | 52, 0.82 (1.28) | 36, 0.78 (0.84) |
| mount 15 mm, 3° | 70, 0.84 (0.84) | 94, 0.92 (1.02) | 51, 1.26 (1.54) | 37, 1.08 (2.02) |
| corner noise 1 px | 71, 0.94 (1.58) | 91, 0.92 (1.02) | 52, 0.82 (0.84) | 60, 1.58 (1.70) |
| corner noise 2 px | 76, 1.68 (1.74) | 91, 1.34 (1.68) | 51, 0.84 (1.30) | 120, 1.68 (1.74) |
| 2 % of tags off by 40 px | 140, 0.84 (0.88) | 151, 0.92 (1.02) | 52, 1.14 (1.30) | 136, 0.84 (1.04) |
| 10 % of tags off by 40 px | 307, 0.84 (1.16) | 200, 0.92 (1.16) | 83, 1.26 (2.72) | 166, Infinity (Infinity) |
| timestamp jitter 5 ms | 74, 0.92 (1.44) | 93, 0.92 (1.16) | 55, 1.60 (1.76) | 34, 0.84 (1.44) |
| timestamp jitter 15 ms | 86, 1.52 (1.56) | 99, 1.52 (1.54) | 80, 1.78 (2.68) | 36, 1.44 (1.82) |
| wheels worn 2 % | 69, 0.84 (0.84) | 92, 0.92 (1.02) | 52, 0.80 (0.84) | 36, 0.78 (0.84) |
| all the mild ones | 139, Infinity (Infinity) | 161, 1.26 (4.38) | 52, 4.44 (Infinity) | 189, Infinity (Infinity) |

## After the reversals: median peak cm, median (worst) s back under 5 cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 15, 0.00 (0.00) | 18, 0.00 (0.00) | 15, 0.00 (0.00) | 12, 0.00 (0.00) |
| focal length +1 % | 20, 0.00 (0.00) | 20, 0.00 (0.00) | 18, 0.00 (0.00) | 16, 0.00 (0.00) |
| focal length +3 %, centre 8 px | 29, 3.04 (Infinity) | 25, 1.26 (1.28) | 25, Infinity (Infinity) | 26, Infinity (Infinity) |
| mount 5 mm, 1° | 16, 0.00 (0.00) | 19, 0.00 (0.00) | 15, 0.00 (0.00) | 12, 0.00 (0.00) |
| mount 15 mm, 3° | 19, 0.00 (0.00) | 22, 0.00 (0.00) | 17, 0.00 (0.00) | 12, 0.00 (0.00) |
| corner noise 1 px | 17, 0.22 (0.50) | 16, 0.00 (0.06) | 15, 0.00 (0.06) | 77, 0.22 (1.66) |
| corner noise 2 px | 30, 1.66 (1.82) | 20, 0.30 (1.70) | 22, 0.12 (0.50) | 159, 1.70 (Infinity) |
| 2 % of tags off by 40 px | 55, 0.00 (0.00) | 46, 0.00 (0.00) | 49, 0.00 (0.52) | 54, 0.00 (0.52) |
| 10 % of tags off by 40 px | 273, 1.00 (2.46) | 226, 0.74 (2.46) | 125, 2.06 (3.24) | 359, Infinity (Infinity) |
| timestamp jitter 5 ms | 14, 0.00 (0.00) | 18, 0.00 (0.00) | 16, 0.00 (0.00) | 12, 0.00 (0.00) |
| timestamp jitter 15 ms | 19, 0.00 (0.00) | 17, 0.00 (0.00) | 24, 0.00 (0.00) | 15, 0.00 (0.00) |
| wheels worn 2 % | 16, 0.00 (0.00) | 19, 0.00 (0.00) | 16, 0.00 (0.00) | 12, 0.00 (0.00) |
| all the mild ones | 57, 2.24 (Infinity) | 47, 0.84 (1.24) | 51, 2.26 (Infinity) | 226, Infinity (Infinity) |

## One camera on the hub: its own solves, m

| fault | against | fixes | median | p90 | p99 | max |
|---|---|---|---|---|---|---|
| none | fused pose on arrival, as logged | 4832 | 0.038 | 0.138 | 1.125 | 3.295 |
| none | true pose at capture | 4831 | 0.029 | 0.129 | 1.099 | 3.344 |
| none | true pose at capture, single tag only | 4831 | 0.030 | 0.129 | 1.099 | 3.344 |
| corner noise 1 px | fused pose on arrival, as logged | 4832 | 0.181 | 4.540 | 10.583 | 11.624 |
| corner noise 1 px | true pose at capture | 4831 | 0.179 | 4.544 | 10.583 | 11.624 |
| corner noise 1 px | true pose at capture, single tag only | 4831 | 0.188 | 4.544 | 10.583 | 11.624 |
| corner noise 2 px | fused pose on arrival, as logged | 4832 | 0.507 | 8.369 | 10.753 | 11.900 |
| corner noise 2 px | true pose at capture | 4831 | 0.503 | 8.390 | 10.736 | 11.898 |
| corner noise 2 px | true pose at capture, single tag only | 4831 | 0.530 | 8.390 | 10.736 | 11.898 |
| corner noise 3 px | fused pose on arrival, as logged | 4832 | 0.877 | 8.724 | 10.720 | 12.333 |
| corner noise 3 px | true pose at capture | 4831 | 0.883 | 8.738 | 10.715 | 12.351 |
| corner noise 3 px | true pose at capture, single tag only | 4831 | 0.938 | 8.738 | 10.715 | 12.351 |
| corner noise 4 px | fused pose on arrival, as logged | 4832 | 1.223 | 8.413 | 10.726 | 12.889 |
| corner noise 4 px | true pose at capture | 4831 | 1.225 | 8.465 | 10.730 | 12.917 |
| corner noise 4 px | true pose at capture, single tag only | 4831 | 1.287 | 8.465 | 10.730 | 12.917 |
| 2 % of tags off by 40 px | fused pose on arrival, as logged | 4832 | 0.043 | 0.201 | 1.192 | 3.295 |
| 2 % of tags off by 40 px | true pose at capture | 4831 | 0.030 | 0.135 | 1.115 | 3.344 |
| 2 % of tags off by 40 px | true pose at capture, single tag only | 4831 | 0.030 | 0.133 | 1.099 | 3.344 |
| corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms | fused pose on arrival, as logged | 4832 | 0.511 | 8.412 | 10.830 | 11.993 |
| corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms | true pose at capture | 4832 | 0.503 | 8.387 | 10.779 | 11.947 |
| corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms | true pose at capture, single tag only | 4832 | 0.535 | 8.387 | 10.779 | 11.947 |
| all the mild ones | fused pose on arrival, as logged | 4832 | 0.204 | 5.411 | 10.796 | 11.755 |
| all the mild ones | true pose at capture | 4832 | 0.189 | 5.397 | 10.750 | 11.699 |
| all the mild ones | true pose at capture, single tag only | 4832 | 0.196 | 5.397 | 10.750 | 11.699 |
| all, severe | fused pose on arrival, as logged | 4832 | 0.595 | 8.714 | 10.934 | 11.791 |
| all, severe | true pose at capture | 4831 | 0.539 | 8.725 | 10.886 | 11.686 |
| all, severe | true pose at capture, single tag only | 4831 | 0.559 | 8.725 | 10.886 | 11.686 |

## One camera on the hub: translation, median / p95 / max cm

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.1 / 0.5 / 4.0 | 0.1 / 0.4 / 3.5 | 0.1 / 0.4 / 1.1 | 0.1 / 0.6 / 4.5 |
| corner noise 1 px | 0.5 / 2.9 / 33.1 | 0.5 / 2.3 / 28.1 | 0.5 / 1.6 / 4.9 | 0.5 / 3.2 / 24.8 |
| corner noise 2 px | 1.0 / 5.9 / 50.2 | 0.9 / 4.7 / 39.7 | 1.0 / 3.2 / 9.4 | 1.1 / 6.3 / 50.0 |
| corner noise 3 px | 1.6 / 9.4 / 150.4 | 1.4 / 7.6 / 120.3 | 1.4 / 4.7 / 13.8 | 1.6 / 9.5 / 79.1 |
| corner noise 4 px | 2.1 / 13.8 / 160.9 | 1.9 / 11.1 / 128.7 | 1.9 / 6.3 / 18.4 | 2.1 / 12.7 / 111.5 |
| 2 % of tags off by 40 px | 0.1 / 14.9 / 249.9 | 0.1 / 14.5 / 209.1 | 0.2 / 13.5 / 129.2 | 0.2 / 15.3 / 333.4 |
| corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms | 4.2 / 7.7 / 51.4 | 4.1 / 7.2 / 41.0 | 3.9 / 6.8 / 11.7 | 4.0 / 8.1 / 50.8 |
| all the mild ones | 4.3 / 16.7 / 812.5 | 4.2 / 15.6 / 701.0 | 4.0 / 14.1 / 128.0 | 4.1 / 16.6 / 328.3 |
| all, severe | 13.3 / 51.7 / 805.2 | 12.8 / 50.6 / 679.4 | 13.2 / 44.0 / 205.2 | 14.9 / 2991.0 / 4178.2 |

## One camera on the hub: heading, median / p95 / max degrees

| fault | current | current, std devs ×3 | GTSAM | GTSAM, library noise |
|---|---|---|---|---|
| none | 0.00 / 0.02 / 0.72 | 0.00 / 0.02 / 0.58 | 0.03 / 0.12 / 0.22 | 0.03 / 0.14 / 0.92 |
| corner noise 1 px | 0.02 / 0.13 / 4.04 | 0.02 / 0.10 / 2.91 | 0.04 / 0.16 / 0.73 | 0.05 / 0.20 / 5.57 |
| corner noise 2 px | 0.05 / 0.26 / 8.71 | 0.04 / 0.21 / 5.72 | 0.07 / 0.23 / 1.50 | 0.07 / 0.35 / 11.29 |
| corner noise 3 px | 0.07 / 0.41 / 28.03 | 0.06 / 0.34 / 17.33 | 0.09 / 0.32 / 2.27 | 0.10 / 0.51 / 17.88 |
| corner noise 4 px | 0.10 / 0.60 / 30.38 | 0.08 / 0.46 / 18.68 | 0.11 / 0.42 / 3.09 | 0.12 / 0.68 / 23.64 |
| 2 % of tags off by 40 px | 0.01 / 0.73 / 38.32 | 0.01 / 0.73 / 27.86 | 0.04 / 0.74 / 11.71 | 0.04 / 0.80 / 73.55 |
| corner noise 2 px, focal length +1 %, mount 5 mm, 1°, jitter 5 ms | 1.19 / 1.72 / 8.94 | 1.19 / 1.62 / 6.83 | 1.18 / 1.70 / 2.62 | 1.19 / 1.81 / 11.38 |
| all the mild ones | 1.20 / 1.83 / 87.09 | 1.19 / 1.73 / 61.79 | 1.18 / 1.85 / 10.37 | 1.19 / 1.98 / 70.23 |
| all, severe | 3.77 / 5.54 / 83.56 | 3.77 / 5.30 / 57.80 | 3.79 / 5.74 / 15.95 | 4.07 / 157.17 / 179.97 |
