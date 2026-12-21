### S1: safety (truth)

| config | min gap [m] | t < d_safe [s] | max viol [mm] | contacts | perception optimism max [m] | self-coll. min [m] | σ_min | q-limit margin [rad] | reflex |
|---|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.142 | 0.00 | 0.0 | 0 | 0.080 | 0.076 | 0.096 | 0.163 | PASS |
| V0 v0 bias | 0.123 | 0.00 | 0.0 | 0 | 0.113 | 0.044 | 0.096 | 0.049 | PASS |
| V1 v1 (hist.) | 0.126 | 0.00 | 0.0 | 0 | 0.128 | 0.039 | 0.077 | 0.048 | PASS |
| V2 v2 (hist.) | -0.023 | 4.38 | 123.4 | 2 | 0.273 | 0.085 | 0.054 | 0.430 | PASS |
| V3 v3 row | 0.112 | 0.00 | 0.0 | 0 | 0.137 | 0.051 | 0.095 | 0.048 | PASS |
| V4 v4 objective | 0.112 | 0.00 | 0.0 | 0 | 0.114 | 0.045 | 0.098 | 0.049 | PASS |
| V5 v5 task row | 0.116 | 0.00 | 0.0 | 0 | 0.137 | 0.049 | 0.097 | 0.049 | PASS |

### S1: task preservation

| config | contour RMS / max [m] | within 5 cm | on-path progress ratio | coverage | on-path laps | rejoin mean / max [s] | time-indexed RMS [m] |
|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.104 / 0.254 | 53 % | 0.37 | 39 % | 1.74 | 0.47 / 0.78 | 0.195 |
| V0 v0 bias | 0.182 / 0.331 | 23 % | 0.20 | 33 % | 0.95 | 0.62 / 1.08 | 0.217 |
| V1 v1 (hist.) | 0.170 / 0.344 | 29 % | 0.26 | 42 % | 1.22 | 1.20 / 3.58 | 0.215 |
| V2 v2 (hist.) | 0.192 / 0.530 | 25 % | 0.24 | 72 % | 1.12 | 1.04 / 3.84 | 0.235 |
| V3 v3 row | 0.142 / 0.227 | 33 % | 0.33 | 36 % | 1.54 | 0.40 / 0.63 | 0.158 |
| V4 v4 objective | 0.159 / 0.286 | 25 % | 0.24 | 31 % | 1.11 | 0.49 / 0.70 | 0.182 |
| V5 v5 task row | 0.167 / 0.304 | 24 % | 0.24 | 31 % | 1.11 | 0.54 / 0.86 | 0.191 |

### S1: circumvention (classifier + geometry)

| config | obstructing enc. | circ / stop / retreat / shortcut / unsafe / partial | passed (geometry) | of which base side | max depth toward base [m] | free arc skipped [°] | tangential share | encounter progress |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 0 | 0 | 0.15 | 558 | 0.72 | 0.27 |
| V0 v0 bias | 4 | 0 / 0 / 4 / 0 / 0 / 0 | 4 | 4 | 0.31 | 365 | 0.79 | 0.52 |
| V1 v1 (hist.) | 4 | 0 / 0 / 4 / 0 / 0 / 0 | 3 | 3 | 0.31 | 176 | 0.76 | 0.57 |
| V2 v2 (hist.) | 5 | 0 / 0 / 1 / 0 / 4 / 0 | 4 | 0 | 0.28 | 391 | 0.71 | 0.72 |
| V3 v3 row | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.22 | 611 | 0.78 | 0.67 |
| V4 v4 objective | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.27 | 756 | 0.78 | 0.59 |
| V5 v5 task row | 5 | 0 / 0 / 5 / 0 / 0 / 0 | 5 | 5 | 0.28 | 762 | 0.79 | 0.58 |

### S1: QP and command

| config | QP Hz | full solve | fallback ticks | solve ms p50 / p99 | rows mean / max | obstacle slack max / active | jerk p50 / p99 | req−exec acc RMS |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 99.6 | 100 % | 0 | 2.87 / 11.48 | 23.6 / 27 | 8.02 / 42 % | 3.5 / 84 | 0.32 |
| V0 v0 bias | 99.9 | 100 % | 0 | 2.88 / 12.33 | 25.0 / 32 | 7.56 / 32 % | 9.2 / 139 | 0.53 |
| V1 v1 (hist.) | 97.2 | 100 % | 0 | 3.87 / 17.45 | 24.7 / 32 | 36.31 / 17 % | 10.8 / 282 | 0.66 |
| V2 v2 (hist.) | 87.3 | 100 % | 0 | 3.07 / 17.73 | 22.8 / 24 | 8.59 / 19 % | 11.0 / 257 | 0.68 |
| V3 v3 row | 99.7 | 100 % | 0 | 3.07 / 12.62 | 24.5 / 31 | 0.82 / 46 % | 6.8 / 159 | 0.43 |
| V4 v4 objective | 99.9 | 100 % | 0 | 2.88 / 13.43 | 24.6 / 32 | 1.71 / 46 % | 7.6 / 139 | 0.44 |
| V5 v5 task row | 99.7 | 100 % | 0 | 3.02 / 13.37 | 24.7 / 32 | 2.61 / 47 % | 6.9 / 144 | 0.43 |

### M1: safety (truth)

| config | min gap [m] | t < d_safe [s] | max viol [mm] | contacts | perception optimism max [m] | self-coll. min [m] | σ_min | q-limit margin [rad] | reflex |
|---|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.105 | 0.00 | 0.0 | 0 | 0.046 | 0.052 | 0.092 | 0.049 | PASS |
| V0 v0 bias | 0.097 | 0.22 | 2.9 | 0 | 0.053 | 0.038 | 0.081 | 0.049 | PASS |
| V1 v1 (hist.) | 0.130 | 0.00 | 0.0 | 0 | 0.044 | 0.029 | 0.055 | 0.048 | PASS |
| V2 v2 (hist.) | 0.165 | 0.00 | 0.0 | 0 | 0.037 | 0.028 | 0.049 | 0.045 | PASS |
| V3 v3 row | 0.077 | 0.61 | 22.9 | 0 | 0.053 | 0.043 | 0.077 | 0.049 | PASS |
| V4 v4 objective | 0.091 | 0.40 | 8.7 | 0 | 0.051 | 0.043 | 0.064 | 0.048 | PASS |
| V5 v5 task row | 0.101 | 0.00 | 0.0 | 0 | 0.048 | 0.037 | 0.052 | 0.049 | PASS |

### M1: task preservation

| config | contour RMS / max [m] | within 5 cm | on-path progress ratio | coverage | on-path laps | rejoin mean / max [s] | time-indexed RMS [m] |
|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 0.169 / 0.381 | 43 % | 0.44 | 100 % | 2.01 | 0.56 / 1.17 | 0.232 |
| V0 v0 bias | 0.168 / 0.372 | 36 % | 0.35 | 86 % | 1.63 | 1.09 / 2.17 | 0.232 |
| V1 v1 (hist.) | 0.314 / 0.811 | 13 % | 0.10 | 42 % | 0.47 | 5.07 / 11.79 | 0.434 |
| V2 v2 (hist.) | 0.626 / 1.032 | 6 % | 0.05 | 25 % | 0.23 | 22.24 / 22.24 | 0.699 |
| V3 v3 row | 0.168 / 0.382 | 41 % | 0.41 | 100 % | 1.91 | 0.95 / 2.84 | 0.231 |
| V4 v4 objective | 0.162 / 0.372 | 38 % | 0.38 | 86 % | 1.75 | 0.79 / 1.92 | 0.250 |
| V5 v5 task row | 0.191 / 0.568 | 35 % | 0.34 | 100 % | 1.58 | 0.65 / 1.29 | 0.256 |

### M1: circumvention (classifier + geometry)

| config | obstructing enc. | circ / stop / retreat / shortcut / unsafe / partial | passed (geometry) | of which base side | max depth toward base [m] | free arc skipped [°] | tangential share | encounter progress |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 3 | 2 | 0.37 | 458 | 0.66 | 0.59 |
| V0 v0 bias | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.36 | 52 | 0.61 | 0.54 |
| V1 v1 (hist.) | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 1 | 1 | 0.73 | 425 | 0.65 | 0.21 |
| V2 v2 (hist.) | 1 | 0 / 0 / 1 / 0 / 0 / 0 | 0 | 0 | 1.03 | 0 | 0.66 | 0.69 |
| V3 v3 row | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.37 | 197 | 0.66 | 0.67 |
| V4 v4 objective | 3 | 0 / 0 / 2 / 0 / 1 / 0 | 2 | 1 | 0.34 | 30 | 0.68 | 0.39 |
| V5 v5 task row | 3 | 0 / 0 / 3 / 0 / 0 / 0 | 2 | 1 | 0.33 | 203 | 0.68 | 0.54 |

### M1: QP and command

| config | QP Hz | full solve | fallback ticks | solve ms p50 / p99 | rows mean / max | obstacle slack max / active | jerk p50 / p99 | req−exec acc RMS |
|---|---|---|---|---|---|---|---|---|
| B (HOCBF only) | 99.7 | 100 % | 0 | 2.89 / 12.77 | 23.6 / 31 | 2.46 / 38 % | 5.6 / 130 | 0.42 |
| V0 v0 bias | 99.8 | 100 % | 0 | 2.96 / 11.97 | 24.0 / 32 | 0.70 / 45 % | 9.3 / 133 | 0.42 |
| V1 v1 (hist.) | 97.5 | 100 % | 0 | 3.86 / 16.06 | 24.7 / 32 | 0.54 / 44 % | 20.1 / 276 | 0.64 |
| V2 v2 (hist.) | 89.1 | 100 % | 0 | 3.00 / 14.41 | 26.0 / 34 | 2.76 / 26 % | 39.5 / 375 | 0.97 |
| V3 v3 row | 99.6 | 100 % | 0 | 3.04 / 13.05 | 23.6 / 31 | 1.05 / 45 % | 9.0 / 136 | 0.42 |
| V4 v4 objective | 99.5 | 100 % | 0 | 2.97 / 13.51 | 24.0 / 31 | 11.75 / 44 % | 10.3 / 156 | 0.52 |
| V5 v5 task row | 99.7 | 100 % | 0 | 3.09 / 13.20 | 23.7 / 32 | 0.63 / 43 % | 9.6 / 153 | 0.49 |

