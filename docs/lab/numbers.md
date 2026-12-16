# Numbers behind the lab flight plots

Made by `scripts/plot_lab_flights.py`; times in s, lengths in m.

## Setpoint stream while streaming

| try | stream from-to (bag s) | rate (Hz) | gaps > 0.3 s | longest gap (s) | gaps > 0.3 s in the whole bag | setpoints go on after the stream (s) | ended |
|---|---|---|---|---|---|---|---|
| 1 | 145.2-147.1 | 20.2 | 1 | 0.376 | 2 | 28.6 | setpoints_lost |
| 2 | 58.5-60.0 | 28.2 | 1 | 0.557 | 1 | 21.6 | setpoints_lost |
| 6 | 21.7-37.4 | 26.3 | 2 | 0.348 | 2 | 8.1 | DONE |
| 8 | 14.1-41.2 | 28.3 | 0 | 0.246 | 0 | 29.6 | DONE |
| 9 | 22.1-31.2 | 23.5 | 2 | 0.403 | 3 | 22.1 | setpoints_lost |
| 10 | 37.8-67.5 | 28.2 | 2 | 0.334 | 3 | 9.3 | DONE |
| 12 | 69.5-100.2 | 25.8 | 3 | 0.336 | 8 | 98.6 | DONE |

## Setpoint against mocap (3-D distance at each setpoint time, while streaming)

| try | drone | median (cm) | 95th pct (cm) | max (cm) | best lag (ms) | median at that lag (cm) | max at that lag (cm) |
|---|---|---|---|---|---|---|---|
| 1 | cf1 | 10.7 | 16.6 | 16.7 | 115 | 2.4 | 4.6 |
| 2 | cf1 | 5.6 | 15.8 | 16.1 | 140 | 3.4 | 7.0 |
| 6 | cf1 | 7.9 | 17.1 | 22.9 | 140 | 3.7 | 13.3 |
| 8 | cf1 | 5.1 | 14.8 | 18.4 | 105 | 3.1 | 11.7 |
| 8 | cf2 | 5.8 | 13.8 | 16.3 | 160 | 2.4 | 10.4 |
| 9 | cf1 | 6.8 | 15.4 | 21.7 | 175 | 2.4 | 7.8 |
| 9 | cf2 | 5.4 | 13.4 | 17.6 | 235 | 1.6 | 14.5 |
| 9 | cf3 | 3.4 | 13.0 | 18.8 | 120 | 2.4 | 7.6 |
| 10 | cf1 | 4.2 | 15.0 | 20.2 | 145 | 2.7 | 8.7 |
| 10 | cf2 | 4.6 | 15.3 | 20.8 | 140 | 2.9 | 8.1 |
| 10 | cf3 | 4.8 | 15.2 | 16.4 | 135 | 2.6 | 8.4 |
| 12 | cf1 | 4.2 | 21.4 | 27.8 | 145 | 2.6 | 12.4 |
| 12 | cf2 | 3.8 | 19.0 | 24.9 | 165 | 2.7 | 8.9 |
| 12 | cf3 | 7.3 | 21.1 | 28.0 | 170 | 5.0 | 14.0 |

## Requirement margins of the tries that reached DONE

| try | level | lowest flying height (m), absolute / above the pad | closest pair (m) | window miss, out / back (cm) | hold (s) | goal distance at the end of the hold (cm) | landing offset from home (cm) |
|---|---|---|---|---|---|---|---|
| 6 | 1 | 0.583 / 0.507 | - | cf1: 2.8 / 3.4 | 2.6 | 2.7 | cf1 2.7 |
| 8 | 2 | 0.561 / 0.486 | cf1-cf2 0.214 | cf1: 1.6 / 1.3, cf2: 0.8 / 2.1 | 2.7 | 2.1 | cf1 3.4, cf2 2.4 |
| 10 | 3 | 0.552 / 0.479 | cf1-cf2 0.195, cf1-cf3 0.211, cf2-cf3 0.244 | cf1: 0.7 / 1.9, cf2: 1.6 / 2.7, cf3: 1.1 / 0.5 | 2.6 | 2.1 | cf1 1.4, cf2 3.2, cf3 8.5 |
| 12 | 3 | 0.563 / 0.487 | cf1-cf2 0.196, cf1-cf3 0.214, cf2-cf3 0.175 | cf1: 1.5 / 0.9, cf2: 2.3 / 3.5, cf3: 1.3 / 2.2 | 3.0 | 1.5 | cf1 1.5, cf2 1.6, cf3 8.6 |
