# Who did what: baseline version (review on 2026-12-09)

Team-01 (IMU UAV). One section per member: what they built, what they present, the numbers to quote, and the questions they should be ready for. Timeline and live commands: [demo-2026-12-09.md](demo-2026-12-09.md). All numbers: [artifacts/results/summary.md](../../artifacts/results/summary.md) (data 0.3.0, interface 0.2.3). AI use is declared in [AI_USAGE.md](../../AI_USAGE.md); each member must be able to explain their part without it.

## Overview

| Member | Student ID | Role | Built | Presents (slot in the demo) |
|---|---|---|---|---|
| Dương Văn Kiên | 20233857 | Lead (A), results and demo (D) | interface spec, integration of B and C, evaluator fixes, `run_all`, results table and figures, logs | problem (0:00–0:45), results (3:15–4:30), next step (4:30–5:00) |
| Trần Trung Kiên | 20233859 | Data generator | `src/data_generator/`: synthetic flights, vibration and sensor models, 5 cases, levels L0–L2 | data (0:45–1:45) |
| Charles Husson | 20260147S | Task B | `src/algorithm/`: B0, B1, runner | baselines + live run (1:45–2:30) |
| Nguyễn Tiến Đạt | 20233836 | Task C | `src/evaluator/`: M0–M3, scorer, ranking check | metrics + live scoring (2:30–3:15) |

---

## Dương Văn Kiên: lead, integration, results

**Built**
- Interface specification `docs/interface.md` (0.2.3): data format, output format, B0/B1, metrics M0–M3, ranking rule; the M1 step order fix (LP80 on the whole error → cut 0.5 s → subtract mean).
- Integration: merged B and C, ran them end to end. Fixed 3 problems in the first version of the evaluator (commit 799baed): interface version 0.2.2 vs 0.2.3, LP80 not as specified, output paths not as in interface §3.
- `python -m src.run_all` (one command for the chain) and `src/evaluator/report.py` (table and figures in `artifacts/results/`).
- Logs, demo script, `GROUP_INFO.md`, `AI_USAGE.md`. Final check from a clean clone: data match the manifests, 56 tests pass, results reproduced byte for byte.

**Presents**
- Problem: spectrogram `artifacts/raw_check/fig1_spectrogram.png`. Vibration lines follow the motor speed and its harmonics; the filter must be causal and low-latency.
- Results: `fig_time.png`, `fig_psd.png`, `fig_cases.png`.
- Next step and the open point (M2 without rotation).

**Numbers to quote**
- B1 cuts vibration: M3 −8.8 to −9.7 dB on COMMON, about −16 dB per case on team data (−13.5 to −18.3 dB per dataset).
- But B1's M1 is higher than B0's almost everywhere (COMMON `line` 0.116 vs 0.084 °/s), because its lag (2.1–2.5 ms) costs more than the vibration it removes from the 0–80 Hz band.
- So M1 alone would reward doing nothing → ranking rule: M2 ≤ 3 ms and M3 ≤ M3 of B1.

**Be ready for**
- *Why is no method ranked yet?* On COMMON `hover` (and team `t3_vertical_osc`) the true gyro is exactly zero, so M2 cannot be measured; the rule for that case is the next interface change.
- *Why did you change the M1 order?* Filtering after the cut creates edge errors and inflated B0's M1 by 35–73 % on COMMON.

---

## Trần Trung Kiên: data generator

**Built** (`src/data_generator/`, tests `tests/test_flight_model.py`, `tests/test_generator.py`)
- `flight_model.py`: 8 maneuvers (4 tune, 4 eval) as smooth math functions (sums of sines inside a smooth start/stop envelope) → differential flatness gives attitude, body rates, thrust → X mixer gives the 4 motor speeds.
- `generator.py`: vibration from each motor (rotor frequency and harmonics, amplitude ∝ Ω²), broadband noise, 140 Hz frame resonance; BMI270 sensor model (noise, bias, on-chip low-pass, 16-bit quantization, range).
- `make_data.py`: 5 cases × 8 maneuvers = 40 file pairs in the UAV-IMU-COMMON format. `levels.py`: L0 → L1 → L2, one effect added per level.

**Presents** (0:45–1:45)
- Data sources: shared COMMON baseline (4 datasets) + our team data, fully synthetic (lecturer's requirement; NeuroBEM and INSANE only as references for ranges).
- The 5 cases (`docs/data-model.md`) and the levels (`data/levels/README.md`).

**Numbers to quote**
- Motor speed range 59–406 Hz over the maneuvers, so the vibration crosses the 140 Hz resonance.
- `medium_alias` at 1 kHz with no on-chip low-pass: vibration folds into the low band, M1 ≈ 4.8 °/s for both B0 and B1 (worst case).

**Be ready for**
- *How do you know the flights are physically consistent?* Integrating only gyro and accel gives back attitude (< 0.1°), velocity (< 2 mm/s) and position (< 5 mm); hover equilibrium; mixer round trip; roll sign (`tests/test_flight_model.py`).
- *Why do L2 and `medium` give the same M1?* `medium` adds only bias and quantization; M1 subtracts the mean, so the bias shows in M0, not M1.
- *Why synthetic?* Lecturer's requirement: data from math functions, with a baseline and step-by-step upgrades.

---

## Charles Husson: baselines and runner (task B)

**Built** (`src/algorithm/`, tests `tests/test_algorithm.py`, 11 tests)
- `baseline.py`: B0 (output = measurement) and B1 (2nd-order Butterworth low-pass, gyro 100 Hz, accel 50 Hz, causal `sosfilt`, state started at the first sample so there is no start-up jump; `fs` read from the data, 1 kHz for `medium_alias`).
- `run.py`: `python -m src.algorithm.run --method b0|b1 --data ... --out submissions/<name>`. Reads only `_input.npz`, writes `gyro_filt`, `acc_filt`, `meta` in the layout of interface §3.

**Presents** (1:45–2:30)
- B0 and B1 definitions; live run on the COMMON data (command in the demo script).

**Numbers to quote**
- B1 gyro delay 2.23 ms at 2 kHz (accel 4.5 ms); gains −3 dB at 100 Hz, −8 / −20 / −29 dB at 150 / 300 / 450 Hz.

**Be ready for**
- *How do you prove the filter is causal?* Test: changing the input after sample k never changes the output before k.
- *Why `sosfilt_zi(sos) * x[0]`?* The filter starts in steady state at the first value, so a constant signal passes unchanged and there is no start-up transient.
- *Does the algorithm see the truth?* No: the runner opens only `_input.npz`; a test puts an unreadable truth file next to the input and the run still works.

---

## Nguyễn Tiến Đạt: metrics and scoring (task C)

**Built** (`src/evaluator/metrics.py`, `score.py`, tests `tests/test_evaluator_metrics.py`, `tests/test_evaluator_score.py`)
- M0 mean error; M1 error RMS in 0–80 Hz; M2 delay (search 0–20 ms, parabolic refinement); M3 residual vibration power in 100 Hz – min(1000, 0.9·fs/2), in dB relative to the measurement.
- `score.py`: validity checks (shapes, NaN, `meta`, matching time base), the ranking check against a B1 recomputed from each input, CSV output.
- After integration (commit 799baed) LP80 follows interface §5 exactly: 4th-order Butterworth, zero-phase; the COMMON reference values are now reproduced.

**Presents** (2:30–3:15)
- The metrics and the order of the M1 steps (`docs/interface.md` §5); live scoring right after Husson's run.

**Numbers to quote**
- Reproduced reference values: gyro M1 `line` B0 / B1 0.0844 / 0.1163 °/s, `demo` 0.0844 / 0.5047 °/s; B1 M2 2.22–2.25 ms; B0 M3 = 0 dB.

**Be ready for**
- *Why is LP80 zero-phase when the filter must be causal?* LP80 is used only for scoring, never inside an algorithm; zero-phase means it adds no delay of its own, so M2 measures the filter under test.
- *How is M2 found?* Shift the filtered signal by 0–20 ms, keep the shift with the smallest RMS difference to the truth, refine between samples with a parabola through the three best points.
- *Known-answer tests:* a pure 3 ms delay gives M2 ≈ 3 ms; filtered = true gives M1 = 0; a constant offset shows in M0 but not M1.

---

## Before the review

- [ ] Everyone: `git checkout main && git pull`, read your section and the demo script.
- [ ] Presentation laptop: data present (`data/baseline/` copied, `python -m src.data_generator.make_data`), `python -m pytest -q` → 56 passed, the two live commands run.
- [ ] One timed rehearsal, each speaker within their slot.
