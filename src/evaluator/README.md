# IMU result scoring

The evaluator compares each filter output with the matching ground-truth file. The filter must read only the `_input.npz`; the evaluator uses `_truth.npz` after filtering to score the result.

```bash
python -m src.evaluator.score --submission submissions/team-xx --data data
```

The submission tree mirrors the dataset tree, with `_input.npz` removed from the dataset name and `.npz` added. For example, `data/baseline/line_input.npz` maps to `submissions/team-xx/baseline/line.npz`; nested case/maneuver files preserve their directories. The default CSV is `artifacts/results/scores.csv`; use `--out path/to/results.csv` to choose another location.

Each submission NPZ must contain `gyro_filt`, `acc_filt`, and JSON `meta` with `team`, `method_name`, `uses_rpm`, and `interface_version`. Input and truth files must contain matching `t` vectors and valid `meta` JSON. Invalid or missing dataset files are reported as “NOT SCORED” and recorded in the CSV with an error.

## Metrics

- **M0:** signed mean error per axis, after dropping 0.5 s at each end. The CSV has `M0_x`, `M0_y`, and `M0_z`; `M0` is their mean.
- **M1:** subtract truth, apply a 4th-order zero-phase 80 Hz Butterworth low-pass (`sosfiltfilt`) to the whole error, drop 0.5 s at each end, remove each axis's residual mean, then pool RMS across axes. Gyro is reported in °/s; accelerometer in m/s².
- **M2:** delay from 0 to 20 ms that minimizes pooled three-axis RMS between LP80(filtered)(t) and LP80(truth)(t − τ), with parabolic refinement. Positive means the filter output lags truth.
- **M3:** Welch power in 100 Hz to `min(1000 Hz, 0.9 × fs/2)`, pooled across three axes and reported as `10 log10(filtered power / measured-input power)`. Thus B0 is 0 dB and more negative means less power remains in the band.

The evaluator recreates the fixed B1 Butterworth reference from each measured input. A method passes the baseline ranking gate only when its **gyro** M2 is at most 3 ms and its **gyro** M3 is no greater than B1's on every baseline dataset. The `BASELINE_AVERAGE` CSV row reports mean gyro M1 and this all-dataset gate. Compare that mean across methods to rank them. Accelerometer metrics are reported but do not affect ranking.

## Sanity checks

```bash
python -m pytest src/evaluator/tests
```

The tests check B0 M2/M3, zero M1 for a perfect output, recovery of a known pure delay, edge trimming, and the expected M0/M1 behavior for a constant offset.

For a COMMON baseline run, the plan's reference checks are: B0 M3 = 0 dB and M2 = 0 ms; gyro B1 M2 ≈ 2.23 ms and M3 ≈ −9 dB. The plan lists gyro M1 targets of 0.084 / 0.116 °/s for B0 / B1 on `line`, and 0.084 / 0.505 °/s on `demo`. Recompute these values with the documented 4th-order zero-phase LP80 before presenting results; the listed targets may reflect the previous evaluator implementation.
