# Evaluator

Not yet. Will implement the metrics in [docs/interface.md §5](../../docs/interface.md):

- **Formulas and units:** M0 (mean error, per axis), M1 (error RMS in the 0–80 Hz band, °/s or m/s²), M2 (delay, ms), M3 (residual vibration, dB).
- **Validity:** output has the same length as the input, no NaN, and a correctly formatted `meta`.
- **Error handling:** a missing file or wrong shape gives a clear error and is not scored.
- **Command and sample results:** to be added once implemented.
