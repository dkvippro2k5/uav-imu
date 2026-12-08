# Team data

Synthetic raw data from simulated quadrotor flights (analytic trajectories, differential flatness, X mixer), **in the same format as the shared baseline** (UAV-IMU-COMMON). Files: `<case>/<maneuver>_input.npz` and `_truth.npz`; 5 cases × 8 maneuvers (4 `tune`, 4 `eval`).

| Case | Content | fs |
|---|---|---|
| `light`, `medium`, `heavy` | three motor vibration levels, with broadband noise and a 140 Hz frame resonance | 2 kHz |
| `medium_alias` | medium vibration, 1 kHz sampling without the on-chip low-pass: aliasing | 1 kHz |
| `heavy_sat` | heavy vibration, accel range ±4 g: saturation | 2 kHz |

- `meta` adds `case`, `group` (`tune`/`eval`), `noise_contains`. The truth file adds `*_bias` and `*_vib_prefilter`.
- `*_vib` is the vibration after the on-chip low-pass (as it appears in `meas`); `*_noise` is white noise, bias, low-pass lag on the motion, quantization, saturation.
- Details: [docs/data-model.md](../../docs/data-model.md).
- Regenerate: `python -m src.data_generator.make_data`. Check: `sha256sum -c MANIFEST.sha256`.
- The copy uploaded to Drive (`Projects/Project-1/Team-01/`) includes this README and the manifest.
