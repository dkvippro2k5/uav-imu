# Proposal: UAV-IMU-COMMON v1.1.0

**To:** maintainer of [UAV-IMU-COMMON](https://github.com/tktran05/UAV-IMU-COMMON) · **Base:** v1.0.0, commit `d9c3fe4` (also applies cleanly to `c470593`, which changed documentation only) · **From:** UAV IMU team

v1.0.0 is a sound baseline: the physics tests pass, data are reproducible, and the vibration follows the rotor speed with amplitude ∝ Ω², which matches real measurements (INSANE dataset, University of Klagenfurt: RMS ∝ RPM^1.92). We propose two small changes so the baseline does not make every filter look better than it would on a real vehicle, plus four documentation notes.

## 1. Motors are not identical (code change)

**Problem.** In v1.0.0 the four motors spin at exactly 150.0 Hz at hover. Their vibration adds up to a single, constant sinusoid per harmonic. A fixed notch at 150/300/450 Hz removes it completely, so the hover part of the baseline cannot tell a good filter from a trivial one. Real motors and propellers always differ slightly, which produces several close spectral lines and beating.

**Change.** Two fixed per-motor lists in `configs/common.yaml` (airframe properties, not seed-dependent):

```yaml
drone:
  motor_kf_scale: [1.03, 0.98, 1.015, 0.975]   # thrust coefficient spread (~±3 %)
vibration:
  motor_amp_scale: [1.0, 1.25, 0.8, 1.1]       # per-motor imbalance
```

The mixer uses each motor's own thrust coefficient (`w_i = sqrt(T_i / kf_i)`, as an ESC calibration would), so the vehicle still hovers with zero tracking error while the motors spin a few Hz apart. Both keys are optional; without them the code behaves exactly as v1.0.0.

**Evidence** (`hover.yaml`, seed 1; measured with [evidence.py](evidence.py)):

| Metric | v1.0.0 | v1.1.0 |
|---|---|---|
| Speed of the 4 motors at hover | 150.0–150.0 Hz | 147.8–151.9 Hz |
| Accelerometer vibration RMS, 1 s windows (min–max) | 2.72–2.72 m/s² | 3.09–4.07 m/s² |
| Spectral lines between 140 and 160 Hz | 1 | 4 |
| Vibration left after a fixed notch at 150/300/450 Hz (Q 30) | 0.0 % | 56.4 % |

Hover tracking error stays at 3·10⁻¹⁶ m.

## 2. A manoeuvring trajectory in the baseline set (new file only)

The four sample trajectories keep the rotor speed at 0.91–1.19 × hover (137–179 Hz, p1–p99), so a filter is never tested on fast rotor-speed changes. The generator itself can do much more. [maneuver.yaml](maneuver.yaml) (climb, descent, fast lateral move, tight circle, yaw spin, figure-eight, 28 s) gives:

- rotor speed 94.5–202.6 Hz (0.63–1.35 × hover), well clear of idle (~53 Hz) and maximum (~237 Hz), so no motor saturation;
- peak tilt 46.5°, peak speed 4.7 m/s, tracking error 21 mm RMS;
- passes the feasibility check.

## 3. Documentation notes (`docs/data-model.md`, section 5)

- **Vibration level.** At ~150 Hz, accelerometer vibration RMS is 2.6–3.6 m/s² (0–440 Hz band); a real hard-mounted LSM9DS1 at 150 Hz reads 7.6 m/s² (INSANE). Different airframe, so this is a plausibility check, not a calibration target.
- **Ideal sensor apart from white noise:** no bias or bias drift, no on-chip low-pass, no quantization, no range limit, perfectly uniform sampling.
- **`motor_speed` is exact:** no telemetry delay, noise or dropouts.
- **Flight envelope:** rotor speed is capped at √(thrust_to_weight) = 1.58 × hover; descents with downward acceleration above ~0.9 g are rejected by the feasibility check.

## 4. Impact

- Bumps `version` to **1.1.0**. Every dataset changes (the motor speeds and vibration differ), so all teams must regenerate their baseline data.
- One self-test is updated: `test_vibration_peaks_at_rotor_harmonics` now checks that harmonic k lies within k × [slowest, fastest] motor hover speed instead of exactly 150/300/450 Hz. The open-loop tests use each motor's own hover speed. All 9 tests pass.
- Interface (file format and keys) is unchanged.

## Reproduce the evidence

From the repository root, on v1.0.0:

```bash
python3 -m src.data_generator.generate --config configs/traj/hover.yaml --out before/hover
git apply common-v1.1.patch
python3 -m src.data_generator.generate --config configs/traj/hover.yaml --out after/hover
python3 -m src.data_generator.generate --config configs/traj/maneuver.yaml --out after/maneuver
python3 evidence.py before after
```

## Apply

```bash
git apply common-v1.1.patch          # from the repository root, on d9c3fe4 or c470593
python3 -m src.data_generator.tests.test_physics
python3 -m src.data_generator.generate --config configs/traj/maneuver.yaml
```

Files: [common-v1.1.patch](common-v1.1.patch) (code, config, tests, new trajectory), [maneuver.yaml](maneuver.yaml), [evidence.py](evidence.py).
