"""Generator levels: a baseline dataset and upgrades that each add one group of effects.

    python -m src.data_generator.levels

| Level | Adds                                                          | Where the data are                      |
|-------|---------------------------------------------------------------|-----------------------------------------|
| L0    | motion + RPM harmonics (amplitude ∝ Ω²) + white sensor noise   | data/levels/L0_base/                    |
| L1    | + motors that differ (per-motor thrust coefficient, ±3 %)     | data/levels/L1_motor_spread/            |
| L2    | + broadband vibration and 140 Hz frame resonance              | data/levels/L2_broadband_resonance/     |
| L3    | + real sensor: bias and drift, 16-bit quantization, range     | data/advanced/medium/   (existing case) |
| L4    | + edge cases: aliasing, saturation                            | data/advanced/medium_alias/, heavy_sat/ |

All levels use the medium vibration amplitude, the same 8 maneuvers and the same random streams, so two neighbouring
levels differ only by the effect that was added. White noise always passes the on-chip low-pass (751/740 Hz):
without it, decimation from 12 kHz would fold the whole simulated band and raise the noise floor about sqrt(6) times
above the datasheet density.

Writes data/levels/<level>/<maneuver>_input.npz and _truth.npz, and data/levels/MANIFEST.sha256.
data/advanced (data version 0.3.0) is not touched.
"""
import sys
from dataclasses import replace

import numpy as np

from .common_format import save_pair, to_common
from .flight_model import EVAL, MANEUVERS, TUNE, QuadParams, synth_flight
from .generator import ACC_BMI270, DEG, GYRO_BMI270, VIB, Config, VibSpec, generate
from .make_data import write_manifest
from .paths import LEVELS_DIR

IDEAL_GYRO = replace(GYRO_BMI270, bias_max=0.0, bias_walk=0.0, full_scale=np.inf)   # keeps noise density and low-pass
IDEAL_ACC = replace(ACC_BMI270, bias_max=0.0, bias_walk=0.0, full_scale=np.inf)
HARMONICS_ONLY = VibSpec(15 * DEG, 4.0)          # medium harmonic amplitude, no broadband, no resonance
SAME_MOTORS = QuadParams(kf_scale=(1.0, 1.0, 1.0, 1.0))

LEVELS = {
    "L0_base": (SAME_MOTORS, Config(HARMONICS_ONLY, gyro=IDEAL_GYRO, acc=IDEAL_ACC)),
    "L1_motor_spread": (QuadParams(), Config(HARMONICS_ONLY, gyro=IDEAL_GYRO, acc=IDEAL_ACC)),
    "L2_broadband_resonance": (QuadParams(), Config(VIB["medium"], gyro=IDEAL_GYRO, acc=IDEAL_ACC)),
}
NOISE_NOTE = ("residual meas - true - vib: white noise after the on-chip low-pass + low-pass lag on the true motion; "
              "no bias, no quantization, no range limit (generator level below L3)")


def build(level, name):
    """(input, truth, meta) of one maneuver at one level, in the COMMON format."""
    quad, cfg = LEVELS[level]
    fl = synth_flight(name, quad)
    out = generate(fl, cfg, level)
    inp, truth, meta = to_common(out, fl, level, MANEUVERS[name].group, MANEUVERS[name].desc)
    meta["level"] = level
    meta["noise_contains"] = NOISE_NOTE
    return inp, truth, meta


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    for level in LEVELS:
        for name in TUNE + EVAL:
            inp, truth, meta = build(level, name)
            save_pair(LEVELS_DIR / level / name, inp, truth, meta)
            vib = {s: np.degrees(np.sqrt(np.mean(truth[f"{s}_vib"] ** 2))) for s in ("gyro",)}
            print(f"{level:24s} {name:16s} gyro vib {vib['gyro']:6.2f} dps  "
                  f"noise {np.degrees(truth['gyro_noise'].std()):.3f} dps", flush=True)
    write_manifest(LEVELS_DIR)


if __name__ == "__main__":
    main()
