"""Evidence for the UAV-IMU-COMMON v1.1 proposal: compare hover data before and after the patch,
and report the rotor-speed range of maneuver.yaml.

    python evidence.py <before folder> <after folder>

<before> holds hover_input.npz / hover_truth.npz generated with v1.0.0;
<after> holds the same files generated with the patch applied, plus maneuver_input.npz.
"""
import sys
from pathlib import Path

import numpy as np
from scipy import signal


def hover_stats(d):
    I, T = np.load(d / "hover_input.npz"), np.load(d / "hover_truth.npz")
    fs = 2000.0
    hz = I["motor_speed"] / 2 / np.pi
    vib = T["acc_vib"]
    w = int(fs)
    rms = np.array([np.sqrt(np.sum(vib[i:i + w].var(0))) for i in range(0, len(vib) - w, w)])
    # spectral lines near 150 Hz: peaks in 140-160 Hz above 1/10 of the largest (amplitude)
    f, p = signal.periodogram(vib[:, 2], fs, window="hann")
    m = (f > 140) & (f < 160)
    a = np.sqrt(p[m])
    pk, _ = signal.find_peaks(a, height=0.1 * a.max())
    # fixed notch filters at 150/300/450 Hz (Q = 30), causal
    y = vib.copy()
    for f0 in (150, 300, 450):
        b, a2 = signal.iirnotch(f0, 30, fs)
        y = signal.lfilter(b, a2, y, axis=0)
    s = int(0.5 * fs)
    resid = np.sqrt(np.sum(y[s:].var(0))) / np.sqrt(np.sum(vib[s:].var(0)))
    return {"rng": (hz[0].min(), hz[0].max()), "rms_min": rms.min(), "rms_max": rms.max(),
            "lines": len(pk), "notch_resid_pct": 100 * resid}


def main(before, after):
    a, b = hover_stats(Path(before)), hover_stats(Path(after))
    print("| Metric (hover.yaml) | v1.0.0 | v1.1.0 |\n|---|---|---|")
    print(f"| Speed of the 4 motors at hover | {a['rng'][0]:.1f}-{a['rng'][1]:.1f} Hz | {b['rng'][0]:.1f}-{b['rng'][1]:.1f} Hz |")
    print(f"| Accelerometer vibration RMS, 1 s windows (min-max) | {a['rms_min']:.2f}-{a['rms_max']:.2f} m/s^2 | {b['rms_min']:.2f}-{b['rms_max']:.2f} m/s^2 |")
    print(f"| Spectral lines between 140 and 160 Hz | {a['lines']} | {b['lines']} |")
    print(f"| Vibration left after a fixed notch at 150/300/450 Hz (Q 30) | {a['notch_resid_pct']:.1f} % | {b['notch_resid_pct']:.1f} % |")
    M = np.load(Path(after) / "maneuver_input.npz")
    hz = M["motor_speed"] / 2 / np.pi
    print(f"\nmaneuver.yaml: rotor speed {hz.min():.1f}-{hz.max():.1f} Hz (p1-p99 {np.percentile(hz, 1):.1f}-{np.percentile(hz, 99):.1f}), "
          f"= {hz.min() / 150:.2f}-{hz.max() / 150:.2f} x 150 Hz")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
