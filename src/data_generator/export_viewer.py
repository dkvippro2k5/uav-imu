"""Export compact data for the viewer page artifacts/data_viewer/ (one JSON file per segment).

    python -m src.data_generator.export_viewer

- ov:   Clean decimated to 100 Hz (position, speed, gyro °/s, accel m/s², motor frequency Hz)
- env:  min/max envelope of Raw over 20 ms frames, for each nominal case
- zoom: 1 s of Raw at the native rate around the strongest rotation
- psd:  x-axis PSD of Clean and Raw
"""
import json
import sys

import numpy as np
from scipy import signal

from .download_clean import EVAL, TUNE
from .neurobem import load_flight
from .common_format import load_pair
from .paths import NOMINAL_CASES, ROOT, case_prefix

OUT = ROOT / "artifacts" / "data_viewer" / "data"
DESC = {
    "2021-02-03-13-53-04_seg_2": "Circle",
    "2021-02-03-16-10-37_seg_3": "Linear oscillation",
    "2021-02-05-14-24-35_seg_2": "Vertical oscillation",
    "2021-02-18-17-28-35_seg_2": "CPC 2.75 TWR",
    "2021-02-18-16-53-35_seg_2": "Linear oscillation",
    "2021-02-18-17-03-20_seg_2": "Lemniscate",
    "2021-02-23-22-54-17_seg_1": "Ellipse",
    "2021-02-18-17-19-08_seg_2": "CPC 1.65 TWR",
}
ROLE = {"2021-02-18-16-53-35_seg_2": "main", "2021-02-18-17-03-20_seg_2": "gentle",
        "2021-02-23-22-54-17_seg_1": "aggressive"}
R2D = 180 / np.pi


def rnd(a, d):
    return np.round(np.asarray(a, dtype=float), d).tolist()


def envelope(x, n):
    m = len(x) // n * n
    b = x[:m].reshape(-1, n, x.shape[1])
    return b.min(1).T, b.max(1).T


def export(name):
    fl = load_flight(name)
    s = slice(None, None, 4)  # 400 Hz -> 100 Hz; Clean has almost no energy above 20 Hz
    speed = np.linalg.norm(fl.vel, axis=1)
    out = {
        "name": name, "desc": DESC[name], "role": ROLE.get(name, ""),
        "group": "tune" if name in TUNE else "eval",
        "ov": {"dt": 0.01, "pos": rnd(fl.pos[s].T, 2), "speed": rnd(speed[s], 2),
               "gyro": rnd(fl.gyro[s].T * R2D, 1), "acc": rnd(fl.acc[s].T, 2),
               "mot": rnd(fl.motor[s].T / 2 / np.pi, 0)},
        "env": {}, "zoom": {}, "psd": {},
    }
    raw = {c: load_pair(case_prefix(c, name)) for c in NOMINAL_CASES}
    ref = raw["medium"]
    # Zoom window: 1 s around the largest (smoothed) |gyro_true|.
    g = signal.savgol_filter(np.linalg.norm(ref["gyro_true"], axis=1), 801, 2)
    tg = ta = ref["t"]
    fs = ref["meta"]["fs"]
    nb = int(round(0.02 * fs))  # 20 ms frames
    tc = float(np.clip(tg[np.argmax(g)], 0.5, tg[-1] - 0.5))
    zg, za = np.abs(tg - tc) < 0.5, np.abs(ta - tc) < 0.5
    out["zoom"] = {"t0": round(float(tg[zg][0]), 5), "fs_gyro": fs, "fs_acc": fs,
                   "gyro_true": rnd(ref["gyro_true"][zg].T * R2D, 1),
                   "acc_true": rnd(ref["acc_true"][za].T, 2)}
    for c, z in raw.items():
        lo, hi = envelope(z["gyro_meas"] * R2D, nb)
        alo, ahi = envelope(z["acc_meas"], nb)
        out["env"][c] = {"dt": 0.02, "gyro": [rnd(lo, 0), rnd(hi, 0)], "acc": [rnd(alo, 1), rnd(ahi, 1)]}
        out["zoom"][c] = {"gyro": rnd(z["gyro_meas"][zg].T * R2D, 1), "acc": rnd(z["acc_meas"][za].T, 2)}
        f, p = signal.welch(z["gyro_meas"][:, 0] * R2D, fs, nperseg=2048)
        fa, pa = signal.welch(z["acc_meas"][:, 0], fs, nperseg=2048)
        out["psd"][c] = {"gyro": p.tolist(), "acc": pa.tolist()}
    f, p = signal.welch(ref["gyro_true"][:, 0] * R2D, fs, nperseg=2048)
    fa, pa = signal.welch(ref["acc_true"][:, 0], fs, nperseg=2048)
    out["psd"]["clean"] = {"gyro": p.tolist(), "acc": pa.tolist()}
    out["psd"]["f_gyro"], out["psd"]["f_acc"] = f.tolist(), fa.tolist()
    for k in ("clean", *NOMINAL_CASES):
        for sen in ("gyro", "acc"):
            out["psd"][k][sen] = [float(f"{v:.3g}") for v in out["psd"][k][sen]]
    summary = {"name": name, "desc": DESC[name], "role": ROLE.get(name, ""), "group": out["group"],
               "T": round(float(fl.t[-1]), 1), "vmax": round(float(speed.max()), 1),
               "wmax": round(float(np.abs(fl.gyro).max() * R2D)),
               "amax_g": round(float(np.linalg.norm(fl.acc, axis=1).max() / 9.81), 1),
               "f_lo": round(float(np.percentile(fl.motor, 1) / 2 / np.pi)),
               "f_hi": round(float(np.percentile(fl.motor, 99) / 2 / np.pi))}
    return out, summary


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    OUT.mkdir(parents=True, exist_ok=True)
    index = []
    for name in TUNE + EVAL:
        out, summ = export(name)
        p = OUT / f"{name}.json"
        p.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
        index.append(summ)
        print(name, f"{p.stat().st_size / 1e6:.2f} MB")
    (OUT / "index.json").write_text(json.dumps(index, ensure_ascii=False, separators=(",", ":")),
                                    encoding="utf-8")


if __name__ == "__main__":
    main()
