"""Generate team data (from NeuroBEM) for every segment and every case, in the UAV-IMU-COMMON format.

    python -m src.data_generator.make_data

Writes data/advanced/<case>/<segment>_input.npz and _truth.npz, data/advanced/MANIFEST.sha256,
and the summary table artifacts/raw_check/raw_summary.csv.
"""
import csv
import hashlib
import sys

import numpy as np
from scipy import signal

from .common_format import load_pair, save_pair, to_common
from .download_clean import EVAL, TUNE
from .generator import generate, make_cases
from .neurobem import load_flight
from .paths import ADVANCED, ARTIFACTS, case_prefix

DESC = {
    "2021-02-03-13-53-04_seg_2": "circle", "2021-02-03-16-10-37_seg_3": "linear oscillation",
    "2021-02-05-14-24-35_seg_2": "vertical oscillation", "2021-02-18-17-28-35_seg_2": "CPC 2.75 TWR",
    "2021-02-18-16-53-35_seg_2": "linear oscillation", "2021-02-18-17-03-20_seg_2": "lemniscate",
    "2021-02-23-22-54-17_seg_1": "ellipse", "2021-02-18-17-19-08_seg_2": "CPC 1.65 TWR",
}


def inband_error(d, sensor, band=80.0):
    """Error in the 0-band Hz range, true bias removed: RMS (3 axes pooled) and per-axis mean.

    Zero-phase filtering is used because this is an offline measure, not a filter under test.
    """
    fs = d["meta"]["fs"]
    e = d[f"{sensor}_meas"] - d[f"{sensor}_true"] - d[f"{sensor}_bias"]
    e = signal.sosfiltfilt(signal.butter(4, band, fs=fs, output="sos"), e, axis=0)
    e = e[int(0.5 * fs):-int(0.5 * fs)]
    return np.sqrt(np.mean(e ** 2)), e.mean(0)


def write_manifest(root):
    """MANIFEST.sha256 in sha256sum format; check: cd <folder> && sha256sum -c MANIFEST.sha256"""
    lines = []
    for p in sorted(root.glob("*/*.npz")):
        h = hashlib.sha256(p.read_bytes()).hexdigest()
        lines.append(f"{h} *./{p.relative_to(root).as_posix()}\n")
    (root / "MANIFEST.sha256").write_text("".join(lines), encoding="ascii", newline="\n")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    rows = []
    for name in TUNE + EVAL:
        fl = load_flight(name)
        group = "tune" if name in TUNE else "eval"
        for case, cfg in make_cases().items():
            out = generate(fl, cfg, case)
            inp, truth, meta = to_common(out, fl, case, group, DESC.get(name, ""))
            save_pair(case_prefix(case, name), inp, truth, meta)
            d = load_pair(case_prefix(case, name))
            rms = {s: np.sqrt(np.mean((d[f"{s}_meas"] - d[f"{s}_true"]) ** 2)) for s in ("gyro", "acc")}
            gi, _ = inband_error(d, "gyro")
            ai, am = inband_error(d, "acc")
            rows.append({
                "flight": name, "group": group, "case": case, "fs": meta["fs"],
                "gyro_true_rms_dps": np.degrees(np.sqrt(np.mean(d["gyro_true"] ** 2))),
                "gyro_err_rms_dps": np.degrees(rms["gyro"]), "acc_err_rms_ms2": rms["acc"],
                "gyro_inband_rms_dps": np.degrees(gi), "acc_inband_rms_ms2": ai,
                "acc_mean_err_x": am[0], "acc_mean_err_y": am[1], "acc_mean_err_z": am[2],
                "acc_bias_x": d["acc_bias"][0, 0], "acc_sat_pct": 100 * out["acc_sat_frac"],
                "gyro_sat_pct": 100 * out["gyro_sat_frac"],
                "motor_hz_p1": np.percentile(d["motor_speed"], 1) / 2 / np.pi,
                "motor_hz_p99": np.percentile(d["motor_speed"], 99) / 2 / np.pi,
            })
            print(f"{name} {case:13s} gyro err {rows[-1]['gyro_err_rms_dps']:7.2f} dps  acc err {rms['acc']:6.2f} m/s2"
                  f"  | 0-80Hz: {np.degrees(gi):.3f} dps {ai:.3f} m/s2, mean z {am[2]:+.3f}"
                  f"  sat {rows[-1]['acc_sat_pct']:.2f}%", flush=True)
    write_manifest(ADVANCED)
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    with open(ARTIFACTS / "raw_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows({k: f"{v:.4g}" if isinstance(v, float) else v for k, v in r.items()} for r in rows)


if __name__ == "__main__":
    main()
