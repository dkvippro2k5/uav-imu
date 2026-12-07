"""Export compact data from the INSANE "Vibration Analysis" set for the page artifacts/insane_viewer/.

    python -I export_insane.py <insane_vibration_analysis_sensor_data folder> <output folder>

Source: INSANE dataset, University of Klagenfurt (CNS), BSD-2 with conditions; academic use must cite it.
Uses only numpy/scipy, imports nothing from the data folder.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy import signal

LEVELS = {"v10": 3560, "v20": 5605, "v40": 9000, "v60": 11800, "v80": 14000, "v100": 15500}  # measured RPM, from the README
SENSORS = {"lsm": "lsm_imu", "px4": "px4_imu"}


def load(path):
    return np.loadtxt(path, delimiter=",", skiprows=1)


def chunks(t, gap):
    """Runs of consecutive indices with no gap > gap."""
    cut = np.where(np.diff(t) > gap)[0] + 1
    return np.split(np.arange(len(t)), cut)


def uniform(t, x, fs):
    """Linear interpolation onto a uniform fs grid within a run (fills 1–2 missing samples)."""
    tu = np.arange(t[0], t[-1], 1 / fs)
    return tu, np.stack([np.interp(tu, t, x[:, j]) for j in range(x.shape[1])], 1)


def welch_gapfree(t, x, fs, nper):
    """Welch averaged over runs, split at gaps > 3 sample steps, interpolated onto a uniform grid."""
    acc, n, f = None, 0, None
    for idx in chunks(t, 3 / fs):
        if len(idx) < nper:
            continue
        _, xu = uniform(t[idx], x[idx], fs)
        if len(xu) < nper:
            continue
        f, p = signal.welch(xu, fs, nperseg=nper, axis=0)
        k = len(xu) // (nper // 2)
        acc = p * k if acc is None else acc + p * k
        n += k
    if f is None:
        raise ValueError("no run long enough for a spectrum")
    return f, acc / n


def r(a, d):
    return np.round(np.asarray(a, float), d).tolist()


def g3(a):
    return [[float(f"{v:.3g}") for v in row] for row in np.asarray(a).T]


def main(src, out):
    sys.stdout.reconfigure(encoding="utf-8")
    src, out = Path(src), Path(out)
    out.mkdir(parents=True, exist_ok=True)
    index = []
    for lv, rpm_meas in LEVELS.items():
        rpm = load(src / lv / "px4_rpm.csv")
        t0, t1 = rpm[0, 0], rpm[-1, 0]
        a, b = t0 + 0.3 * (t1 - t0), t0 + 0.7 * (t1 - t0)  # steady stretch for statistics
        res = {"level": lv, "rpm": rpm_meas, "f1": round(rpm_meas / 60, 1),
               "rpm_norm": int(np.median(rpm[:, 1:])), "steady": [round(a - t0, 1), round(b - t0, 1)],
               "sensors": {}}
        summ = {"level": lv, "rpm": rpm_meas, "f1": res["f1"]}
        for key, fname in SENSORS.items():
            d = load(src / lv / f"{fname}.csv")
            t = d[:, 0] - t0
            fs = float(1 / np.median(np.diff(t)))
            gaps = int(np.sum(np.diff(t) > 3 / fs))
            x = d[:, 1:7]
            # 100 ms envelope over the whole record
            edges = np.arange(np.floor(t[0] * 10) / 10, t[-1] + 0.1, 0.1)
            bi = np.digitize(t, edges) - 1
            lo = np.full((len(edges) - 1, 6), np.nan); hi = lo.copy()
            for k in range(len(edges) - 1):
                m = bi == k
                if m.any():
                    lo[k], hi[k] = x[m].min(0), x[m].max(0)
            ok = ~np.isnan(lo[:, 0])
            # statistics and spectrum on the steady stretch
            m = (t > a - t0) & (t < b - t0)
            std = x[m].std(0)
            nper = 512 if key == "lsm" else 256
            f, p = welch_gapfree(t[m], x[m] - x[m].mean(0), fs, nper)
            # first 0.5 s window in the steady stretch with no gap > 3 sample steps (raw samples, no interpolation)
            tm, xm = t[m], x[m]
            zoom = None
            for idx in chunks(tm, 3 / fs):
                if tm[idx[-1]] - tm[idx[0]] >= 0.5:
                    z = idx[tm[idx] - tm[idx[0]] <= 0.5]
                    zoom = {"t": r(tm[z] - tm[z[0]], 5), "t0": round(float(tm[z[0]]), 3), "x": r(xm[z].T, 3)}
                    break
            pk = int(np.argmax(p[:, 2] * (f > 20)))
            res["sensors"][key] = {
                "fs": round(fs, 1), "n": int(len(t)), "gaps": gaps, "t_range": [round(float(t[0]), 1), round(float(t[-1]), 1)],
                "env": {"t0": round(float(edges[0]), 2), "dt": 0.1, "ok": ok.astype(int).tolist(),
                        "lo": r(np.nan_to_num(lo).T, 2), "hi": r(np.nan_to_num(hi).T, 2)},
                "mean": r(x[m].mean(0), 3), "std": r(std, 3),
                "psd": {"f": r(f, 2), "p": g3(p)}, "zoom": zoom, "peak_acc_z": round(float(f[pk]), 1),
            }
            summ[key] = {"fs": round(fs, 1), "std": r(std, 3), "peak_acc_z": round(float(f[pk]), 1), "gaps": gaps}
        (out / f"{lv}.json").write_text(json.dumps(res, separators=(",", ":")), encoding="utf-8")
        index.append(summ)
        print(lv, f"{(out / f'{lv}.json').stat().st_size / 1e6:.2f} MB", "LSM peak", summ["lsm"]["peak_acc_z"], "Hz")
    # log–log slope: LSM accel vibration RMS (3 axes pooled) versus RPM
    rp = np.array([s["rpm"] for s in index], float)
    rms = np.array([np.sqrt(np.sum(np.square(s["lsm"]["std"][:3]))) for s in index])
    k, c = np.polyfit(np.log(rp), np.log(rms), 1)
    (out / "index.json").write_text(json.dumps({"levels": index, "fit_lsm_acc": {"k": round(float(k), 2), "c": float(c)}},
                                               separators=(",", ":")), encoding="utf-8")
    print("RMS accel LSM ~ RPM^%.2f" % k)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
