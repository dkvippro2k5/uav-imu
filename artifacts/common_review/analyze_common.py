"""Analyse data from the common generator (UAV-IMU-COMMON repository) and compare with NeuroBEM and INSANE.

    python artifacts/common_review/analyze_common.py <data/baseline folder of the COMMON repository>

Reads <name>_input.npz and <name>_truth.npz (hover, line, circle, demo), the NeuroBEM Clean data of this repository,
and artifacts/compare_viewer/data/compare.json (simulated NeuroBEM RMS and measured INSANE RMS).
Writes artifacts/common_review/data/review.json and prints a summary table.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy import signal

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from src.data_generator.download_clean import EVAL, TUNE  # noqa: E402
from src.data_generator.neurobem import load_flight  # noqa: E402

NAMES = ["hover", "line", "circle", "demo", "edge_aggressive"]  # edge_aggressive: stress-test trajectory written by the team
OUT = ROOT / "artifacts" / "common_review" / "data"
R2D = 180 / np.pi
BAND = 440.0


def r(a, d):
    return np.round(np.asarray(a, float), d).tolist()


def g3(a):
    return [float(f"{v:.3g}") for v in np.asarray(a).ravel()]


def hist(x, edges):
    h, _ = np.histogram(x, edges)
    return (h / max(h.sum(), 1)).round(5).tolist()


def envelope(x, n):
    m = len(x) // n * n
    b = x[:m].reshape(-1, n, x.shape[1])
    return b.min(1).T, b.max(1).T


def analyze(src, name):
    I, T = np.load(src / f"{name}_input.npz"), np.load(src / f"{name}_truth.npz")
    meta = json.loads(str(I["meta"]))
    fs, t = meta["fs"], I["t"]
    hz = I["motor_speed"] / 2 / np.pi
    gt, at = T["gyro_true"], T["acc_true"]
    res = {"name": name, "hover_hz": meta["common"]["drone"]["hover_rotor_hz"], "fs": fs, "T": float(t[-1]), "version": meta["version"], "seed": meta["seed"]}
    # consistency
    res["check"] = {
        "sum_err_gyro": float(np.abs(I["gyro_meas"] - gt - T["gyro_vib"] - T["gyro_noise"]).max()),
        "sum_err_acc": float(np.abs(I["acc_meas"] - at - T["acc_vib"] - T["acc_noise"]).max()),
        "dt_jitter": float(np.ptp(np.diff(t))),
        "nan": bool(np.isnan(I["gyro_meas"]).any() or np.isnan(I["acc_meas"]).any()),
        "noise_sigma_gyro": r(T["gyro_noise"].std(0), 5), "noise_sigma_acc": r(T["acc_noise"].std(0), 4),
        "noise_mean_acc": r(T["acc_noise"].mean(0), 5),
        "acc_unique_frac": float(len(np.unique(I["acc_meas"][:, 2])) / len(t)),
        "max_harmonic_hz": float(3 * hz.max()), "nyquist": fs / 2,
        "acc_meas_max_g": float(np.abs(I["acc_meas"]).max() / 9.81),
        "gyro_meas_max_dps": float(np.abs(I["gyro_meas"]).max() * R2D),
        "motor_spread_hover_hz": float(np.median(np.ptp(hz[: int(fs)], axis=1))),
        "track_rms_mm": 1000 * meta["summary"]["tracking_err_rms_m"],
    }
    res["stats"] = {
        "motor_p": r(np.percentile(hz, [1, 50, 99]), 1), "motor_spread_p95": float(np.percentile(np.ptp(hz, axis=1), 95)),
        "dhz_dt_p99": float(np.percentile(np.abs(np.gradient(hz.mean(1), t)), 99)),
        "gyro_max_dps": float(np.abs(gt).max() * R2D), "acc_max_g": float(np.linalg.norm(at, axis=1).max() / 9.81),
        "speed_max": float(np.linalg.norm(T["v"], axis=1).max()),
        "vib_rms_gyro_dps": float(np.sqrt(np.sum(T["gyro_vib"].var(0))) * R2D),
        "vib_rms_acc": float(np.sqrt(np.sum(T["acc_vib"].var(0)))),
    }
    # RMS (vib + noise, 0–440 Hz) versus motor frequency, 1 s windows, for the shared chart
    sos = signal.butter(6, BAND, fs=fs, output="sos")
    e = signal.sosfiltfilt(sos, T["acc_vib"] + T["acc_noise"], axis=0)
    pts = []
    for s in np.arange(0.5, t[-1] - 1.5, 0.5):
        m = (t >= s) & (t < s + 1)
        pts.append([round(float(hz[m].mean()), 1), round(float(np.sqrt(np.sum(e[m].var(0)))), 3)])
    res["rms_pts"] = pts
    # display data: 100 Hz for the overview, 20 ms envelope for meas
    d = int(fs / 100)
    lo, hi = envelope(I["gyro_meas"] * R2D, int(fs / 50))
    alo, ahi = envelope(I["acc_meas"], int(fs / 50))
    res["ov"] = {"dt": 1 / 100, "p": r(T["p"][::d].T, 3), "gyro": r(gt[::d].T * R2D, 2), "acc": r(at[::d].T, 3),
                 "hz": r(hz[::d].T, 1), "seg": T["seg_id"][::d].astype(int).tolist(),
                 "seg_names": [str(s) for s in T["seg_names"]]}
    res["env"] = {"dt": 1 / 50, "gyro": [r(lo, 1), r(hi, 1)], "acc": [r(alo, 2), r(ahi, 2)]}
    # 0.5 s window around the largest |gyro_true| (hover: middle of the record)
    gn = signal.savgol_filter(np.linalg.norm(gt, axis=1), 401, 2)
    c = int(np.argmax(gn)) if gn.max() > 0.05 else len(t) // 2
    c = int(np.clip(c, fs // 4, len(t) - fs // 4 - 1))
    z = slice(c - int(fs // 4), c + int(fs // 4))
    res["zoom"] = {"t0": round(float(t[z][0]), 3), "fs": fs, "gyro_meas": r(I["gyro_meas"][z].T * R2D, 2),
                   "gyro_true": r(gt[z].T * R2D, 2), "acc_meas": r(I["acc_meas"][z].T, 3), "acc_true": r(at[z].T, 3),
                   "hz_mean": round(float(hz[z].mean()), 1)}
    f, p = signal.welch(I["acc_meas"][:, 2], fs, nperseg=2048)
    f, pg = signal.welch(I["gyro_meas"][:, 0] * R2D, fs, nperseg=2048)
    f, pt = signal.welch(gt[:, 0] * R2D, fs, nperseg=2048)
    res["psd"] = {"f": r(f, 2), "acc_meas_z": g3(p), "gyro_meas_x": g3(pg), "gyro_true_x": g3(pt)}
    return res, hz.ravel(), np.abs(gt).ravel() * R2D, np.linalg.norm(at, axis=1) / 9.81


def main(src):
    sys.stdout.reconfigure(encoding="utf-8")
    src = Path(src)
    out, hz_all, w_all, a_all = [], [], [], []
    for n in NAMES:
        res, hz, w, a = analyze(src, n)
        out.append(res)
        hz_all.append(hz); a_all.append(a)
        if n != "hover":  # 20 s of zeros would dominate the rotation-rate distribution
            w_all.append(w)
        c, s = res["check"], res["stats"]
        print(f"{n:7s} T {res['T']:5.1f}s  motor {s['motor_p']} Hz  spread95 {s['motor_spread_p95']:.1f}  "
              f"gyro max {s['gyro_max_dps']:.0f} dps  acc max {s['acc_max_g']:.2f} g  vib rms acc {s['vib_rms_acc']:.2f}  "
              f"sum_err {c['sum_err_acc']:.1e}  3*fmax {c['max_harmonic_hz']:.0f}/{c['nyquist']:.0f}  "
              f"acc max {c['acc_meas_max_g']:.2f} g  uniq {c['acc_unique_frac']:.3f}  track {c['track_rms_mm']:.1f} mm")
    # NeuroBEM: same statistics over 8 segments
    nb_hz, nb_w, nb_a, nb = [], [], [], []
    for n in TUNE + EVAL:
        fl = load_flight(n)
        h = fl.motor / 2 / np.pi
        nb_hz.append(h.ravel()); nb_w.append(np.abs(fl.gyro).ravel() * R2D); nb_a.append(np.linalg.norm(fl.acc, axis=1) / 9.81)
        hov = float(np.median(h[: 400]))  # the first 1 s of every segment is hover
        nb.append({"name": n, "hover_hz": round(hov, 1), "ratio_p": r(np.percentile(h, [1, 99]) / hov, 2), "motor_p": r(np.percentile(h, [1, 50, 99]), 1),
                   "motor_spread_p95": float(np.percentile(np.ptp(h, axis=1), 95)),
                   "dhz_dt_p99": float(np.percentile(np.abs(np.gradient(h.mean(1), fl.t)), 99)),
                   "gyro_max_dps": float(np.abs(fl.gyro).max() * R2D),
                   "acc_max_g": float(np.linalg.norm(fl.acc, axis=1).max() / 9.81),
                   "speed_max": float(np.linalg.norm(fl.vel, axis=1).max())})
    he, we, ae = np.arange(40, 460, 10), np.r_[0, np.geomspace(1, 1000, 31)], np.arange(0, 5.01, 0.1)
    dist = {"hz_edges": he.tolist(), "w_edges": r(we, 2), "a_edges": r(ae, 2),
            "common": {"hz": hist(np.concatenate(hz_all), he), "w": hist(np.concatenate(w_all), we), "a": hist(np.concatenate(a_all), ae)},
            "neurobem": {"hz": hist(np.concatenate(nb_hz), he), "w": hist(np.concatenate(nb_w), we), "a": hist(np.concatenate(nb_a), ae)}}
    cmp = json.loads((ROOT / "artifacts" / "compare_viewer" / "data" / "compare.json").read_text(encoding="utf-8"))
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "review.json").write_text(json.dumps({"datasets": out, "neurobem": nb, "dist": dist,
                                                 "ref_curve": cmp["curve"], "ref_real": cmp["real"]},
                                                separators=(",", ":")), encoding="utf-8")
    print("NeuroBEM motor p1/p99:", np.percentile(np.concatenate(nb_hz), [1, 99]).round(0),
          " COMMON:", np.percentile(np.concatenate(hz_all), [1, 99]).round(0))
    print("ghi", OUT / "review.json", f"{(OUT / 'review.json').stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main(sys.argv[1])
