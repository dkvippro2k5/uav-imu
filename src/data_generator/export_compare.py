"""Export data for the page comparing simulated vibration (NeuroBEM + generator) with real vibration (INSANE).

    python -m src.data_generator.export_compare

Run first: make_data (Raw) and artifacts/insane_viewer/export_insane.py (exported INSANE data).
Only accel is compared (units are certainly m/s² in both sources); INSANE gyro units are not stated.
"""
import json
import sys

import numpy as np
from scipy import signal

from .download_clean import EVAL, TUNE
from .neurobem import load_flight
from .common_format import load_pair
from .generator import FS_OUT
from .paths import NOMINAL_CASES, ROOT, case_prefix

INSANE = ROOT / "artifacts" / "insane_viewer" / "data"
OUT = ROOT / "artifacts" / "compare_viewer" / "data"
BAND = 440.0  # Hz, near the LSM9DS1 Nyquist (~893 Hz) so both sides cover the same band
WIN = 2.0     # s, window matched by frequency


def vib_error(z, sos):
    """Vibration + noise of the simulated accel: meas − true, limited to 0–BAND Hz."""
    e = z["acc_meas"].astype(float) - z["acc_true"].astype(float)
    return signal.sosfiltfilt(sos, e, axis=0)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    sos = signal.butter(6, BAND, fs=FS_OUT, output="sos")
    flights = TUNE + EVAL
    raw = {c: {n: load_pair(case_prefix(c, n)) for n in flights} for c in NOMINAL_CASES}
    err = {c: {n: vib_error(raw[c][n], sos) for n in flights} for c in NOMINAL_CASES}

    # 1) RMS versus motor frequency: 1 s windows, binned by 10 Hz
    bins = np.arange(50, 450, 10)
    pts = {c: [[] for _ in bins] for c in NOMINAL_CASES}
    for n in flights:
        z = raw["medium"][n]
        t, fm = z["t"], z["motor_speed"].mean(1) / 2 / np.pi
        for s in np.arange(0.5, t[-1] - 1.5, 0.5):
            m = (t >= s) & (t < s + 1)
            f = fm[m].mean()
            k = np.searchsorted(bins, f, side="right") - 1
            if 0 <= k < len(bins):
                for c in NOMINAL_CASES:
                    e = err[c][n][m]
                    pts[c][k].append(float(np.sqrt(np.sum(e.var(0)))))
    curve = {c: [{"f": float(bins[k] + 5), "rms": float(np.median(v)), "n": len(v)}
                 for k, v in enumerate(pts[c]) if len(v) >= 3] for c in NOMINAL_CASES}

    # 2) Match each INSANE level with the NeuroBEM stretch whose motor frequency is closest and steadiest
    clean = {n: load_flight(n) for n in flights}
    idx = json.loads((INSANE / "index.json").read_text(encoding="utf-8"))
    levels = []
    for L in idx["levels"]:
        f1 = L["f1"]
        best = None
        for n in flights:
            fl = clean[n]
            fhz = fl.motor / 2 / np.pi
            w = int(WIN * 400)
            for i in range(200, len(fl.t) - w - 200, 100):
                seg = fhz[i:i + w]
                score = abs(seg.mean() - f1) + 0.5 * seg.std()
                if best is None or score < best[0]:
                    best = (score, n, fl.t[i], float(seg.mean()), float(seg.std()))
        _, n, ts, fmean, fspread = best
        D = json.loads((INSANE / f"{L['level']}.json").read_text(encoding="utf-8"))["sensors"]["lsm"]
        zi = D["zoom"]
        real_z = np.asarray(zi["x"][2]) if zi else np.array([])
        lv = {"level": L["level"], "rpm": L["rpm"], "f1": f1,
              "real": {"rms": float(np.sqrt(np.sum(np.square(D["std"][:3])))), "fs": D["fs"],
                       "psd_f": D["psd"]["f"], "psd_z": D["psd"]["p"][2],
                       "zoom_t": zi["t"] if zi else [], "zoom_z": np.round(real_z - real_z.mean(), 3).tolist()},
              "match": {"flight": n, "t0": round(float(ts), 2), "f_mean": round(fmean, 1), "f_spread": round(fspread, 1)},
              "syn": {}}
        for c in NOMINAL_CASES:
            z = raw[c][n]
            t = z["t"]
            m = (t >= ts) & (t < ts + WIN)
            e = err[c][n][m]
            f, p = signal.welch(e[:, 2] - e[:, 2].mean(), FS_OUT, nperseg=512)
            keep = f <= 450
            nz = int(0.5 * FS_OUT)
            zz = e[:nz, 2] - e[:nz, 2].mean()  # 0.5 s
            lv["syn"][c] = {"rms": float(np.sqrt(np.sum(e.var(0)))),
                            "psd_f": np.round(f[keep], 2).tolist(),
                            "psd_z": [float(f"{v:.3g}") for v in p[keep]],
                            "zoom_z": np.round(zz, 3).tolist()}
        levels.append(lv)
        print(L["level"], f"f1 {f1} Hz  matched {n} @ {ts:.1f}s  f {fmean:.0f}±{fspread:.0f} Hz",
              "real", round(lv["real"]["rms"], 2), "simulated", {c: round(lv["syn"][c]["rms"], 2) for c in NOMINAL_CASES})

    real_pts = [{"level": L["level"], "f1": L["f1"], "lsm": float(np.sqrt(np.sum(np.square(L["lsm"]["std"][:3])))),
                 "px4": float(np.sqrt(np.sum(np.square(L["px4"]["std"][:3]))))} for L in idx["levels"]]
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "compare.json").write_text(json.dumps({"band": BAND, "win": WIN, "syn_fs": FS_OUT, "curve": curve, "real": real_pts,
                                                  "levels": levels}, separators=(",", ":")), encoding="utf-8")
    print("wrote", OUT / "compare.json", f"{(OUT / 'compare.json').stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
