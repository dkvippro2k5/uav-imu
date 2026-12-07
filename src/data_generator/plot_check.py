"""Plot Raw check figures into artifacts/raw_check/ and measure whether spectral peaks track the RPM.

    python -m src.data_generator.plot_check [segment_name]
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from scipy import signal

from .download_clean import EVAL, TUNE
from .generator import make_cases
from .common_format import load_pair
from .generator import FS_OUT
from .paths import ARTIFACTS, case_prefix

RES = ARTIFACTS
SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
CLEAN, RAW = "#eb6834", "#2a78d6"
LEVELS = {"light": "#86b6ef", "medium": "#2a78d6", "heavy": "#104281"}
LABEL = {"light": "Light", "medium": "Medium", "heavy": "Heavy"}
BLUES = LinearSegmentedColormap.from_list("seq", ["#fcfcfb", "#cde2fb", "#86b6ef", "#3987e5",
                                                 "#1c5cab", "#0d366b"])
plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "font.family": "Segoe UI", "font.size": 10, "text.color": INK, "axes.labelcolor": INK2,
    "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": GRID, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
    "axes.spines.right": False, "axes.titlelocation": "left", "axes.titlesize": 11,
    "legend.frameon": False, "axes.axisbelow": True})


def load(case, name):
    """COMMON-format file pair; gyro and accel share t and motor_speed (COMMON motor order)."""
    d = load_pair(case_prefix(case, name))
    for s in ("gyro", "acc"):
        d[f"t_{s}"], d[f"motor_{s}"] = d["t"], d["motor_speed"]
    return d


def stft(x, fs, nper):
    f, t, s = signal.spectrogram(x, fs, nperseg=nper, noverlap=3 * nper // 4, window="hann")
    return f, t, s


def motor_hz(d, sensor, t):
    h = d[f"motor_{sensor}"] / 2 / np.pi
    return np.stack([np.interp(t, d[f"t_{sensor}"], h[:, m]) for m in range(4)], 1)


def fig_spectrogram(name):
    d = load("medium", name)
    f, t, s = stft(d["gyro_meas"][:, 0], FS_OUT, 1024)
    db = 10 * np.log10(s * np.degrees(1) ** 2 + 1e-12)
    h = motor_hz(d, "gyro", t)
    fig, ax = plt.subplots(2, 1, figsize=(10, 8), sharex=True, sharey=True, layout="constrained")
    for a in ax:
        im = a.pcolormesh(t, f, db, cmap=BLUES, vmin=-45, vmax=np.percentile(db, 99.9),
                          shading="auto", rasterized=True)
        a.set(ylim=(0, 1400), ylabel="Frequency (Hz)")
        a.grid(False)
    for k in (1, 2, 3):
        for m in range(4):
            ax[1].plot(t, k * h[:, m], color=CLEAN, lw=0.8)
        ax[1].annotate(f"order {k}", (t[-1], k * h[-1].mean()), xytext=(6, 0),
                       textcoords="offset points", va="center", color=INK, annotation_clip=False)
    res = make_cases()["medium"].vib.res_hz
    ax[1].axhline(res, color=INK, lw=1, ls=(0, (4, 3)))
    ax[1].annotate(f"frame resonance {res:.0f} Hz", (t[0], res), xytext=(4, -14),
                   textcoords="offset points", color=INK, fontsize=9,
                   bbox=dict(boxstyle="round,pad=0.2", fc=SURFACE, ec="none", alpha=0.9))
    ax[0].set_title("Gyro x, medium raw: three vibration bands, broadband floor and true motion at the bottom")
    ax[1].set_title("Same spectrogram, overlaid with 4 motor frequencies × orders 1, 2, 3 (orange, from columns mot 1–4)")
    ax[1].set_xlabel("Time (s)")
    fig.colorbar(im, ax=ax, label="PSD, dB re 1 (°/s)²/Hz", pad=0.06)
    fig.suptitle(f"Segment {name}", x=0.01, ha="left", color=INK2, fontsize=10)
    fig.savefig(RES / "fig1_spectrogram.png", dpi=140)
    plt.close(fig)


def fig_psd(name):
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.8), layout="constrained")
    for a, sensor, fs, scale, unit in ((ax[0], "gyro", int(FS_OUT), np.degrees(1), "(°/s)²/Hz"),
                                       (ax[1], "acc", int(FS_OUT), 1, "(m/s²)²/Hz")):
        for case in ("heavy", "medium", "light"):
            d = load(case, name)
            f, p = signal.welch(d[f"{sensor}_meas"][:, 0] * scale, fs, nperseg=2048)
            a.semilogy(f, p, color=LEVELS[case], lw=1.2, label=f"Raw, {LABEL[case].lower()} vibration")
        f, p = signal.welch(d[f"{sensor}_true"][:, 0] * scale, fs, nperseg=2048)
        a.semilogy(f, p, color=CLEAN, lw=1.6, label="Clean")
        a.set(xlabel="Frequency (Hz)", ylabel=f"PSD {unit}", xlim=(0, fs / 2),
              title=f"{'Gyro' if sensor == 'gyro' else 'Accel'} x")
        a.set_ylim(1e-7 if sensor == "gyro" else 1e-9, None)
    ax[0].legend(loc="upper right")
    fig.suptitle(f"Clean and raw PSD at three vibration levels, segment {name}", x=0.01, ha="left", fontsize=12)
    fig.savefig(RES / "fig2_psd.png", dpi=140)
    plt.close(fig)


def fig_time(name):
    d = load("medium", name)
    c = int(np.argmax(abs(signal.savgol_filter(d["gyro_true"][:, 0], 801, 2))))
    tc = d["t_gyro"][c]
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True, layout="constrained")
    for a, s, scale, unit in ((ax[0], "gyro", np.degrees(1), "°/s"), (ax[1], "acc", 1, "m/s²")):
        m = abs(d[f"t_{s}"] - tc) < 0.5
        a.plot(d[f"t_{s}"][m], d[f"{s}_meas"][m, 0] * scale, color=RAW, lw=0.6, label="Raw")
        a.plot(d[f"t_{s}"][m], d[f"{s}_true"][m, 0] * scale, color=CLEAN, lw=2, label="Clean")
        a.set(ylabel=unit, title=f"{'Gyro' if s == 'gyro' else 'Accel'} x, medium vibration")
    ax[0].legend(loc="upper right", ncols=2)
    ax[1].set_xlabel("Time (s)")
    fig.savefig(RES / "fig3_time.png", dpi=140)
    plt.close(fig)


def fig_alias(name):
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), layout="constrained")
    for a, case, fs, title in (
            (ax[0], "medium", int(FS_OUT), "2 kHz, with 751 Hz low-pass"),
            (ax[1], "medium_alias", 1000, "ODR 1 kHz, no low-pass: orders 2 and 3 fold below 500 Hz")):
        d = load(case, name)
        f, t, s = stft(d["gyro_meas"][:, 0], fs, 1024 if fs == FS_OUT else 320)
        db = 10 * np.log10(s * np.degrees(1) ** 2 + 1e-12)
        im = a.pcolormesh(t, f, db, cmap=BLUES, vmin=-45, vmax=15, shading="auto", rasterized=True)
        a.set(ylim=(0, 500), ylabel="Frequency (Hz)", title=title)
        a.grid(False)
    ax[1].set_xlabel("Time (s)")
    fig.colorbar(im, ax=ax, label="PSD, dB re 1 (°/s)²/Hz")
    fig.savefig(RES / "fig4_aliasing.png", dpi=140)
    plt.close(fig)


def check_tracking(name):
    """Offset between the measured spectral peak and the nearest motor frequency, per time frame."""
    d = load("medium", name)
    f, t, s = stft(d["gyro_meas"][:, 0], FS_OUT, 1024)
    h = motor_hz(d, "gyro", t)
    lo, hi = h.min(1) - 30, h.max(1) + 30
    err = []
    for j in range(len(t)):
        m = (f >= lo[j]) & (f <= hi[j])
        err.append(abs(h[j] - f[m][np.argmax(s[m, j])]).min())
    # Control: same measurement with time-reversed RPM, to make sure it does not always look good.
    hr = h[::-1]
    ctrl = []
    for j in range(len(t)):
        m = (f >= lo[j]) & (f <= hi[j])
        ctrl.append(abs(hr[j] - f[m][np.argmax(s[m, j])]).min())
    return np.median(err), np.percentile(err, 95), np.median(ctrl), f[1]


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    name = sys.argv[1] if len(sys.argv) > 1 else "2021-02-18-16-53-35_seg_2"
    assert set(LEVELS) <= set(make_cases())
    fig_spectrogram(name)
    fig_psd(name)
    fig_time(name)
    fig_alias(name)
    print("1st-order peak vs RPM (Hz): median | p95 | control with reversed RPM | frequency step")
    for n in TUNE + EVAL:
        print(n, "  ".join(f"{v:.2f}" for v in check_tracking(n)))
