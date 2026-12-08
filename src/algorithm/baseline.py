"""Baselines B0 and B1, exactly as defined in docs/interface.md §5.

    B0  no filtering: filt = meas
    B1  causal 2nd-order Butterworth low-pass, gyro fc = 100 Hz, accel fc = 50 Hz:
        scipy.signal.butter(2, fc, fs=fs, output="sos") + sosfilt, state initialised with
        sosfilt_zi(sos) * x[0], each axis filtered independently.

Both are fixed references: no parameter tuning, no information taken from the data (no PSD, no RPM).
fs always comes from the data (meta["fs"]): COMMON and most team data use 2 kHz, case medium_alias 1 kHz.
"""
import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi

B1_ORDER = 2
B1_FC_HZ = {"gyro": 100.0, "acc": 50.0}


def b0(x):
    """B0: return a copy of the measured signal, shape (N, 3)."""
    return np.array(x, dtype=float, copy=True)


def b1_lowpass(x, fc, fs):
    """B1 low-pass on x (N, 3): each column filtered on its own, filter state starting from x[0].

    Starting from x[0] (instead of zero) means a signal that is constant from the start passes unchanged,
    so there is no start-up transient. The filter is causal: y[n] depends on x[0..n] only.
    """
    x = np.asarray(x, dtype=float)
    if x.ndim != 2 or len(x) == 0:
        raise ValueError(f"expected a non-empty (N, axes) array, got shape {x.shape}")
    if not 0 < fc < fs / 2:
        raise ValueError(f"cut-off {fc} Hz must be between 0 and fs/2 = {fs / 2} Hz")
    sos = butter(B1_ORDER, fc, fs=fs, output="sos")
    zi = sosfilt_zi(sos)[:, :, None] * x[0]          # (sections, 2, axes): steady state for the first sample
    y, _ = sosfilt(sos, x, axis=0, zi=zi)
    return y


def run_b0(inp):
    return {"gyro_filt": b0(inp["gyro_meas"]), "acc_filt": b0(inp["acc_meas"])}


def run_b1(inp):
    fs = float(inp["meta"]["fs"])
    return {"gyro_filt": b1_lowpass(inp["gyro_meas"], B1_FC_HZ["gyro"], fs),
            "acc_filt": b1_lowpass(inp["acc_meas"], B1_FC_HZ["acc"], fs)}


# method key on the command line -> (method_name written in meta, uses_rpm, function)
METHODS = {
    "b0": ("B0", False, run_b0),
    "b1": ("B1", False, run_b1),
}
