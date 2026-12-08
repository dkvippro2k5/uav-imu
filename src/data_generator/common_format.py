"""Write and read team data in the format of the common generator UAV-IMU-COMMON (v1.0.0).

Each dataset is a pair of files:
  <prefix>_input.npz : t, gyro_meas, acc_meas, motor_speed, meta     (the only file an algorithm may read)
  <prefix>_truth.npz : t, gyro_true, acc_true, gyro_vib, acc_vib, gyro_noise, acc_noise,
                       p, v, q, p_ref, yaw_ref, seg_id, seg_names, meta
                       + gyro_bias, acc_bias (extra team keys)

Conventions as in COMMON: body frame FLU, SI units, float64, q = [w, x, y, z] (body -> world), v in the world
frame, motor order 1 front-left, 2 front-right, 3 rear-right, 4 rear-left. Always true:
meas = true + vib + noise. Unlike COMMON: *_noise is everything else (white noise, bias, effect of the
on-chip low-pass, quantization, clipping); p_ref = p and a single segment (real flight, no reference trajectory).
"""
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, Slerp

FORMAT_VERSION = "1.0.0"  # COMMON format version the files follow
DATA_VERSION = "uav-imu-advanced 0.3.0"   # 0.3.0: synthetic flights replace NeuroBEM
# NeuroBEM: mot1 rear-right, mot2 front-right, mot3 rear-left, mot4 front-left -> COMMON order
NEUROBEM_TO_COMMON = [3, 1, 0, 2]
NOISE_NOTE = ("residual meas - true - vib: white noise + bias (constant + drift), both after the on-chip low-pass, "
              "+ low-pass lag on the true motion + 16-bit quantization + range clipping; "
              "*_vib is the vibration after the on-chip low-pass (pre-filter version: *_vib_prefilter)")


SYNTHETIC = {"source": "synthetic quadrotor model (src/data_generator/flight_model.py): analytic trajectory, "
                         "differential flatness with rotor drag, Euler equation, X mixer"}


def to_common(out, flight, case, group, desc="", trajectory=None):
    """Convert the result of generator.generate() into (input, truth, meta) in the COMMON format.

    `trajectory`: dict written to meta.trajectory (default: the synthetic flight model).
    """
    t = np.asarray(out["t_gyro"], float)
    if not np.array_equal(t, out["t_acc"]):
        raise ValueError("gyro and accel must share one time base to be written in the COMMON format")
    fs = float(round(1 / np.median(np.diff(t))))
    motor = np.asarray(out["motor_gyro"], float)[:, NEUROBEM_TO_COMMON]
    # true trajectory of the flight, interpolated to the sample instants
    rot = Rotation.from_quat(flight.quat)                      # Flight convention: x, y, z, w
    v_world = rot.apply(flight.vel)                            # Flight vel is in the body frame
    q = Slerp(flight.t, rot)(np.clip(t, flight.t[0], flight.t[-1]))
    qxyzw = q.as_quat()
    qwxyz = np.column_stack([qxyzw[:, 3], qxyzw[:, :3]])
    p = CubicSpline(flight.t, flight.pos)(t)
    v = CubicSpline(flight.t, v_world)(t)
    yaw = q.as_euler("ZYX")[:, 0]
    hover_hz = float(np.median(motor[t < 1.0]) / 2 / np.pi)  # every flight starts with a hover of at least 1 s

    inp = {"t": t, "gyro_meas": np.asarray(out["gyro_meas"], float), "acc_meas": np.asarray(out["acc_meas"], float),
           "motor_speed": motor}
    truth = {"t": t, "p": p, "v": v, "q": qwxyz, "p_ref": p, "yaw_ref": yaw,
             "seg_id": np.zeros(len(t), int), "seg_names": np.array([f"0:{desc or flight.name}"])}  # "<index>:<type>" as in COMMON
    for s in ("gyro", "acc"):
        true, vib = np.asarray(out[f"{s}_true"], float), np.asarray(out[f"{s}_vib"], float)
        truth[f"{s}_true"], truth[f"{s}_vib"] = true, vib
        truth[f"{s}_noise"] = inp[f"{s}_meas"] - true - vib
        truth[f"{s}_bias"] = np.asarray(out[f"{s}_bias"], float)
        truth[f"{s}_vib_prefilter"] = np.asarray(out[f"{s}_vib_prefilter"], float)
    gv, av = truth["gyro_vib"], truth["acc_vib"]
    meta = {
        "version": DATA_VERSION, "format_version": FORMAT_VERSION, "fs": fs, "seed": out["config"]["seed"],
        "name": f"{case}/{flight.name}", "case": case, "group": group,
        "frame": "body FLU (x forward, y left, z up)",
        "units": {"t": "s", "gyro": "rad/s", "acc": "m/s^2 (specific force, incl. gravity)", "motor_speed": "rad/s"},
        "trajectory": {**(trajectory or SYNTHETIC), "flight": flight.name, "description": desc},
        # same structure as COMMON's common.yaml for the fields COMMON tools read
        # (plot_signals, viewer): drone.hover_rotor_hz, sensor_noise.*_density
        "common": {"version": DATA_VERSION, "sampling": {"fs_hz": fs},
                   "drone": {"hover_rotor_hz": hover_hz, "airframe": "synthetic quadrotor (hover estimated from the first 1 s)"},
                   "vibration": out["config"]["vib"],
                   "sensor_noise": {"gyro_density": out["config"]["gyro"]["noise_density"],
                                    "acc_density": out["config"]["acc"]["noise_density"]},
                   "generator": out["config"]},
        "noise_contains": NOISE_NOTE,
        "summary": {"duration_s": float(t[-1]), "samples": len(t),
                    "motor_hz_min": float(motor.min() / 2 / np.pi), "motor_hz_max": float(motor.max() / 2 / np.pi),
                    "gyro_vib_rms": float(np.sqrt(np.mean(gv ** 2))), "acc_vib_rms": float(np.sqrt(np.mean(av ** 2))),
                    "gyro_sat_frac": out["gyro_sat_frac"], "acc_sat_frac": out["acc_sat_frac"]},
    }
    return inp, truth, meta


def save_pair(prefix, inp, truth, meta):
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    m = json.dumps(meta, default=float, ensure_ascii=False)
    np.savez_compressed(f"{prefix}_input.npz", meta=m, **inp)
    np.savez_compressed(f"{prefix}_truth.npz", meta=m, **truth)


def load_pair(prefix):
    """Read both files and return one dict (input + truth keys, meta decoded from JSON)."""
    prefix = Path(prefix)
    d = {}
    for part in ("truth", "input"):
        with np.load(f"{prefix}_{part}.npz") as z:
            d.update({k: z[k] for k in z.files})
    d["meta"] = json.loads(str(d["meta"]))
    return d
