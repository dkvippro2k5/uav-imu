"""Read one NeuroBEM flight segment (processed CSV, 400 Hz).

Conventions (checked on the data): body frame FLU (x forward, y left, z up); quaternion x,y,z,w
rotates body -> world; `acc` is specific force in the body frame (reads ~ +9.81 on z at rest);
`vel` in the body frame; `pos` in the world frame.
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .paths import CLEAN

G = 9.81


@dataclass
class Flight:
    name: str
    t: np.ndarray      # (N,) s, starting at 0
    gyro: np.ndarray   # (N,3) rad/s
    acc: np.ndarray    # (N,3) m/s^2, specific force
    quat: np.ndarray   # (N,4) x,y,z,w
    vel: np.ndarray    # (N,3) m/s, body frame
    pos: np.ndarray    # (N,3) m
    motor: np.ndarray  # (N,4) rad/s


def load_flight(name, folder=CLEAN):
    path = Path(folder) / f"{name}.csv"
    if not path.exists():
        raise FileNotFoundError(f"{path} not found, run: python -m src.data_generator.download_clean")
    with open(path) as f:
        cols = [c.strip() for c in f.readline().split(",")]
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    if np.isnan(d).any():
        raise ValueError(f"{name}: contains NaN")

    def get(prefix, suffixes):
        return d[:, [cols.index(f"{prefix} {s}") for s in suffixes]]

    t = d[:, cols.index("t")]
    if abs(np.diff(t) - 0.0025).max() > 1e-4:
        raise ValueError(f"{name}: time grid is not uniform 400 Hz")
    q = get("quat", "xyzw")
    return Flight(
        name=name, t=t - t[0], gyro=get("ang vel", "xyz"), acc=get("acc", "xyz"),
        quat=q / np.linalg.norm(q, axis=1, keepdims=True),
        vel=get("vel", "xyz"), pos=get("pos", "xyz"), motor=get("mot", "1234"),
    )
