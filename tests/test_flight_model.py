"""Tests of the synthetic quadrotor flights (src/data_generator/flight_model.py).

Each test checks a property that does not come from the code under test: rigid-body kinematics (strapdown),
static equilibrium in hover, the mixer equations, and the sign convention of roll.
"""
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy import signal
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.data_generator.common_format import to_common
from src.data_generator.flight_model import (COMMON_TO_NEUROBEM, EVAL, FS_FLIGHT, MANEUVERS, TUNE, QuadParams,
                                             motor_speeds, synth_flight)
from src.data_generator.generator import FS_OUT, VIB, Config, SensorSpec, generate
from src.data_generator.neurobem import G

QUAD = QuadParams()


@pytest.fixture(scope="module")
def flights():
    return {n: synth_flight(n) for n in MANEUVERS}


def test_every_maneuver_is_flyable_and_covers_the_rpm_range(flights):
    """synth_flight raises if a motor leaves its limits; together the maneuvers must span a wide RPM range."""
    hz = np.concatenate([f.motor.ravel() for f in flights.values()]) / 2 / np.pi
    assert hz.min() < 70 and hz.max() > 380                 # wide range, crosses the 140 Hz resonance
    assert set(TUNE).isdisjoint(EVAL) and len(TUNE) == len(EVAL) == 4


@pytest.mark.parametrize("name", ["t1_circle", "e2_spin_climb", "e3_random"])
def test_strapdown_reproduces_attitude_velocity_and_position(flights, name):
    """Integrating only gyro and accel (plus the initial state) must give back quat, velocity and position."""
    f = flights[name]
    dt = 1 / FS_FLIGHT
    rot = Rotation.from_quat(f.quat)
    # attitude: q_{k+1} = q_k * exp(mean rate * dt)
    steps = Rotation.from_rotvec(0.5 * (f.gyro[1:] + f.gyro[:-1]) * dt)
    q = [rot[0]]
    for s in steps:
        q.append(q[-1] * s)
    err = (Rotation.concatenate(q).inv() * rot).magnitude()
    assert np.degrees(err.max()) < 0.1
    # translation: world acceleration = R f_body - g z_W, integrated twice (trapezoid)
    a_w = rot.apply(f.acc) - [0, 0, G]
    v_w = rot.apply(f.vel)
    v_int = v_w[0] + np.vstack([np.zeros(3), np.cumsum(0.5 * (a_w[1:] + a_w[:-1]) * dt, axis=0)])
    p_int = f.pos[0] + np.vstack([np.zeros(3), np.cumsum(0.5 * (v_int[1:] + v_int[:-1]) * dt, axis=0)])
    assert abs(v_int - v_w).max() < 2e-3
    assert abs(p_int - f.pos).max() < 5e-3


def test_hover_at_start(flights):
    """First 1 s: no rotation, specific force +g on z, each motor at sqrt(m g / 4 / kf_i)."""
    expect = np.sqrt(QUAD.mass * G / 4 / QUAD.kf)[COMMON_TO_NEUROBEM]
    for f in flights.values():
        h = f.t < 1.0
        assert abs(f.gyro[h]).max() < 1e-9
        assert np.allclose(f.acc[h], [0, 0, G], atol=1e-9)
        assert np.allclose(f.motor[h], expect, rtol=1e-9)
        assert len(set(np.round(expect, 6))) == 4       # per-motor thrust coefficients differ


def test_mixer_round_trip():
    """Forces kf_i * Omega_i^2 from the solved speeds give back the requested thrust and torques."""
    rng = np.random.default_rng(0)
    thrust = rng.uniform(5, 20, 50)
    torque = rng.uniform(-0.05, 0.05, (50, 3))
    omega, _ = motor_speeds(thrust, torque, QUAD)
    back = (QUAD.mixer() @ (QUAD.kf * omega ** 2).T).T
    assert np.allclose(back, np.column_stack([thrust, torque]), rtol=1e-9, atol=1e-12)


def test_roll_sign_and_motor_order_end_to_end(flights):
    """After to_common: positive roll acceleration needs more thrust on the LEFT motors (FL, RL in COMMON order)."""
    f = flights["e4_side_osc"]
    wide = SensorSpec(FS_OUT, 0, 0, 0, 1e3, None)
    out = generate(f, Config(VIB["none"], gyro=wide, acc=wide), "check")
    inp, truth, _ = to_common(out, f, "check", "eval")
    w_dot_x = np.gradient(truth["gyro_true"][:, 0], 1 / FS_OUT)
    F = QUAD.kf * inp["motor_speed"] ** 2                   # COMMON order FL, FR, RR, RL
    left_minus_right = F[:, 0] + F[:, 3] - F[:, 1] - F[:, 2]
    assert np.corrcoef(w_dot_x, left_minus_right)[0, 1] > 0.95


def test_true_motion_stays_below_the_vibration_band(flights):
    """Clean motion must not put energy where vibration lives: <= 1e-6 of the power above 30 Hz."""
    for f in flights.values():
        for x in (f.gyro, f.acc):
            fr, p = signal.welch(x, FS_FLIGHT, nperseg=4096, axis=0)
            assert p[fr > 30].sum() <= 1e-6 * p.sum(), f.name


# ---------- generator levels ----------
def test_levels_add_one_effect_each():
    from src.data_generator.levels import build
    name = "t3_vertical_osc"
    i0, t0, _ = build("L0_base", name)
    i1, t1, m1 = build("L1_motor_spread", name)
    i2, t2, _ = build("L2_broadband_resonance", name)
    hover = t0["t"] < 1.0
    hz0 = i0["motor_speed"][hover] / 2 / np.pi
    hz1 = i1["motor_speed"][hover] / 2 / np.pi
    assert np.ptp(hz0.mean(0)) < 1e-6 < 1.0 < np.ptp(hz1.mean(0))     # L0: same motors; L1: a few Hz apart
    assert np.array_equal(t1["gyro_true"], t2["gyro_true"])            # L1 -> L2 changes only the vibration
    assert np.allclose(t1["gyro_noise"], t2["gyro_noise"], atol=1e-12)
    assert np.sqrt(np.mean(t2["gyro_vib"] ** 2)) > np.sqrt(np.mean(t1["gyro_vib"] ** 2))
    for i, t in ((i0, t0), (i1, t1), (i2, t2)):                        # no bias, no quantization below L3
        assert np.array_equal(t["gyro_bias"], np.zeros_like(t["gyro_bias"]))
        assert len(np.unique(i["gyro_meas"][:2000, 0])) == 2000
    assert m1["level"] == "L1_motor_spread" and "no bias" in m1["noise_contains"]
