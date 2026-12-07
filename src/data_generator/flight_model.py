"""Synthetic quadrotor flights: the true motion is generated from analytic functions, not recorded data.

Each maneuver defines the position p(t) and yaw psi(t) as smooth analytic functions (sums of sines inside a
C4 envelope that holds a hover at the start and at the end). Everything else follows from quadrotor physics:

  1. attitude and collective thrust from differential flatness with linear rotor drag
     (Faessler, Franchi, Scaramuzza, RA-L 2018):  v_dot = -g z_W + c z_B - R D R^T v
  2. body rates and angular acceleration by differentiating the attitude on a fine grid
  3. body torques from the Euler equation  tau = J w_dot + w x J w
  4. the four motor speeds from the X-configuration mixer, each motor with its own thrust coefficient

The output is a Flight (same fields as a NeuroBEM segment), so generate() and to_common() are unchanged.
NeuroBEM and INSANE are used only as references for orders of magnitude, never as data.

Conventions: world frame z up; body frame FLU; quaternion x,y,z,w rotates body -> world; `acc` is the specific
force in the body frame (+9.81 on z in hover); `vel` in the body frame; `motor` in rad/s, in NeuroBEM column order
(mot1 rear-right, mot2 front-right, mot3 rear-left, mot4 front-left), which to_common() maps to the COMMON order.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from .neurobem import G, Flight

FS_FLIGHT = 1000.0   # Flight sample rate (generate() interpolates it to fs_sim)
OVERSAMPLE = 4       # attitude is differentiated at 4 kHz, then decimated


@dataclass(frozen=True)
class QuadParams:
    """ASSUMPTION: a generic 5-inch racing quadrotor; not identified on a real airframe."""
    mass: float = 0.75                          # kg
    inertia: tuple = (2.5e-3, 2.1e-3, 4.3e-3)   # kg m^2, diagonal, body x, y, z
    arm: float = 0.08                           # m, motor distance from the centre (X layout, 45 deg)
    hover_hz: float = 210.0                     # rotor speed in hover, sets the mean thrust coefficient
    kf_scale: tuple = (1.03, 0.98, 1.015, 0.975)  # per-motor thrust coefficient, COMMON order FL, FR, RR, RL
    yaw_ratio: float = 0.016                    # m, rotor drag torque / thrust
    spin: tuple = (1, -1, 1, -1)                # sign of each rotor's reaction torque on body z, COMMON order
    drag: tuple = (0.40, 0.40, 0.10)            # 1/s, linear rotor drag D = diag(dx, dy, dz)
    max_hz: float = 470.0                       # rotor speed limit
    min_hz: float = 40.0                        # below this the ESC would stop the motor

    @property
    def kf(self):
        """Thrust coefficients N/(rad/s)^2, COMMON order."""
        k0 = self.mass * G / 4 / (2 * np.pi * self.hover_hz) ** 2
        return k0 * np.asarray(self.kf_scale, float)

    def mixer(self):
        """Rows: collective thrust, roll, pitch, yaw torque; columns: motor forces in COMMON order."""
        d = self.arm / np.sqrt(2)
        x = np.array([d, d, -d, -d])    # FL, FR, RR, RL
        y = np.array([d, -d, -d, d])
        return np.vstack([np.ones(4), y, -x, self.yaw_ratio * np.asarray(self.spin, float)])


COMMON_TO_NEUROBEM = [2, 1, 3, 0]   # inverse of common_format.NEUROBEM_TO_COMMON = [3, 1, 0, 2]


# ---------------------------------------------------------------- analytic trajectory functions

def _smooth_step(t, t0, width):
    """C4 step from 0 to 1 on [t0, t0 + width] (degree-9 polynomial), with its 1st and 2nd derivatives."""
    u = np.clip((t - t0) / width, 0.0, 1.0)
    c = np.polynomial.Polynomial([0, 0, 0, 0, 0, 126, -420, 540, -315, 70])
    inside = (u > 0) & (u < 1)
    out = []
    for k in range(3):
        v = c.deriv(k)(u) / width ** k if k else c(u)
        out.append(np.where(inside, v, 0.0) if k else v)
    return np.array(out)


def _envelope(t, T, hold=1.5, ramp=2.5):
    """1 inside the maneuver, 0 during the hover at both ends; returns (value, 1st, 2nd derivative)."""
    a = _smooth_step(t, hold, ramp)
    s = _smooth_step(t, T - hold - ramp, ramp)
    b = np.array([1 - s[0], -s[1], -s[2]])
    return np.array([a[0] * b[0], a[1] * b[0] + a[0] * b[1], a[2] * b[0] + 2 * a[1] * b[1] + a[0] * b[2]])


def _sines(t, terms):
    """Sum of A sin(2 pi f t + phi): value, 1st and 2nd derivative."""
    out = np.zeros((3, len(t)))
    for A, f, phi in terms:
        w = 2 * np.pi * f
        s, c = np.sin(w * t + phi), np.cos(w * t + phi)
        out += [A * s, A * w * c, -A * w * w * s]
    return out


@dataclass(frozen=True)
class Maneuver:
    name: str
    group: str                  # "tune" or "eval"
    desc: str
    T: float                    # s
    x: tuple = ()               # sine terms (A [m], f [Hz], phase [rad]) for each axis
    y: tuple = ()
    z: tuple = ()
    yaw: tuple = ()             # sine terms in rad
    yaw_rate: float = 0.0       # rad/s, constant spin added inside the envelope

    def evaluate(self, t):
        """p, v, a (3, N) each, and yaw psi (N,), all inside the C4 envelope."""
        e = _envelope(t, self.T)
        pva = np.zeros((3, 3, len(t)))   # derivative order, axis, time
        for i, terms in enumerate((self.x, self.y, self.z)):
            q = _sines(t, terms)
            pva[:, i] = [e[0] * q[0], e[1] * q[0] + e[0] * q[1], e[2] * q[0] + 2 * e[1] * q[1] + e[0] * q[2]]
        on = _smooth_step(t, 1.5, 2.5)[0] * (1 - _smooth_step(t, self.T - 4.0, 2.5)[0])
        spin = self.yaw_rate * np.cumsum(on) * (t[1] - t[0])
        psi = e[0] * _sines(t, self.yaw)[0] + spin
        return pva[0], pva[1], pva[2], psi


def _multisine(seed, axes, peak_acc, fmin, fmax, n=5):
    """Random multisine per axis, scaled so that each axis reaches about `peak_acc` m/s^2."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(axes):
        f = np.sort(rng.uniform(fmin, fmax, n))
        a = rng.uniform(0.5, 1.0, n) / (2 * np.pi * f) ** 2      # equal-ish acceleration per tone
        a *= peak_acc / np.sum(a * (2 * np.pi * f) ** 2)
        out.append(tuple(zip(a, f, rng.uniform(0, 2 * np.pi, n))))
    return out


_rx, _ry, _rz = _multisine(11, 3, 9.6, 0.15, 1.2)
_ex, _ey, _ez = _multisine(23, 3, 8.4, 0.2, 1.5)

# Tune and eval maneuvers differ in shape and seed (the team owns this split). Amplitudes are the largest that
# keep every motor between about 50 Hz and 450 Hz: yaw torque is the tightest limit, so the fastest maneuvers move
# along one body axis only. Motor speeds over all maneuvers: about 59-406 Hz.
MANEUVERS = {m.name: m for m in [
    Maneuver("t1_circle", "tune", "horizontal circle, radius 2 m, 0.45 Hz, fixed heading", 30.0,
             x=((2.0, 0.45, np.pi / 2),), y=((2.0, 0.45, 0.0),)),
    Maneuver("t2_line_osc", "tune", "back-and-forth along x, 3.2 m at 0.5 Hz (thrust up to 4 g)", 30.0,
             x=((3.2, 0.5, 0.0),)),
    Maneuver("t3_vertical_osc", "tune", "up-and-down, 0.46 m at 0.7 Hz (thrust from near zero to 2 g)", 30.0,
             z=((0.46, 0.7, 0.0),)),
    Maneuver("t4_random", "tune", "random multisine in x, y, z and yaw (seed 11)", 40.0,
             x=_rx, y=_ry, z=tuple((a * 0.35, f, p) for a, f, p in _rz), yaw=((0.6, 0.15, 1.0), (0.3, 0.4, 2.0))),
    Maneuver("e1_lemniscate", "eval", "figure-eight, 1.8 m x 0.9 m at 0.3 Hz", 30.0,
             x=((1.8, 0.3, 0.0),), y=((0.9, 0.6, 0.0),)),
    Maneuver("e2_spin_climb", "eval", "yaw spin at 2 rad/s with vertical and sideways oscillation", 30.0,
             z=((0.27, 0.6, 0.0),), y=((0.72, 0.5, 0.0),), yaw_rate=2.0),
    Maneuver("e3_random", "eval", "random multisine in x, y, z and yaw (seed 23)", 40.0,
             x=_ex, y=_ey, z=tuple((a * 0.25, f, p) for a, f, p in _ez), yaw=((0.8, 0.2, 0.5),)),
    Maneuver("e4_side_osc", "eval", "sideways along y, 3.2 m at 0.5 Hz, with slow vertical motion", 30.0,
             y=((3.2, 0.5, 0.0),), z=((0.15, 0.35, 0.0),)),
]}
TUNE = [n for n, m in MANEUVERS.items() if m.group == "tune"]
EVAL = [n for n, m in MANEUVERS.items() if m.group == "eval"]


# ---------------------------------------------------------------- physics

def attitude(a, v, psi, drag):
    """Differential flatness with rotor drag: rotation matrices (N,3,3) body -> world, and specific thrust c."""
    zw = np.array([0.0, 0.0, 1.0])
    dx, dy, dz = drag
    alpha = a + G * zw + dx * v
    beta = a + G * zw + dy * v
    yc = np.stack([-np.sin(psi), np.cos(psi), np.zeros_like(psi)], axis=-1)
    xb = np.cross(yc, alpha)
    xb /= np.linalg.norm(xb, axis=-1, keepdims=True)
    yb = np.cross(beta, xb)
    yb /= np.linalg.norm(yb, axis=-1, keepdims=True)
    zb = np.cross(xb, yb)
    c = np.sum(zb * (a + G * zw + dz * v), axis=-1)
    return np.stack([xb, yb, zb], axis=-1), c


def body_rates(R, fs):
    """Body angular velocity from R(t) by central differences on SO(3)."""
    rel = Rotation.from_matrix(np.einsum("nji,njk->nik", R[:-2], R[2:]))   # R_{k-1}^T R_{k+1}
    w = rel.as_rotvec() * fs / 2
    return np.vstack([w[:1], w, w[-1:]])


def motor_speeds(thrust, torque, quad):
    """Solve the mixer for the four motor forces, then speeds (rad/s), COMMON order."""
    F = np.linalg.solve(quad.mixer(), np.vstack([thrust, torque.T])).T
    return np.sqrt(np.clip(F, 0, None) / quad.kf), F


def synth_flight(name, quad=QuadParams(), check=True):
    """Build the Flight of one maneuver. Raises ValueError if the motors cannot fly it."""
    m = MANEUVERS[name]
    fs = FS_FLIGHT * OVERSAMPLE
    t = np.arange(int(round(m.T * fs)) + 1) / fs
    p, v, a, psi = (x.T if x.ndim == 2 else x for x in m.evaluate(t))
    R, c = attitude(a, v, psi, quad.drag)
    w = body_rates(R, fs)
    w_dot = np.gradient(w, 1 / fs, axis=0)
    J = np.asarray(quad.inertia)
    torque = w_dot * J + np.cross(w, w * J)
    omega, F = motor_speeds(quad.mass * c, torque, quad)
    if check:
        hz = omega / 2 / np.pi
        if (F <= 0).any() or hz.min() < quad.min_hz or hz.max() > quad.max_hz:
            raise ValueError(f"{name}: not flyable, motor {hz.min():.0f}-{hz.max():.0f} Hz, "
                             f"limits {quad.min_hz:.0f}-{quad.max_hz:.0f} Hz")
    acc_body = np.einsum("nji,nj->ni", R, a + [0.0, 0.0, G])      # R^T (a + g z_W)
    k = slice(None, None, OVERSAMPLE)
    return Flight(name=name, t=t[k], gyro=w[k], acc=acc_body[k],
                  quat=Rotation.from_matrix(R[k]).as_quat(), vel=np.einsum("nji,nj->ni", R, v)[k],
                  pos=p[k], motor=omega[k][:, COMMON_TO_NEUROBEM])
