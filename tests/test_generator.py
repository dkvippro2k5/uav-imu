import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from scipy import signal

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.data_generator.common_format import NEUROBEM_TO_COMMON, load_pair, save_pair, to_common
from src.data_generator.generator import (ACC_BMI270, FS_OUT, GYRO_BMI270, VIB, Config, SensorSpec, VibSpec,
                                          generate, make_cases, sense)
from src.data_generator.neurobem import Flight

FS = 40.0  # range of the ideal sensor
FS_SIM = 12000.0


def ideal(odr=FS_OUT):
    return SensorSpec(odr, 0, 0, 0, FS, None)


def fake(hz0=200.0, hz1=None, T=10.0, w=0.0, quat=(0, 0, 0, 1.0), vel=(0, 0, 0), spread=(1, 1, 1, 1)):
    """Fake flight: RPM linear hz0 -> hz1 (times a spread factor for each NeuroBEM motor)."""
    t = np.arange(0, T + 1e-9, 1 / 400)
    f = np.linspace(hz0, hz0 if hz1 is None else hz1, len(t))
    z = np.zeros((len(t), 3))
    return Flight("fake", t, z + w * np.sin(2 * np.pi * 3 * t)[:, None], z + [0, 0, 9.81],
                  np.tile(quat, (len(t), 1)), z + vel, z,
                  2 * np.pi * f[:, None] * np.asarray(spread, float))


def peak_hz(x, fs, lo, hi):
    f, p = signal.periodogram(x - x.mean(), fs, window="hann")
    m = (f >= lo) & (f <= hi)
    return f[m][np.argmax(p[m])]


def test_no_disturbance_returns_truth():
    o = generate(fake(w=2.0), Config(VIB["none"], gyro=ideal(), acc=ideal()))
    for s in ("gyro", "acc"):
        assert abs(o[f"{s}_meas"] - o[f"{s}_true"]).max() <= FS / 32768 / 2 + 1e-12


@pytest.mark.parametrize("hz", [120.0, 200.0, 341.0])
def test_peaks_at_motor_orders(hz):
    o = generate(fake(hz), Config(VIB["medium"]))
    for k in (1, 2, 3):
        if k * hz < 0.45 * FS_OUT:  # higher orders would fold (aliasing has its own test)
            got = peak_hz(o["gyro_meas"][:, 0], FS_OUT, k * hz - 40, k * hz + 40)
            assert abs(got - k * hz) < 0.2


def test_amplitude_scales_with_speed_squared():
    cfg = Config(VibSpec(0.5, 0, orders=(1,), rel_amp=(1.0,)), gyro=ideal(), acc=ideal())
    lo, hi = (generate(fake(h), cfg)["gyro_vib"].std() for h in (100.0, 200.0))
    assert hi / lo == pytest.approx(4, rel=1e-3)


def test_chirp_follows_rpm():
    """Instantaneous frequency must equal f(t); sin(omega*t) instead of the integral would drift clearly."""
    cfg = Config(VibSpec(0.5, 0, orders=(1,), rel_amp=(1.0,)), gyro=ideal(), acc=ideal())
    o = generate(fake(100.0, 300.0, T=20), cfg)
    for tc in (5, 10, 15):
        m = abs(o["t_gyro"] - tc) < 0.1
        assert abs(peak_hz(o["gyro_meas"][m, 0], FS_OUT, 50, 800) - (100 + 10 * tc)) < 6


def test_aliasing_lands_where_predicted():
    o = generate(fake(341.0), make_cases()["medium_alias"])
    assert abs(peak_hz(o["gyro_meas"][:, 0], 1000, 5, 60) - 23) < 0.2  # |1000 - 3*341| = 23


@pytest.mark.parametrize("spec", [GYRO_BMI270, ACC_BMI270])
def test_noise_density_after_sensor(spec):
    spec = replace(spec, bias_max=0, bias_walk=0)
    y, _, _ = sense(np.zeros((int(FS_SIM) * 40, 3)), spec, FS_SIM, np.random.default_rng(0))
    f, p = signal.welch(y, spec.odr, nperseg=1024, axis=0)
    quant = (spec.full_scale / 32768) ** 2 / 12 / (spec.odr / 2)
    m = (f > 10) & (f < 200)
    # Noise above Nyquist leaks through the on-chip low-pass and folds back: sum |H|^2 over all spectral images.
    ny = FS_SIM / 2
    sos = signal.butter(spec.lpf_order, spec.lpf_hz, fs=FS_SIM, output="sos")
    k = np.arange(-int(ny // spec.odr), int(ny // spec.odr) + 1)[:, None] * spec.odr
    img = abs(f[m] + k)
    img = np.where(img <= ny, img, FS_SIM - img)
    gain = (abs(signal.sosfreqz(sos, worN=img.ravel(), fs=FS_SIM)[1]) ** 2).reshape(img.shape)
    gain = gain[abs(k[:, 0]) * 1.0 < ny].sum(0).mean()
    assert p[m].mean() == pytest.approx(spec.noise_density**2 * gain + quant, rel=0.03)


def test_saturation_is_flagged_and_clipped():
    cases = make_cases()
    o = generate(fake(340.0), cases["heavy_sat"])
    assert o["acc_sat_frac"] > 0.01
    assert generate(fake(200.0), cases["light"])["acc_sat_frac"] == 0


def test_bias_and_reproducibility():
    c = Config(VIB["light"])
    a, b = generate(fake(), c), generate(fake(), c)
    assert np.array_equal(a["gyro_meas"], b["gyro_meas"])
    assert not np.array_equal(a["gyro_meas"], generate(fake(), replace(c, seed=1))["gyro_meas"])
    assert abs(a["acc_bias"][0]).max() <= ACC_BMI270.bias_max * 1.01


def test_broadband_scales_with_speed_squared():
    cfg = Config(VibSpec(bb_gyro=0.5), gyro=ideal(), acc=ideal())
    lo, hi = (generate(fake(h, T=20), cfg)["gyro_vib"].std() for h in (100.0, 200.0))
    assert hi / lo == pytest.approx(4, rel=0.02)
    assert hi == pytest.approx(0.5, rel=0.05)  # RMS equals the declared value at ref_hz = 200


def test_frame_resonance_peak_in_broadband():
    cfg = Config(VibSpec(bb_gyro=0.5, res_gain=4.0), gyro=ideal(), acc=ideal())
    base = Config(VibSpec(bb_gyro=0.5), gyro=ideal(), acc=ideal())
    f, p = signal.welch(generate(fake(T=20), cfg)["gyro_vib"][:, 0], FS_OUT, nperseg=4096)
    _, p0 = signal.welch(generate(fake(T=20), base)["gyro_vib"][:, 0], FS_OUT, nperseg=4096)
    r = p / p0
    assert abs(f[np.argmax(r)] - 140) < 3
    assert r[np.argmin(abs(f - 140))] == pytest.approx(16, rel=0.25)  # amplitude x4 -> PSD x16
    assert r[(f > 500) & (f < 900)].mean() == pytest.approx(1, abs=0.1)


def test_frame_resonance_amplifies_harmonic_near_it():
    def amp(hz, g):
        v = VibSpec(0.5, 0, orders=(1,), rel_amp=(1.0,), res_gain=g)
        return generate(fake(hz), Config(v, gyro=ideal(), acc=ideal()))["gyro_vib"].std()
    assert amp(140.0, 4.0) / amp(140.0, 1.0) == pytest.approx(4, rel=0.03)
    assert amp(400.0, 4.0) / amp(400.0, 1.0) == pytest.approx(1, abs=0.1)


def test_non_integer_decimation_rejected():
    with pytest.raises(ValueError):
        generate(fake(T=1), Config(VIB["none"], gyro=ideal(1600.0)))  # 12000 / 1600 is not an integer


# ---------- UAV-IMU-COMMON format ----------
COMMON_INPUT = {"t", "gyro_meas", "acc_meas", "motor_speed", "meta"}
COMMON_TRUTH = {"t", "gyro_true", "acc_true", "gyro_vib", "acc_vib", "gyro_noise", "acc_noise",
                "p", "v", "q", "p_ref", "yaw_ref", "seg_id", "seg_names", "meta"}


def test_common_format_keys_shapes_and_invariant(tmp_path):
    fl = fake(200.0, T=3)
    out = generate(fl, make_cases()["heavy_sat"], "heavy_sat")
    save_pair(tmp_path / "x", *to_common(out, fl, "heavy_sat", "eval", "test"))
    I, T = np.load(tmp_path / "x_input.npz"), np.load(tmp_path / "x_truth.npz")
    assert set(I.files) == COMMON_INPUT                     # input file has only COMMON keys
    assert COMMON_TRUTH <= set(T.files)
    n = len(I["t"])
    assert np.allclose(np.diff(I["t"]), 1 / FS_OUT) and I["t"][0] == 0
    for k, shape in (("gyro_meas", (n, 3)), ("acc_meas", (n, 3)), ("motor_speed", (n, 4))):
        assert I[k].shape == shape and I[k].dtype == np.float64
    for s in ("gyro", "acc"):                               # always true, even with clipping
        assert np.allclose(I[f"{s}_meas"], T[f"{s}_true"] + T[f"{s}_vib"] + T[f"{s}_noise"], atol=1e-12)
    d = load_pair(tmp_path / "x")
    assert d["meta"]["fs"] == FS_OUT and d["meta"]["group"] == "eval" and d["meta"]["case"] == "heavy_sat"
    assert all(":" in n for n in T["seg_names"])            # "<index>:<type>" as in COMMON
    c = d["meta"]["common"]                                 # fields read by COMMON tools
    assert c["drone"]["hover_rotor_hz"] == pytest.approx(200, rel=1e-6)
    assert c["sensor_noise"]["gyro_density"] > 0 and c["sensor_noise"]["acc_density"] > 0


def test_common_format_motor_order_and_frames(tmp_path):
    # NeuroBEM: mot1 rear-right, mot2 front-right, mot3 rear-left, mot4 front-left
    yaw90 = (0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4))   # x, y, z, w
    fl = fake(100.0, T=2, quat=yaw90, vel=(1.0, 0, 0), spread=(1.1, 1.2, 1.3, 1.4))
    out = generate(fl, Config(VIB["none"], gyro=ideal(), acc=ideal()))
    inp, truth, _ = to_common(out, fl, "light", "tune")
    hz = inp["motor_speed"][0] / 2 / np.pi
    assert np.allclose(hz, [140, 120, 110, 130])            # COMMON: front-left, front-right, rear-right, rear-left
    assert NEUROBEM_TO_COMMON == [3, 1, 0, 2]
    assert np.allclose(truth["q"][0], [np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)])   # w, x, y, z
    assert np.allclose(truth["v"][0], [0, 1, 0], atol=1e-9)  # body velocity +x, yawed 90° -> world +y


def test_noise_field_is_only_noise_when_vibration_is_filtered(tmp_path):
    """*_vib must be the vibration as in meas: without bias/clipping, *_noise is about white-noise level."""
    fl = fake(200.0, T=3)
    cfg = Config(VIB["medium"], gyro=replace(GYRO_BMI270, bias_max=0, bias_walk=0),
                 acc=replace(ACC_BMI270, bias_max=0, bias_walk=0))
    inp, truth, meta = to_common(generate(fl, cfg, "medium"), fl, "medium", "tune")
    for s, spec in (("gyro", GYRO_BMI270), ("acc", ACC_BMI270)):
        sigma = spec.noise_density * np.sqrt(FS_OUT / 2)
        r = truth[f"{s}_noise"][int(0.1 * FS_OUT):]
        assert np.sqrt(np.mean(r ** 2)) < 1.5 * sigma, s     # before the fix: ~100 times
        assert np.sqrt(np.mean(truth[f"{s}_vib"] ** 2)) > 20 * sigma
