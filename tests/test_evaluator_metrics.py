"""Tests of the scoring metrics (src/evaluator/metrics.py) against interface 0.2.3 §5."""
import sys
from pathlib import Path

import numpy as np
from scipy import signal

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.evaluator.metrics import compute_m0, compute_m1, compute_m2, compute_m3, lowpass_error


def test_b0_m2_zero_and_m3_zero():
    fs = 2000.0
    t = np.arange(8000) / fs
    x = np.column_stack([np.sin(2 * np.pi * 7 * t + phase) for phase in (0, .4, .8)])
    assert compute_m2(x, x, fs)["value"] == 0.0
    assert compute_m3(x, x, fs)["value"] == 0.0


def test_filtered_equal_truth_has_zero_m1():
    fs = 2000.0
    t = np.arange(6000) / fs
    x = np.column_stack([np.sin(2 * np.pi * 4 * t + phase) for phase in (0, .4, .8)])
    assert compute_m1(x, x, fs)["value"] == 0.0


def test_m2_recovers_known_pure_delay():
    fs = 2000.0
    t = np.arange(12000) / fs
    truth = np.column_stack([np.sin(2 * np.pi * 9 * t + phase) for phase in (0, .7, 1.4)])
    delay_samples = 6  # 3 ms
    delayed = np.vstack([np.repeat(truth[:1], delay_samples, axis=0), truth[:-delay_samples]])
    assert abs(compute_m2(delayed, truth, fs)["value"] - 3.0) < 0.15


def test_constant_offset_affects_m0_but_not_m1():
    fs = 2000.0
    t = np.arange(6000) / fs
    truth = np.column_stack([np.sin(2 * np.pi * 4 * t + phase) for phase in (0, .4, .8)])
    offset = np.array([.2, -.1, .3])
    shifted = truth + offset
    m0 = compute_m0(shifted, truth, fs)
    assert np.allclose(m0["per_axis"], offset)
    assert np.isclose(m0["value"], np.mean(offset))
    assert compute_m1(shifted, truth, fs)["value"] < 1e-10


def test_m1_discards_both_edges_after_filtering():
    fs = 1000.0
    truth = np.zeros((3000, 3))
    filtered = truth.copy()
    filtered[0, 0] = 100.0
    filtered[-1, 1] = 100.0
    assert compute_m1(filtered, truth, fs)["value"] < 1e-12



def test_lp80_is_the_zero_phase_4th_order_butterworth_of_the_interface():
    """Interface §5 written out literally; zero-phase: an in-band sine comes out with no delay."""
    fs = 2000.0
    x = np.random.default_rng(0).standard_normal((4000, 3))
    ref = signal.sosfiltfilt(signal.butter(4, 80, fs=fs, output="sos"), x, axis=0)
    np.testing.assert_allclose(lowpass_error(x, fs), ref, rtol=0, atol=1e-12)
    t = np.arange(8000) / fs
    s = np.sin(2 * np.pi * 10 * t)[:, None] * np.ones(3)
    mid = slice(2000, -2000)
    np.testing.assert_allclose(lowpass_error(s, fs)[mid], s[mid], atol=2e-3)


def test_m2_of_a_known_filter_delay():
    """A causal 2nd-order Butterworth at 100 Hz delays slow motion by ~2.23 ms (interface §5 sanity value)."""
    fs = 2000.0
    t = np.arange(20000) / fs
    truth = np.column_stack([np.sin(2 * np.pi * f * t) for f in (0.7, 1.9, 3.1)])
    sos = signal.butter(2, 100, fs=fs, output="sos")
    filtered = signal.sosfilt(sos, truth, axis=0, zi=signal.sosfilt_zi(sos)[:, :, None] * truth[0])[0]
    assert abs(compute_m2(filtered, truth, fs)["value"] - 2.23) < 0.05
