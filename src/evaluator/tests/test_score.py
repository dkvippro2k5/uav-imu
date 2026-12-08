import json

import numpy as np
import pytest

from src.evaluator.score import _score_one


def _write_dataset(tmp_path, interface_version="0.2.2"):
    n, fs = 3000, 1000.0
    t = np.arange(n) / fs
    x = np.column_stack([np.sin(2 * np.pi * 180 * t + phase) for phase in (0, .4, .8)])
    meta = json.dumps({"fs": fs, "seed": 1})
    common = {"t": t, "meta": meta}
    input_path = tmp_path / "case_input.npz"
    truth_path = tmp_path / "case_truth.npz"
    output_path = tmp_path / "case.npz"
    np.savez(input_path, **common, gyro_meas=x, acc_meas=x)
    np.savez(truth_path, **common, gyro_true=x, acc_true=x)
    out_meta = json.dumps({"team": "test", "method_name": "b0", "uses_rpm": False,
                           "interface_version": interface_version})
    np.savez(output_path, meta=out_meta, gyro_filt=x, acc_filt=x)
    return input_path, truth_path, output_path


def test_score_one_emits_both_sensors_and_axis_mean_errors(tmp_path):
    input_path, truth_path, output_path = _write_dataset(tmp_path)
    rows = _score_one(input_path, truth_path, output_path, tmp_path)
    assert [row["sensor"] for row in rows] == ["gyro", "acc"]
    assert all(row["M0_x"] == 0 and row["M0_y"] == 0 and row["M0_z"] == 0 for row in rows)


def test_score_one_rejects_unsupported_interface_version(tmp_path):
    input_path, truth_path, output_path = _write_dataset(tmp_path, "0.9.0")
    with pytest.raises(ValueError, match="unsupported interface_version"):
        _score_one(input_path, truth_path, output_path, tmp_path)
