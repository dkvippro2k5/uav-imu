"""Đường dẫn dữ liệu dùng chung, theo cấu trúc repo của DSP Challenge."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CLEAN = ROOT / "data" / "clean"            # NeuroBEM processed_data (tín hiệu sạch, đầu vào generator)
BASELINE = ROOT / "data" / "baseline"      # dữ liệu baseline chung: sinh bằng repo UAV-IMU-COMMON
ADVANCED = ROOT / "data" / "advanced"      # dữ liệu của nhóm, sinh từ NeuroBEM, cùng định dạng COMMON
ARTIFACTS = ROOT / "artifacts" / "raw_check"

NOMINAL_CASES = ("light", "medium", "heavy")      # ba mức rung
EDGE_CASES = ("medium_alias", "heavy_sat")          # aliasing, bão hòa
CASES = NOMINAL_CASES + EDGE_CASES


def case_dir(case):
    """Thư mục của một ca dữ liệu nhóm: data/advanced/<ca>/ chứa <đoạn bay>_input.npz và _truth.npz."""
    if case not in CASES:
        raise KeyError(f"ca không xác định: {case}")
    return ADVANCED / case


def case_prefix(case, flight):
    return case_dir(case) / flight
