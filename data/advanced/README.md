# Dữ liệu của nhóm

Raw bán tổng hợp từ chuyến bay thật NeuroBEM, **cùng định dạng với baseline chung** (UAV-IMU-COMMON). File: `<ca>/<đoạn bay>_input.npz` và `_truth.npz`; 5 ca × 8 đoạn bay.

| Ca | Nội dung | fs |
|---|---|---|
| `light`, `medium`, `heavy` | ba mức rung động cơ, có nhiễu băng rộng và cộng hưởng khung 140 Hz | 2 kHz |
| `medium_alias` | rung vừa, lấy mẫu 1 kHz và bỏ low-pass của IMU: aliasing | 1 kHz |
| `heavy_sat` | rung nặng, thang accel ±4 g: bão hòa | 2 kHz |

- `meta` có thêm `case`, `group` (`tune`/`eval`), `noise_contains`. File truth có thêm `*_bias` và `*_vib_prefilter`.
- `*_vib` là rung đã qua low-pass của IMU (đúng như trong `meas`); `*_noise` là nhiễu trắng, bias, độ trễ low-pass trên chuyển động, lượng tử, bão hòa.
- Chi tiết: [docs/data-model.md](../../docs/data-model.md).
- Sinh lại: `python -m src.data_generator.make_data`. Kiểm: `sha256sum -c MANIFEST.sha256`.
- Bản tải lên Drive (`Projects/Project-1/Team-xx/`) kèm README này và manifest.
