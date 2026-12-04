# Generator dữ liệu của nhóm

Sinh dữ liệu từ chuyến bay thật NeuroBEM, ghi theo định dạng UAV-IMU-COMMON. Baseline chung được sinh bằng repo COMMON, không phải ở đây.

| File | Vai trò |
|---|---|
| `download_clean.py` | tải 8 đoạn bay NeuroBEM vào `data/clean/` (HTTP Range, chỉ lấy phần cần trong zip) |
| `neurobem.py` | đọc CSV NeuroBEM, kiểm lưới thời gian, quy ước hệ trục |
| `generator.py` | mô hình rung (hài theo RPM, băng rộng, cộng hưởng), mô hình cảm biến BMI270 ở 2 kHz, định nghĩa các ca |
| `common_format.py` | chuyển sang định dạng COMMON (thứ tự động cơ, quaternion, vận tốc hệ quán tính), ghi/đọc cặp `_input`/`_truth` |
| `make_data.py` | sinh mọi ca vào `data/advanced/`, ghi `MANIFEST.sha256` và bảng tóm tắt |
| `plot_check.py` | hình kiểm tra và đo độ bám RPM, lưu ở `artifacts/raw_check/` |
| `export_viewer.py`, `export_compare.py` | xuất dữ liệu cho các trang trực quan trong `artifacts/` |
| `paths.py` | đường dẫn và danh sách ca |

- **Cấu hình:** `Config`, `VibSpec`, `SensorSpec` trong `generator.py`; `make_cases()` liệt kê các ca.
- **Seed:** cố định (`airframe_seed = 7`, `seed = 0`), nên sinh lại cho đúng cùng file.
- **Lệnh chạy:** xem [docs/usage.md](../../docs/usage.md). **Kiểm thử:** `python -m pytest tests` (18 test, gồm kiểm định dạng COMMON).
