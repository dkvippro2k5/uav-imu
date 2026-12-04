# Dữ liệu

Mọi bộ dữ liệu theo định dạng UAV-IMU-COMMON: cặp file `<tên>_input.npz` và `<tên>_truth.npz` (xem [docs/interface.md](../docs/interface.md)).

| Thư mục | Nội dung | Commit? |
|---|---|---|
| `clean/` | NeuroBEM `processed_data`, 8 đoạn bay (tín hiệu sạch, đầu vào generator của nhóm) | chỉ `README.md` |
| `baseline/` | baseline chung, sinh bằng repo UAV-IMU-COMMON v1.0.0 (hover, line, circle, demo) | chỉ `README.md` |
| `advanced/` | dữ liệu nhóm từ NeuroBEM: 5 ca × 8 đoạn bay | chỉ `README.md`, `MANIFEST.sha256` |
| `tests/` | dữ liệu kiểm thử | chỉ `README.md` |

Tải và sinh lại bằng các lệnh trong [docs/usage.md](../docs/usage.md). Không commit dữ liệu lớn khi chưa hỏi giảng viên.
