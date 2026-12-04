# Dữ liệu baseline chung

Sinh bằng repo [UAV-IMU-COMMON](https://github.com/tktran05/UAV-IMU-COMMON), phiên bản **1.0.0** (commit `c470593`; dữ liệu giống hệt commit `d9c3fe4`). Mỗi quỹ đạo là một cặp `<tên>_input.npz` / `<tên>_truth.npz`, 2 kHz.

| Tên | Quỹ đạo | Thời lượng |
|---|---|---|
| `hover` | treo tại chỗ | 20 s |
| `line` | bay thẳng 10 m rồi quay về | 15 s |
| `circle` | vòng tròn bán kính 2 m, 3 vòng | 21,5 s |
| `demo` | 7 loại đoạn, từ nhẹ đến gắt | 44 s |

Sinh lại (chạy trong repo UAV-IMU-COMMON):

```text
git checkout c470593
for t in hover line circle demo; do
  python -m src.data_generator.generate --config configs/traj/$t.yaml --out <repo này>/data/baseline/$t
done
```

Nếu COMMON lên phiên bản mới (ví dụ đề xuất v1.1 trong `docs/proposals/`), dữ liệu ở đây phải sinh lại.
