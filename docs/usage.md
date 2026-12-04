# Hướng dẫn sử dụng

Chạy mọi lệnh từ thư mục gốc của repo. Cần Python ≥ 3.10.

```text
pip install numpy scipy matplotlib pytest pyyaml
```

## Dữ liệu baseline chung (UAV-IMU-COMMON)

Sinh bằng repo chung, ghi thẳng vào `data/baseline/` của repo này:

```text
git clone https://github.com/tktran05/UAV-IMU-COMMON.git
cd UAV-IMU-COMMON
git checkout c470593                      # v1.0.0
pip install -r requirements.txt
for t in hover line circle demo; do
  python -m src.data_generator.generate --config configs/traj/$t.yaml --out <đường dẫn repo này>/data/baseline/$t
done
```

## Dữ liệu của nhóm (từ NeuroBEM)

```text
python -m src.data_generator.download_clean   # tải 8 đoạn Clean vào data/clean/ (~85 MB)
python -m src.data_generator.make_data        # sinh 5 ca × 8 đoạn vào data/advanced/ (~800 MB), manifest, bảng tóm tắt
python -m src.data_generator.plot_check       # hình kiểm tra trong artifacts/raw_check/
```

Kiểm dữ liệu khớp bản chung của nhóm:

```text
cd data/advanced && sha256sum -c MANIFEST.sha256
```

Đọc một bộ dữ liệu:

```python
from src.data_generator.common_format import load_pair
d = load_pair("data/advanced/medium/2021-02-18-16-53-35_seg_2")   # hoặc "data/baseline/demo"
fs, gyro = d["meta"]["fs"], d["gyro_meas"]
```

Công cụ của repo COMMON cũng đọc được dữ liệu nhóm, ví dụ:
`python -m src.data_generator.plot_signals --data <repo này>/data/advanced/medium/2021-02-18-16-53-35_seg_2`.

## Trang trực quan

```text
python -m src.data_generator.export_viewer    # dữ liệu cho trang NeuroBEM
python -m src.data_generator.export_compare   # dữ liệu cho trang so sánh với INSANE
python artifacts/build_standalone.py          # đóng gói artifacts/*.html, mở bằng nhấp đúp
```

## Chạy thuật toán và đánh giá

Chưa có. Lệnh dự kiến xem [interface.md §6](interface.md). Kiểm thử generator: `python -m pytest tests`.
