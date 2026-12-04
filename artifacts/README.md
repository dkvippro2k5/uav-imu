# Artifacts

| Mục | Nội dung | Tạo bởi |
|---|---|---|
| `raw_check/` | hình phổ, PSD, chuỗi thời gian, aliasing của dữ liệu nhóm; `raw_summary.csv` | `make_data`, `plot_check` |
| `data_viewer/` | trang xem dữ liệu NeuroBEM: Clean và Raw, FFT | `export_viewer` |
| `insane_viewer/` | trang xem rung đo thật của tập INSANE | `insane_viewer/export_insane.py` |
| `compare_viewer/` | trang so sánh rung giả lập với rung thật | `export_compare` |
| `common_review/` | đánh giá generator chung UAV-IMU-COMMON; quỹ đạo thử giới hạn | `common_review/analyze_common.py` |
| `*.html` (thư mục gốc) | bản độc lập của các trang, nhấp đúp để mở | `build_standalone.py` |

Dữ liệu xuất cho trang và các file `*.html` độc lập không commit (chứa dữ liệu NeuroBEM, INSANE). Thư mục này không thay thế mã nguồn hay nhật ký làm việc.
