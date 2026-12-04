# Evaluator

Chưa có. Sẽ cài đặt các chỉ tiêu ở [docs/interface.md §7](../../docs/interface.md):

- **Công thức và đơn vị:** M0 (sai số trung bình, từng trục), M1 (RMS sai số trong dải 0–80 Hz, °/s hoặc m/s²), M2 (độ trễ, ms), M3 (rung còn lại, dB).
- **Điều kiện hợp lệ:** đầu ra cùng độ dài với đầu vào, không NaN, có `meta` đúng định dạng.
- **Xử lý lỗi:** file thiếu hoặc sai kích thước thì báo lỗi rõ ràng, không chấm.
- **Lệnh chạy và kết quả mẫu:** sẽ bổ sung khi cài đặt xong.
