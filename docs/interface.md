# Đặc tả giao diện: UAV IMU Vibration Suppression

**Phiên bản giao diện 0.2.1 (dự thảo).** Bản tiếng Anh: [interface.en.md](interface.en.md); khi hai bản khác nhau, bản tiếng Việt là bản gốc. Mục ghi **[đề xuất]** chưa thống nhất với các nhóm.

## 1. Bài toán

Rung động cơ và cánh quạt làm bẩn tín hiệu gyro và accel của UAV. Cần bộ lọc **nhân quả, trễ thấp** để triệt rung mà giữ được chuyển động thật.

```
Dữ liệu IMU đo được (_input.npz) ──► [thuật toán] ──► tín hiệu đã lọc ──► so với tín hiệu sạch (_truth.npz)
```

## 2. Dữ liệu đầu vào

Mọi dữ liệu dùng **định dạng của generator chung [UAV-IMU-COMMON](https://github.com/tktran05/UAV-IMU-COMMON)**, phiên bản 1.0.0 (commit `c470593`; dữ liệu giống hệt commit `d9c3fe4`). Mỗi bộ dữ liệu là một cặp file `<tên>_input.npz` và `<tên>_truth.npz`.

| Nguồn | Thư mục | Sinh bằng |
|---|---|---|
| **Baseline chung** (mọi nhóm) | `data/baseline/<tên>_*.npz` | repo UAV-IMU-COMMON, mô phỏng bay 6 bậc tự do |
| **Dữ liệu của nhóm** | `data/advanced/<ca>/<đoạn bay>_*.npz` | repo này, từ chuyến bay thật NeuroBEM; xem [data-model.md](data-model.md) |

**Quy ước** (giống COMMON): đơn vị SI; hệ thân FLU (x trước, y trái, z lên); IMU đặt tại trọng tâm, trục trùng hệ thân; accel là lực riêng, gồm trọng lực; thứ tự động cơ 1 trước-trái, 2 trước-phải, 3 sau-phải, 4 sau-trái; mọi mảng là float64.

### 2.1 File input: thuật toán chỉ được đọc file này

| Khóa | Kích thước | Đơn vị | Ý nghĩa |
|---|---|---|---|
| `t` | (N,) | s | thời gian, bước đều 1/fs, bắt đầu từ 0 |
| `gyro_meas` | (N, 3) | rad/s | vận tốc góc đo được (đã có rung và nhiễu) |
| `acc_meas` | (N, 3) | m/s² | lực riêng đo được (≈ [0, 0, +9,81] khi đứng yên) |
| `motor_speed` | (N, 4) | rad/s | tốc độ 4 động cơ; chia 2π ra vòng/s, tức tần số rung bậc 1 |
| `meta` | JSON | | `version`, `fs`, `seed`, `name`, `frame`, `units`, `trajectory`, `common`, `summary` |

- **fs đọc từ `meta["fs"]`, không giả định cố định.** COMMON và phần lớn dữ liệu nhóm là 2000 Hz; một ca của nhóm cố ý lấy mẫu 1000 Hz.
- Dữ liệu nhóm thêm vào `meta`: `case`, `group` (`tune` hoặc `eval`), `format_version`, `noise_contains`.

### 2.2 File truth: chỉ dùng để chấm điểm

| Khóa | Kích thước | Ý nghĩa |
|---|---|---|
| `t` | (N,) | như file input |
| `gyro_true`, `acc_true` | (N, 3) | tín hiệu sạch |
| `gyro_vib`, `acc_vib` | (N, 3) | phần rung động cơ đã cộng vào |
| `gyro_noise`, `acc_noise` | (N, 3) | phần còn lại |
| `p`, `v` | (N, 3) | vị trí, vận tốc (hệ quán tính) |
| `q` | (N, 4) | hướng, quaternion [w, x, y, z] (thân → quán tính) |
| `p_ref`, `yaw_ref` | (N, 3), (N,) | quỹ đạo đặt |
| `seg_id`, `seg_names` | (N,), (S,) | đoạn quỹ đạo của từng mẫu, tên dạng `"<số>:<loại>"` |

Luôn đúng: `meas = true + vib + noise`.

**Khác biệt của dữ liệu nhóm** so với COMMON (cùng khóa, khác nội dung):
- `*_vib` là rung **như có mặt trong `meas`**, tức đã qua low-pass của IMU.
- `*_noise` là phần còn lại: nhiễu trắng và bias (sau low-pass), độ trễ của low-pass trên chuyển động thật, lượng tử 16 bit, bão hòa. COMMON chỉ có nhiễu trắng.
- Có thêm `gyro_bias`, `acc_bias` (bias thật, hằng số + trôi) và `gyro_vib_prefilter`, `acc_vib_prefilter` (rung trước low-pass).
- Là chuyến bay thật nên không có quỹ đạo đặt: `p_ref = p`, chỉ một đoạn.

## 3. Đầu ra của thuật toán

`submissions/<nhóm>/<tên bộ dữ liệu>.npz` (dữ liệu nhóm: `submissions/<nhóm>/<ca>/<đoạn bay>.npz`):

| Khóa | Kích thước | Đơn vị | Ý nghĩa |
|---|---|---|---|
| `gyro_filt` | (N, 3) | rad/s | cùng độ dài và cùng thời điểm với `gyro_meas` |
| `acc_filt` | (N, 3) | m/s² | cùng độ dài và cùng thời điểm với `acc_meas` |
| `meta` | JSON | | `team`, `method_name`, `uses_rpm`, `interface_version` |

## 4. Luật

1. **Nhân quả:** không dùng mẫu tương lai, không `filtfilt`.
2. Chỉ đọc file `_input.npz`.
3. Được dùng 1 s đầu (lúc treo) để hiệu chuẩn.
4. Với dữ liệu nhóm: chỉ chỉnh tham số trên `group = tune`; một bộ tham số cho mọi ca, trừ khi thuật toán tự thích nghi.
5. **[đề xuất]** `motor_speed` là giá trị chính xác. Thuật toán dùng RPM nên báo cáo thêm kết quả khi RPM bị trễ 2 ms và có nhiễu 1 %.

## 5. Baseline và chấm điểm

COMMON để phần đánh giá cho từng nhóm. Phần này là **cách đánh giá của nhóm**, đồng thời **[đề xuất]** để các nhóm dùng chung cho dễ so sánh.

**Baseline** là mốc cố định, không chỉnh tham số, không dùng thông tin từ dữ liệu:

| Mã | Định nghĩa | Vai trò |
|---|---|---|
| B0 | không lọc: `filt = meas` | cho biết rung gây hại bao nhiêu |
| **B1** | low-pass Butterworth bậc 2, nhân quả: gyro fc = 100 Hz, accel fc = 50 Hz | **baseline chính** |

Cài B1: `scipy.signal.butter(2, fc, fs=fs, output="sos")` và `sosfilt`; khởi tạo trạng thái bằng `sosfilt_zi(sos) * x[0]`; lọc từng trục độc lập.

**Chỉ tiêu.** Gyro và accel tính riêng, đơn vị SI của dữ liệu (rad/s, m/s²); khi trình bày có thể đổi gyro sang °/s. Các bước:

1. e = filtered − true, từng trục x, y, z.
2. Bỏ 0,5 s đầu và 0,5 s cuối (quá độ khởi động của bộ lọc).
3. Trừ trung bình của e trên từng trục (loại bias, để chỉ tiêu chỉ đo khả năng lọc rung). Bước này dùng cho M1.
4. Lọc bằng LP80: Butterworth bậc 4, 80 Hz, zero-phase (`sosfiltfilt`). Chỉ dùng để chấm điểm, không dùng trong thuật toán.

| Mã | Ý nghĩa | Cách tính |
|---|---|---|
| M0 | sai số trung bình | trung bình e theo từng trục, trước bước 3 |
| **M1** | sai số trong dải | M1 = √( (1/3N) · Σₙ Σ_{x,y,z} ẽ² ), với ẽ là e sau bước 1–4, N là số mẫu còn lại: RMS trung bình của một trục |
| **M2** | độ trễ | τ ∈ 0–20 ms làm RMS(LP80(filtered)(t) − LP80(true)(t − τ)) nhỏ nhất; tinh chỉnh bằng parabol |
| M3 | rung còn lại | công suất filtered / raw trong dải 100 Hz – min(1000, 0,9·fs/2) Hz, tính bằng dB |

**Xếp hạng [đề xuất]:** M1 của gyro (càng nhỏ càng tốt), trung bình trên các bộ dữ liệu baseline, chỉ tính phương pháp có M2 ≤ 3 ms.

- **Ngưỡng 3 ms** lấy từ độ trễ của B1 gyro (2,23 ms ở fs = 2 kHz) cộng một khoảng dư, để mọi phương pháp được xếp hạng đều không trễ hơn B1 bao nhiêu.
- **Accel không dùng để xếp hạng** (vẫn báo cáo M0–M3). B1 accel trễ 4,5 ms, vượt ngưỡng; điều này chấp nhận được vì accel phục vụ ước lượng hướng và vị trí, chậm hơn vòng điều khiển dùng gyro.
- Tham khảo, B1 gyro trên dữ liệu baseline: giữ nguyên tín hiệu ở 20 Hz, giảm rung −8 dB ở 150 Hz, −20 dB ở 300 Hz, −29 dB ở 450 Hz.

## 6. Lệnh chạy

```text
# baseline chung (trong repo UAV-IMU-COMMON)
python -m src.data_generator.generate --config configs/traj/<tên>.yaml --out <repo này>/data/baseline/<tên>

# dữ liệu của nhóm (trong repo này)
python -m src.data_generator.download_clean
python -m src.data_generator.make_data

# thuật toán và chấm điểm: chưa có
python -m src.algorithm.run --method <tên> --data <thư mục dữ liệu> --out submissions/<nhóm>
python -m src.evaluator.score --submission submissions/<nhóm> --data <thư mục dữ liệu>
```

## 7. Phiên bản và tương thích

- **Phiên bản hiện tại:** 0.2.1 (dự thảo).
- **0.2.0 → 0.2.1 (làm rõ, không đổi phương pháp):** ghi công thức M1 (gộp 3 trục theo trung bình công suất) và đơn vị; thứ tự các bước tính; lý do ngưỡng 3 ms; accel không dùng để xếp hạng.
- **Thay đổi gần nhất (0.1.0 → 0.2.0, phá vỡ tương thích):** chuyển sang định dạng UAV-IMU-COMMON: một trục thời gian `t` ở 2 kHz thay cho `t_gyro` 3,2 kHz và `t_acc` 1,6 kHz; tách file `_input` / `_truth`; `motor_gyro` / `motor_acc` thành `motor_speed` theo thứ tự động cơ COMMON; `group`, `case`, `config` chuyển vào `meta`; quaternion đổi sang [w, x, y, z].
- **Chính sách:** trong giai đoạn 0.x, thay đổi phá vỡ tương thích tăng số phụ (0.x.0), thay đổi khác tăng số vá. Từ 1.0.0: thêm khóa tăng số phụ, đổi hoặc xóa khóa tăng số chính. Khi COMMON đổi phiên bản, cập nhật mục 2.
