# Mô hình dữ liệu

Định dạng file xem [interface.md](interface.md). Có hai nguồn dữ liệu, cùng định dạng UAV-IMU-COMMON.

## Baseline: generator chung UAV-IMU-COMMON

Dữ liệu chung của mọi nhóm, sinh bằng repo [UAV-IMU-COMMON](https://github.com/tktran05/UAV-IMU-COMMON) v1.0.0: mô phỏng bay 6 bậc tự do của quadrotor 0,8 kg (động cơ 150 vòng/s khi treo), cộng **rung động cơ** (hài 1, 2, 3 theo RPM, biên độ ∝ Ω²) và **nhiễu trắng** mức BMI270, lấy mẫu 2 kHz. Mô hình và tham số: `docs/data-model.md` của repo đó.

Bản đánh giá của nhóm về generator này (đo trên 4 quỹ đạo mẫu, so với NeuroBEM và INSANE): `artifacts/common_review/`. Đề xuất cải tiến gửi người quản lý repo: [proposals/common-v1.1/](proposals/common-v1.1/README.md).

## Dữ liệu của nhóm: từ chuyến bay thật NeuroBEM

Raw **bán tổng hợp**: chuyển động thật (Clean) cộng rung, nhiễu và bias theo mô hình. Khác baseline ở chỗ chuyển động là chuyến bay thật, và mô hình cảm biến đầy đủ hơn.

### Nguồn Clean

Bauersfeld et al., *NeuroBEM*, RSS 2021, <https://rpg.ifi.uzh.ch/NeuroBEM.html>. File `processed_data`, 400 Hz, quadrotor bay trong phòng Vicon, lưu ở `data/clean/`.

| Cột | Đơn vị | Dùng làm |
|---|---|---|
| `ang vel x,y,z` | rad/s | `gyro_true` |
| `acc x,y,z` | m/s², hệ thân, gồm trọng lực | `acc_true` |
| `mot 1–4` | rad/s | tần số rung; `motor_speed` (đổi sang thứ tự COMMON) |
| `quat x,y,z,w`, `vel` (hệ thân), `pos` | –, m/s, m | `q` (đổi sang w,x,y,z), `v` (xoay sang hệ quán tính), `p` |

- 8 đoạn bay, tách `tune` / `eval` theo `testset.txt` của tác giả. Tần số quay động cơ trong các đoạn này: 61–437 Hz.
- **Đổi thứ tự động cơ:** NeuroBEM mot1 sau-phải, mot2 trước-phải, mot3 sau-trái, mot4 trước-trái; `motor_speed` = [mot4, mot2, mot1, mot3].
- `raw_data` của NeuroBEM **không dùng làm raw**: trong log Betaflight đó, gyro đã qua bộ lọc, accel đã low-pass 10 Hz.

### Mô hình rung và cảm biến

Mô phỏng ở 12 kHz theo thứ tự: chuyển động + rung + bias + nhiễu → bão hòa → low-pass của IMU → hạ mẫu về 2 kHz → lượng tử 16 bit.

| Thành phần | Cách tạo |
|---|---|
| Hài động cơ bậc 1, 2, 3 | sin với pha = ∫Ω dt (RPM thật); biên độ ∝ Ω²; hệ số tương đối 1 / 0,35 / 0,5 |
| Nhiễu băng rộng | nhiễu thông dải 50–1000 Hz; RMS ∝ trung bình Ω² của 4 động cơ; bằng 0,3 lần biên độ hài bậc 1 |
| Cộng hưởng khung | toàn bộ rung được khuếch đại ×4 tại 140 Hz (Q = 8) |
| Cảm biến (BMI270) | nhiễu 0,007 °/s/√Hz và 160 µg/√Hz; bias hằng trong ±0,5 °/s và ±20 mg, có trôi; thang ±2000 °/s và ±16 g; low-pass 751 / 740 Hz |

Thông số cảm biến lấy từ datasheet BST-BMI270-DS000-07. **Giả định:** bậc low-pass (chọn 2), tốc độ trôi bias, và ODR 2 kHz chung cho gyro và accel (để khớp định dạng COMMON; BMI270 thật dùng 3,2 kHz và 1,6 kHz).

### Các ca

| Ca | Biên độ hài bậc 1, mỗi động cơ, tại 200 Hz (gyro / accel) | Đặc biệt |
|---|---|---|
| `light` | 5 °/s / 1 m/s² | – |
| `medium` | 15 °/s / 4 m/s² | – |
| `heavy` | 40 °/s / 10 m/s² | – |
| `medium_alias` | như `medium` | lấy mẫu 1 kHz, bỏ low-pass của IMU: aliasing |
| `heavy_sat` | như `heavy` | thang accel ±4 g: bão hòa |

Seed cố định nên cùng phiên bản code sinh ra đúng cùng file; kiểm bằng `data/advanced/MANIFEST.sha256`.

### Cơ sở thực tế

- **Tần số rung theo RPM:** rung chính của multirotor nằm ở tần số quay và các bội số; generator dùng RPM đo thật từ NeuroBEM.
- **Biên độ ∝ Ω²:** khớp đo thật trên tập INSANE (University of Klagenfurt): RMS rung ∝ RPM^1,92.
- **Độ lớn:** ở khoảng 197 Hz, rung thật (INSANE, LSM9DS1) khoảng 14 m/s² RMS, nằm giữa ca `medium` và `heavy`. So sánh chi tiết: `artifacts/compare_viewer/`.
- **Kiểm chứng implementation:** đỉnh rung bám đúng RPM (lệch trung vị 0,5–2 Hz); vị trí aliasing đúng như tính toán; 18 test tự động; công cụ vẽ của repo COMMON đọc được dữ liệu nhóm.

### Giới hạn

- **Chưa hiệu chuẩn với cảm biến thật:** biên độ rung, tỉ lệ các hài, tần số và độ khuếch đại cộng hưởng. Rung thật tăng đều theo RPM, còn mô hình gần như phẳng quanh 140–150 Hz do cộng hưởng.
- **Không mô phỏng:** tương quan pha giữa rung gyro và accel, nhiễu 1/f, lệch trục, sai hệ số tỉ lệ, mất mẫu.
- **Clean không hoàn hảo:** được tác giả hợp nhất từ IMU và Vicon; tích phân chính Clean vẫn lệch Vicon khoảng 0,25 m sau 1 s.
- Không có quỹ đạo đặt: `p_ref = p`, chỉ một đoạn.

Kết luận vì vậy chỉ có giá trị *trong các mức rung đã thử*.
