# Khai báo sử dụng AI

Nhóm được dùng AI trong quá trình phát triển, nhưng phải tự kiểm chứng kết quả và chịu trách nhiệm về bài nộp.

| Ngày | Công cụ / model | Mục đích | Phần bị ảnh hưởng | Cách nhóm kiểm chứng |
|---|---|---|---|---|
| 2026-11-25 | Claude Code (Claude Opus) | Phân tích đề tài; tìm và so sánh dataset; đọc header log Betaflight của NeuroBEM | Lựa chọn dataset, `docs/data-model.md` | TODO |
| 2026-11-25 | Claude Code (Claude Opus) | Viết script tải dữ liệu, generator Raw, mô hình BMI270, kiểm thử, hình kiểm tra | `src/data_generator/`, `tests/` | AI đã viết và chạy 15 test tự động, đối chiếu thông số với datasheet BMI270; nhóm: TODO |
| 2026-12-02 | Claude Code (Claude Opus) | Thêm nhiễu băng rộng và cộng hưởng khung; soạn đặc tả chung; sắp xếp repo theo template | `src/data_generator/`, `docs/` | TODO |
| 2026-12-04 | Claude Code (Claude Opus) | Đánh giá generator chung UAV-IMU-COMMON; soạn đề xuất v1.1 kèm bản vá; chuyển dữ liệu nhóm sang định dạng COMMON; trang trực quan INSANE và so sánh | `docs/`, `src/data_generator/`, `tests/`, `artifacts/` | AI đã chạy 9 test của COMMON và 18 test của nhóm, kiểm bằng công cụ vẽ của COMMON; nhóm: TODO |

## Cam kết của nhóm

Nhóm xác nhận toàn bộ mã nguồn, dữ liệu, kết quả và lập luận nộp lên đã được kiểm tra, hiểu rõ, và có thể giải thích khi thuyết trình và vấn đáp cá nhân.

Đại diện nhóm:
Cập nhật lần cuối:
