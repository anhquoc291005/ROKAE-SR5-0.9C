# Dữ liệu mô phỏng và kiểm chứng SR5

Các thư mục `tee`, `v_path`, `mujoco`, `camera`, `forward_kinematics` là bản lưu kết quả từ workspace gốc. Thời điểm, thông số và giới hạn của mỗi phép thử nằm trong JSON tương ứng; không coi toàn bộ dữ liệu này là kết quả chạy mới ngày 14/12.

`dynamics` đã được kiểm tra lại ngày 14/12/2026 bằng `dynamics/compare.py`: 52 trạng thái × 3 tải, 882 mẫu phôi T và 1.969 mẫu chữ V. Bộ so sánh mới gồm 201 trạng thái × 3 tải nằm riêng ở [comparison/data](../comparison/data).

Các hình D–H cũ trong `forward_kinematics` dùng một cách gán trục tương đương nhưng khác bảng trong báo cáo. Kiểm chứng đúng bảng báo cáo, gồm chuyển hệ TCP và dấu khớp, nằm ở [kinematics_validation.json](../comparison/data/kinematics_validation.json). Không trộn các hàng D–H của hai cách gán trục.

Sai số bám trong `mujoco/tracking_summary.json` đo khoảng cách giữa chuyển động tích phân và quỹ đạo đặt, chịu ảnh hưởng của PD, bước thời gian và nội suy. Nó khác sai số FK và khác sai số động lực học nghịch giữa các thuật toán tại cùng trạng thái. Kết quả camera dùng tải camera/gá giả định.
