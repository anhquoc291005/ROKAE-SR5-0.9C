# Kiểm chứng trước khi đẩy GitHub — 14/12/2026

- MoveIt 2/KDL được biên dịch và chạy lại trong cấu trúc kho: 882 tư thế, 5.286 mẫu nội suy; không va chạm/vượt giới hạn trong mô hình.
- `comparison/compare.py`: 882 nghiệm IK; 201 trạng thái chung cho mỗi tải trần/mỏ/camera; mômen dọc 882 mẫu phôi T. Kết quả và phiên bản trong `comparison/data/summary.json`.
- `comparison/verify_kinematics.py`: D–H, URDF, MoveIt và MuJoCo; FK/Jacobian tại cùng góc, sai phân Jacobian; trường hợp nghiệm ở biên lưới, tư thế không với tới và nghiệm ngoài giới hạn.
- `comparison/verify_symbolic.py`: thay số vào biểu thức D–H/TCP trên 102 cấu hình, gồm zero, cấu hình mẫu và 100 cấu hình ngẫu nhiên.
- `bao_cao/kiem-chung/verify_additions.py`: kiểm tra D–H trên 100 cấu hình, tách M/c/g từ Newton–Euler và đối chiếu ví dụ tính tay.
- `dynamics/compare.py`: 52 trạng thái × 3 tải, mômen 882 mẫu T và 1.969 mẫu V; kiểm tra động lực học thuận/nghịch và tensor đã biên dịch đều đạt.
- `simulation/mujoco/build_model.py` và `simulate.py`: mô hình tích phân bám toàn bộ quỹ đạo V đạt; bản tóm tắt mới ở `evidence/mujoco/verification_2026-12-14/`.
- `comparison/verify_release.py`: CSV khớp JSON, các tải nhận cùng trạng thái, sai số trong ngưỡng và mã băm đúng.
- Bản xuất độc lập từ vùng Git chuẩn bị commit vượt qua kiểm tra 57 mã băm phát hành, CSV/JSON và 102 cấu hình FK ký hiệu; không cần các thư mục sinh cục bộ.
- Ba PDF (đồ án, bộ so sánh, hướng dẫn Lagrange) biên dịch bằng Tectonic; đã xem ảnh các trang bổ sung. Không có lỗi tràn dòng, ký tự thiếu hay tham chiếu chưa giải quyết trong log; còn cảnh báo căn dòng của vài đoạn và cảnh báo mã hóa chú thích trong gói `algorithm.sty`.

Các kết quả này kiểm chứng mô hình và chương trình. Chưa kiểm tra va chạm cho toàn bộ nghiệm bán giải tích, chưa đo robot thật và chưa đánh giá mối hàn. Cầu ROS 2 được đồng bộ từ workspace, kiểm tra cú pháp; lần kiểm chứng này chạy bộ vật lý trực tiếp, chưa chạy lại tác vụ ROS action trọn vẹn.
