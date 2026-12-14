# SR5: Động học ngược bán giải tích và động lực học

Cập nhật 09/12/2026: đã chạy lại MoveIt 2/KDL và lập bộ so sánh mới tại `../outputs/sr5_comparison_2026-12-09/`. Xem `report/main.pdf`, `data/summary.json` và `HUONG_DAN.txt` trong thư mục đó. Bản mới lọc giới hạn khi chọn nghiệm, xử lý hai đầu lưới, dùng cùng trạng thái cho ba tải và báo cáo cả cực đại/RMSE; mã và số liệu cũ bên dưới được giữ để truy xuất.

## 1. Thông số robot (từ `sr5_welding_demo/generated/sr5_torch.urdf`)

| Khớp | Vị trí so với khớp trước (m) | Trục | Giới hạn (rad) |
|---|---|---|---|
| 1 | (0, 0, 0.328) | z | ±6.2832 |
| 2 | (0, 0, 0) | y | -2.7925 … 2.618 |
| 3 | (0.05, 0, 0.400) | -y | -2.9671 … 2.4435 |
| 4 | (-0.05, 0, 0.400) | z | ±6.2832 |
| 5 | (0, 0.136, 0) | -y | ±6.2832 |
| 6 | (0, 0, 0.1035) | z | ±6.2832 |
| TCP mỏ hàn | (0, 0, 0.18) từ mặt bích | | |

Khối lượng khâu 1…6: 3.167; 4.291; 2.018; 2.005; 1.507; 0.634 kg. COM và tensor quán tính xem URDF hoặc `sr5_dynamics/inputs/parameters.json`. Mỏ hàn 0.35 kg (COM 0.085 m).

## 2. Động học ngược bán giải tích (`ik_giai_tich.py`)

Cổ tay SR5 lệch 0.136 m, nên 3 trục cổ tay không cắt nhau tại một điểm. Vì vậy không áp dụng trực tiếp phép tách của cổ tay cầu; điều này không chứng minh rằng mọi lời giải đóng hoặc đại số khác đều không tồn tại. Cách giải đưa bài toán về **1 phương trình 1 ẩn (q6)**:

1. Tâm khớp 5: `O5 = p - (0.18 + 0.1035)·z6`.
2. Trục khớp 5 vuông góc z6: `y5 = sin(q6)·x6 + cos(q6)·y6`, nên `O4 = O5 - 0.136·y5`.
3. q1, q2, q3 có công thức đóng (bài toán 2 khâu phẳng, 4 nhánh vai/khuỷu).
4. Điều kiện còn lại `z3 · y5(q6) = 0` được giải bằng quét và Brent; cách quét không bảo đảm tìm đủ mọi nghiệm.
5. q4, q5 tính đóng từ `R3ᵀ·R·Rz(-q6) = Rz(q4)·Ry(-q5)`.

Trên 882 tư thế đường hàn đã thử, mỗi tư thế tìm thấy **8 nghiệm hình học**; không suy rộng cho mọi tư thế hoặc coi tất cả nghiệm đều thỏa giới hạn.

## 3. Động lực học giải tích (`newton_euler.py`)

Newton–Euler đệ quy: lượt tiến tính ω, α, gia tốc COM; lượt lùi tính lực và mômen, rồi `τᵢ = zᵢ·nᵢ`. Cộng thêm armature 0.01 và damping 0.2 như mô hình MuJoCo. Bộ Lagrange (`sr5_dynamics/dynamics.py`) đã có sẵn và được dùng để đối chiếu chéo.

## 4. Chạy so sánh

```bash
cd ~/Weldcom_2026
.venv-ros-mujoco/bin/python sr5_analytic/so_sanh.py
```

Kết quả lưu ở `ket_qua.json`.

## 5. Kết quả lịch sử

README cũ ghi MuJoCo 4.1.0 nhưng JSON cũ không lưu phiên bản, nên không thể xác nhận phiên bản chỉ từ tệp kết quả. Không trộn các số dưới đây với lần chạy mới bằng MuJoCo 3.12.0.

**IK so với MoveIt2 (KDL)**, 882 điểm quỹ đạo phôi T:
- Lệch góc khớp lớn nhất so với nghiệm MoveIt: 0.0034°.
- Sai số vị trí TCP: giải tích ~1e-12 mm; MoveIt ≤ 0.010 mm (do KDL là phương pháp lặp số và dừng ở dung sai).
- Thời gian Python cũ khoảng 67 ms/điểm. Timeout KDL 0.05 s là tham số cấu hình, không phải thời gian trung bình đo được và không dùng để kết luận tốc độ.

**Động lực học**, 201 trạng thái × 3 cấu hình tải (trần, mỏ hàn, camera):
- Newton–Euler so với MuJoCo `mj_inverse`: sai số lớn nhất < 1e-13 N·m.
- Newton–Euler so với Lagrange: < 3e-14 N·m.
- Ví dụ có mỏ hàn, q=[0,30,-60,0,-90,0]°: τ = [0.6045, -38.8704, 18.2769, 3.7134, -0.0510, 0.0567] N·m.

Lưu ý: so sánh MoveIt dùng nghiệm KDL đã lưu trong `sr5_welding_demo/results/trajectory.csv`, không gọi lại MoveIt trực tiếp.
