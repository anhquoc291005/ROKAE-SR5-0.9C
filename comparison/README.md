# So sánh động học và động lực học ROKAE SR5

Bộ dữ liệu thiết kế ngày **09/12/2026**, chạy kiểm chứng lại **14/12/2026**. Báo cáo chính: [PDF đồ án](../bao_cao/main.pdf); báo cáo công thức riêng: [PDF so sánh](report/main.pdf). Các bảng sai số được sinh từ JSON/CSV, không lấy số làm tròn trên PDF để tính lại.

## Nội dung và phân tích sai số

| Phần | Giải tay / mã tự lập | Phần mềm đối chiếu | Dữ liệu và phân tích |
|---|---|---|---|
| Động học thuận | Tích D–H, chuỗi biến đổi URDF, ma trận ký hiệu | FK MoveIt, FK MuJoCo | [Sai số vị trí/hướng và quy ước hệ](report/fk-jacobian-errors.tex), [JSON](data/kinematics_validation.json) |
| Động học vi phân | Jacobian hình học và sai phân trung tâm | Jacobian MoveIt và MuJoCo | [Sai số riêng khối tịnh tiến/quay](report/fk-jacobian-errors.tex) |
| Động học nghịch | Suy công thức hình học, bốn nhánh, Brent theo q6 | MoveIt 2/KDL | [Sai số tư thế và sáu góc](report/ket-qua.tex), [882 mẫu CSV](data/ik_comparison.csv) |
| Động lực học | Lagrange và Newton–Euler, ví dụ thay số và tách thành phần | MuJoCo `mj_inverse`, ma trận M và bias | [Tất cả ba cặp phương pháp, max/RMSE](report/dynamics-pairwise.tex), [201 trạng thái chung](data/dynamic_states.csv) |
| Mômen quỹ đạo | Đạo hàm mẫu IK, áp dụng phương trình cơ học | Cùng q, qdot, qddot trong MuJoCo | [Phân tích sai số T/V](report/trajectory-errors.tex), [mômen 882 mẫu T](data/torch_trajectory_torques.csv) |
| Bám quỹ đạo vật lý | Quỹ đạo đặt và bộ PD + bù bias | Tích phân MuJoCo, ROS 2 action | [Mã chạy](../simulation/mujoco/run_ros.sh), [kết quả mô phỏng đã lưu](../evidence/mujoco/tracking_summary.json) |

IK tự lập là **bán giải tích**, còn dùng tìm nghiệm số một ẩn. MoveIt/KDL là IK số, không phải bộ tính mômen trong dự án. MuJoCo kiểm tra FK/Jacobian và động lực học; dự án không có một bộ IK độc lập mang tên “IK MuJoCo”. Mômen tính dọc quỹ đạo MoveIt được tính bởi Lagrange/Newton–Euler/MuJoCo.

## Chạy lại từ bản tải GitHub

Chạy từ thư mục gốc kho:

```bash
python3 -m venv .venv-mujoco
.venv-mujoco/bin/pip install -r comparison/requirements.txt
# Dùng kết quả KDL được lưu trong kho; không cần ROS, mesh hoặc giao diện.
.venv-mujoco/bin/python comparison/compare.py
.venv-mujoco/bin/python comparison/verify_kinematics.py
.venv-mujoco/bin/python comparison/verify_symbolic.py
.venv-mujoco/bin/python dynamics/compare.py
.venv-mujoco/bin/python comparison/export_results.py
.venv-mujoco/bin/python comparison/export_analysis.py
```

Muốn chạy lại KDL thực sự, cài ROS 2 Jazzy và MoveIt theo README gốc rồi chạy **trước** chuỗi Python trên:

```bash
python3 fetch_sources.py
bash comparison/run_moveit.sh
```

Script biên dịch chương trình C++, dựng lại cấu hình robot theo đường dẫn máy hiện tại và dùng phôi/targets đã đóng gói. Không cần CadQuery để chạy bộ so sánh này. `inputs/params.yaml` là bản tham chiếu; script dùng cấu hình mới trong `moveit/generated/`. Các tệp `generated/`, `build/` không đưa lên Git.

Biên dịch từ thư mục chứa mỗi `main.tex` bằng XeLaTeX hai lần, hoặc `tectonic main.tex`. Đối với báo cáo riêng, giữ `report/` và `figures/` ở cạnh nhau. `prepare_report.py` tái dựng phần công thức từ bản lưu cũ; thông thường chỉ cần `export_results.py` và `export_analysis.py`.

## Cách đọc sai số

- FK so cùng góc; IK so với tư thế đích. Không đồng nhất hai loại sai số này.
- Vị trí/hướng: RMSE trên N giá trị chuẩn sai số; góc khớp/mômen: RMSE trên 6N phần tử. Jacobian tách khối tịnh tiến và quay để không trộn đơn vị.
- Góc IK chỉ so trực tiếp khi cùng nhánh và cùng đại diện góc. Lưới 720 khoảng không chứng minh đã tìm đủ mọi nghiệm. Nghiệm bán giải tích chưa kiểm tra va chạm.
- Ba tải thay thế nhau: trần, mỏ 0,35 kg, camera 1 kg + gá 0,15 kg. Mọi bộ tính dùng cùng trạng thái, trọng lực, armature 0,01 và damping 0,2; không tiếp xúc/ngoại lực trong phép đối chiếu mômen.
- Tensor gốc được giữ trong kết quả chính. Thay tensor đã biên dịch chỉ là phép chẩn đoán riêng. Không lấy mômen gần zero làm mẫu số để tính phần trăm sai số.
- Đạo hàm hai lần bằng `numpy.gradient(..., edge_order=2)` là ước lượng từ mẫu IK; sai số giữa các bộ không bao gồm sai số tham số robot thật và sai số đạo hàm đầu vào chung.
- Sai số bám mô phỏng gồm ảnh hưởng của bộ điều khiển, nội suy và bước tích phân; phải phân biệt với sai số động lực học nghịch tại cùng trạng thái.

`data/summary.json` lưu phiên bản, thời điểm kiểm chứng và dấu vân tay đầu vào. `MANIFEST_SHA256.json` kiểm tra các tệp phát hành. Bản ngày 08/12 nằm trong [archive](../archive/analytic_2026-12-08); không trộn số liệu cũ với bộ hiện tại. Mã cũ trong archive cần workspace Weldcom gốc và chỉ dùng truy xuất.

Nguồn phương pháp: [MoveIt KDL](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html), [cơ học MuJoCo](https://mujoco.readthedocs.io/en/stable/computation/index.html). Phần suy diễn đầy đủ và ví dụ thay số nằm trong chương 2 và 4 của báo cáo đồ án.

Sau khi chạy các lệnh trên, `python comparison/verify_release.py` kiểm tra số liệu CSV/JSON, trạng thái chung giữa các tải, ngưỡng sai số và mã băm nguồn. Binary C++ chỉ được ghi dấu vân tay ở lần chạy, không được phát hành trong Git; biên dịch lại bằng `run_moveit.sh`.
