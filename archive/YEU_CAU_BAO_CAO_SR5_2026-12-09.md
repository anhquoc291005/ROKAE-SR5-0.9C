# Yêu cầu bàn giao cho Claude: hoàn thiện báo cáo LaTeX đồ án SR5

## 1. Yêu cầu chính của tôi

Tôi muốn **tham khảo cách trình bày và trình tự lập bài toán trong báo cáo humanoid mẫu**, rồi áp dụng để tính toán cho **model robot ROKAE xMateSR5 của tôi**. Hãy chỉnh sửa, biên soạn lại nội dung và **viết trực tiếp vào báo cáo đồ án dưới dạng LaTeX**.

Bài humanoid là tài liệu tham khảo về bố cục và cách suy luận. Tôi không yêu cầu giải bài toán humanoid, cũng không muốn phần nhận xét lỗi của báo cáo mẫu trở thành nội dung chính của đồ án SR5.

Hãy thực hiện công việc tới khi có bộ nguồn LaTeX hoàn chỉnh, biên dịch được, và PDF để kiểm tra.

## 2. Workspace và tài liệu cần đọc

Thư mục gốc:

`/home/anhquoc2910/Weldcom_2026`

### Báo cáo humanoid mẫu

`2026-02-05_14-36-32_do_an_tkhtck___cdttm_.16.22m.pdf`

Đây là đồ án Berkeley Humanoid Robot. Chương 4, trang in 41–63, trình bày mô hình khâu–khớp, bảng D–H, động học thuận, vận tốc và động học ngược. Tham khảo cách đi từ cấu trúc tới công thức và ví dụ số. Không sao chép thông số humanoid sang SR5.

### Báo cáo đồ án SR5 cần chỉnh trực tiếp

Nguồn chính:

`outputs/bao_cao_sr5_latex/main.tex`

Các chương:

- `outputs/bao_cao_sr5_latex/chuong/dong-hoc.tex`
- `outputs/bao_cao_sr5_latex/chuong/dong-hoc-giai-tich.tex`
- `outputs/bao_cao_sr5_latex/chuong/dong-hoc-giai-tich-ket-qua.tex`
- `outputs/bao_cao_sr5_latex/chuong/dong-luc-hoc.tex`
- `outputs/bao_cao_sr5_latex/chuong/dong-luc-hoc-newton-euler.tex`
- `outputs/bao_cao_sr5_latex/chuong/dong-luc-hoc-doi-chieu-bo-sung.tex`
- Các tệp con, hình và bảng khác trong cùng thư mục.

Bản PDF đồ án ngày 08/12 có 36 trang:

`output/pdf/Do_an_SR5_bo_sung_dong_hoc_dong_luc_hoc.pdf`

Bản sao trong repo:

`Do-an-1---ROKAE-SR5-0.9C-/bao_cao/`

Ưu tiên sửa nguồn chính ở `outputs/bao_cao_sr5_latex/`, rồi đồng bộ các tệp liên quan sang bản repo nếu cần. Bản repo trước đây không có bìa; giữ đúng lựa chọn riêng của từng bản.

### Bộ tính và báo cáo so sánh mới nhất, ngày 09/12

`outputs/sr5_comparison_2026-12-09/`

Đặc biệt đọc:

- `HUONG_DAN.txt`
- `report/main.tex`, `report/thuat-toan.tex`, `report/ket-qua.tex`
- `data/summary.json`
- `data/ik_comparison.csv`
- `data/dynamic_states.csv`
- `data/dynamics_bare.csv`, `data/dynamics_torch.csv`, `data/dynamics_camera.csv`
- `data/torch_trajectory_torques.csv`
- `figures/`: đồ thị sai số tư thế, sai lệch góc và mômen.
- `compare.py`, `src/ik_ban_giai_tich.py`, `src/newton_euler.py`, `src/dynamics.py`
- `moveit/results/`: log và kết quả KDL đã chạy lại.

PDF riêng 16 trang của bộ so sánh:

`output/pdf/So_sanh_IK_Dong_luc_hoc_SR5_2026-12-09.pdf`

Gói nguồn và dữ liệu:

`outputs/SR5_Tinh_toan_va_so_sanh_2026-12-09.zip`

Các nguồn nền khác:

- `sr5_analytic/report/`: báo cáo công thức và kiểm chứng trước đó.
- `sr5_dynamics/`: bộ Lagrange độc lập, tham số và kết quả động lực học.
- `sr5_welding_demo/`: mô hình URDF, bài hàn phôi T và chương trình MoveIt 2.
- `TONG_HOP_CONG_VIEC_WELDCOM_2026-12-05.md`: bối cảnh toàn dự án.

## 3. Nội dung cần viết trong đồ án

Trình bày theo văn phong học thuật tiếng Việt, có công thức, định nghĩa ký hiệu, đơn vị và ví dụ thay số cụ thể cho SR5. Viết liền mạch với bố cục hiện có, tránh lặp lại lý thuyết hoặc chèn nguyên báo cáo riêng thành một phần rời rạc.

### Động học

1. Mô hình sáu khâu–khớp, hệ tọa độ, kích thước và bảng D–H.
2. Động học thuận làm cơ sở kiểm tra nghiệm.
3. Động học ngược tự lập: suy ra công thức theo nhánh, giảm về một ẩn cổ tay, tìm nghiệm và khôi phục sáu góc.
4. IK trong MoveIt 2/KDL: sai số tư thế, Jacobi, bước hiệu chỉnh bằng SVD, seed, điều kiện dừng và kiểm tra nghiệm.
5. Ví dụ từ một tư thế TCP thật trong dữ liệu SR5 để tính sáu góc.
6. Bảng và đồ thị so sánh sai số vị trí, hướng và góc khớp, gồm cực đại và RMSE.
7. Liên hệ từ chuỗi nghiệm IK tới q(t), vận tốc, gia tốc để đưa vào động lực học.

### Động lực học

1. Giả thiết mô hình, khối lượng, tâm khối, tensor quán tính và tải dụng cụ.
2. Lagrange: động năng, thế năng, M(q), C(q,qdot), g(q).
3. Newton–Euler: lượt tiến tính vận tốc/gia tốc; lượt lùi tính lực/mômen; chiếu lên trục khớp.
4. Armature, damping và quy ước ngoại lực phải nhất quán với MuJoCo.
5. Giải thích cách đối chiếu với MuJoCo tại cùng q, qdot, qddot.
6. Ví dụ mômen sáu khớp và bảng tách thành phần nếu cần.
7. So sánh sai số cực đại/RMSE giữa các bộ tính; diễn giải nguồn sai khác tensor và giới hạn kết luận.
8. Đồ thị mômen trên quỹ đạo hàn phôi T từ dữ liệu đã tính.

## 4. Thuật ngữ và quy ước phải giữ chính xác

Tôi từng gọi hai hướng là “giải tích và đại số trong MoveIt 2/MuJoCo”. Hãy diễn đạt chính xác trong báo cáo:

- Bộ IK tự lập hiện tại là **bán giải tích**, vì phần hình học có công thức nhưng vẫn dùng Brent để giải một phương trình một ẩn q6.
- MoveIt 2 hiện cấu hình **KDLKinematicsPlugin**, là bộ IK số, có giải đại số tuyến tính bằng SVD trong vòng lặp. Không tự đổi thành IKFast hoặc gọi là lời giải đóng.
- MuJoCo dùng thuật toán cơ học: RNE cho lực thiên lệch và CRB cho ma trận quán tính. Đối chiếu Newton–Euler/Lagrange với MuJoCo là đối chiếu cách triển khai cùng phương trình cơ học.
- Không khẳng định lưới 720 khoảng tìm được mọi nghiệm. Tám nghiệm là số quan sát được trên bộ dữ liệu đã thử.
- Đơn vị nội bộ: m, rad, kg, s, N·m; chỉ đổi sang độ hoặc mm khi trình bày và ghi rõ.
- Với bảng D–H hiện tại: `q_DH = S q_URDF`, `S = diag(1,-1,1,1,1,-1)`. Cần đổi cả dấu góc và biến đổi hệ cuối/TCP khi đối chiếu.
- TCP mỏ hàn cách mặt bích 0.18 m theo +Z; tâm khối mỏ ở 0.085 m, không nhầm hai điểm.
- Ba tải thay thế nhau: robot trần, mỏ hàn 0.35 kg, camera 1 kg cùng gá 0.15 kg.
- Mô hình có armature 0.01 I và damping 0.2 I. Không cộng armature hai lần.

## 5. Kết quả đã tính lại ngày 09/12/2026

KDL đã được biên dịch chương trình gọi và chạy lại bằng MoveIt 2.12.4. Bộ so sánh dùng Python 3.12.3, NumPy 1.26.4, SciPy 1.11.4 và MuJoCo 3.12.0.

### IK: 882 tư thế phôi T

Hai bộ IK dùng cùng seed đầu; từ điểm tiếp theo mỗi bộ dùng nghiệm trước của chính nó. Không lấy nghiệm KDL ở từng điểm để chọn nhánh cho bộ bán giải tích.

Sai số tư thế được kiểm tra bằng FK MuJoCo và đối chiếu chéo với FK tự lập.

| Chỉ tiêu | Cực đại | RMSE |
|---|---:|---:|
| Bán giải tích: vị trí TCP (mm) | 7.5107e-13 | 3.2235e-13 |
| KDL: vị trí TCP (mm) | 9.99287e-3 | 1.92504e-3 |
| Bán giải tích: hướng (độ) | 8.4345e-14 | 3.4775e-14 |
| KDL: hướng (độ) | 4.60289e-5 | 2.32154e-5 |
| Sai lệch góc hai bộ IK, gộp sáu khớp (độ) | 0.00340565 | 0.000315223 |

882 nghiệm bán giải tích được chọn nằm trong giới hạn. KDL kiểm tra thêm 5.286 mẫu nội suy và không phát hiện va chạm/vượt giới hạn. Bộ bán giải tích chưa kiểm tra lại va chạm.

Ví dụ nghiệm bán giải tích ở điểm đầu (độ):

`[151.304535014, -1.867965327, 123.404387068, -139.651280362, -26.705322606, 29.274990721]`

Tư thế TCP và ma trận hướng đầy đủ nằm trong `data/summary.json`.

### Động lực học: 201 trạng thái cho mỗi tải

Tổng cộng 603 lần đối chiếu. Cùng một tập trạng thái được dùng cho ba tải; seed ngẫu nhiên 20261209. Góc nằm trong giới hạn đã chọn; vận tốc ±2 rad/s, gia tốc ±5 rad/s². Tắt ràng buộc, không tiếp xúc/ngoại lực.

- Newton–Euler/MuJoCo: sai số cực đại khoảng **6.18508e-7 N·m**, RMSE khoảng **1.22441e-7 N·m**.
- Newton–Euler/Lagrange: sai số cực đại toàn bộ ba tải khoảng **2.84217e-14 N·m**.
- Chẩn đoán dùng tensor MuJoCo đã biên dịch trên bản sao Lagrange: sai số còn khoảng **3.55e-14 đến 4.26e-14 N·m**. Kết quả chính vẫn dùng tensor gốc.

Ví dụ robot gắn mỏ hàn:

- q = `[0,30,-60,0,-90,0]` độ.
- qdot = `[0.20,-0.15,0.10,0.25,-0.20,0.30]` rad/s.
- qddot = `[0.30,-0.20,0.15,-0.10,0.25,-0.30]` rad/s².
- Mômen Newton–Euler ≈ `[0.604537008, -38.870382227, 18.276869598, 3.713413317, -0.050998600, 0.056674218]` N·m.

Trên 882 mẫu quỹ đạo phôi T:

- Newton–Euler/MuJoCo: sai số cực đại **3.88550e-10 N·m**.
- Newton–Euler/Lagrange: sai số cực đại **1.06581e-14 N·m**.
- Vận tốc và gia tốc lấy bằng `numpy.gradient` hai lần theo thời gian thực, `edge_order=2`; đây là ước lượng mômen từ mẫu quỹ đạo, không phải log mômen servo.

Ưu tiên đọc số chính xác từ JSON/CSV khi dựng bảng, tránh trộn với các lần chạy cũ.

## 6. Những điểm cần chỉnh trong bản đồ án hiện tại

Bản đồ án ngày 08/12 đã có công thức IK bán giải tích, Newton–Euler, ví dụ và bảng kiểm chứng. Tuy nhiên một số đoạn vẫn mô tả:

- Chọn nghiệm bán giải tích gần nghiệm KDL ở từng điểm.
- Hàm chọn nghiệm chưa bắt buộc lọc giới hạn.
- Bộ ngẫu nhiên khác nhau giữa ba tải, seed 0.
- Số liệu kiểm chứng cũ của ngày 08/12.

Hãy cập nhật các đoạn này theo bộ tính ngày 09/12. Tránh thêm bảng mới nhưng để phần giải thích cũ mâu thuẫn với bảng.

Báo cáo riêng 16 trang ngày 09/12 có phần rà soát lỗi humanoid ở đầu. Khi đưa vào đồ án SR5, chỉ giữ một ghi nhận ngắn về tài liệu tham khảo nếu cần; tập trung toàn bộ phần tính toán vào SR5. Không chép nguyên phần phê bình mẫu hoặc các hướng dẫn thao tác workspace vào nội dung học thuật.

**Trạng thái hiện tại:** Yêu cầu chỉnh trực tiếp đồ án theo cách hiểu vừa làm rõ chưa được thực hiện trong lượt cuối. Lượt cuối chỉ đọc lại các tệp để chuẩn bị sửa, rồi tôi yêu cầu tạo file bàn giao này. Các nguồn đồ án chính vẫn là bản ngày 08/12; bộ so sánh ngày 09/12 tồn tại riêng và đã hoàn tất.

## 7. Kết quả bàn giao mong muốn

1. Cập nhật trực tiếp bộ nguồn đồ án trong `outputs/bao_cao_sr5_latex/`.
2. Giữ bố cục Chương 2 động học, Chương 3 mô phỏng, Chương 4 động lực học; sắp xếp phần mới hợp lý trong các chương.
3. Bổ sung công thức, ví dụ số, bảng sai số và hình từ bộ so sánh mới, kèm nguồn trích dẫn phù hợp.
4. Xuất **ZIP chứa đầy đủ LaTeX và hình**, có `main.tex` làm tệp chính, dùng XeLaTeX trên Overleaf.
5. Biên dịch PDF và kiểm tra mục lục, tham chiếu, công thức, bảng và hình; tránh lỗi tràn lề hoặc ký hiệu thiếu.
6. Sao lưu bản nguồn trước sửa; không tự commit/push Git.
7. Trả lại đường dẫn bộ nguồn, ZIP và PDF, kèm tóm tắt ngắn phần đã sửa.

Không cần chạy lại toàn bộ mô phỏng nếu chỉ biên soạn từ bộ số liệu đã kiểm chứng. Nếu sửa thuật toán hoặc đổi đầu vào thì cần chạy lại phép kiểm tra liên quan và cập nhật kết quả nhất quán.
