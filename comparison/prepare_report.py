from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
src=(ROOT/'archive/analytic_2026-12-08/report/thuat-toan.tex').read_text()
intro=r'''\section{Rà soát báo cáo humanoid mẫu và xác định bài toán SR5}
Tài liệu mẫu là đồ án \emph{Berkeley Humanoid Robot} của Lê Nguyễn Ngọc Vũ,
tháng 02/2026, có trong thư mục Weldcom. Chương 4, trang in 41--63, trình bày
chuỗi chân sáu bậc tự do, chuỗi tay năm bậc tự do, bảng D--H, động học thuận,
vận tốc và động học ngược. Cách tổ chức từ mô hình tới phương trình và ví dụ
số được dùng làm tham khảo cho đồ án SR5. Thông số hình học và tải của
humanoid không được chuyển sang mô hình SR5.

\subsection{Các điểm cần hiệu chỉnh trong tài liệu mẫu}
Ở trang in 52, lời giải Newton--Raphson được mô tả như một bước giảm nhanh
nhất theo gradient. Bước Newton thực chất giải hệ phương trình tuyến tính
hóa; nó không đồng nhất với phương pháp gradient âm và không tự bảo đảm
sai số giảm sau mọi bước.

Kiểm tra độc lập ví dụ chân robot bằng bảng D--H ở trang in 43 và các góc
in ở trang 52:
\[
 q=[86.7306,0,51.6615,97.3276,-45,15]^T\quad(\text{độ}).
\]
Với $d_1=115$, $d_2=75$, $a_3=150$, $a_4=160$, $a_5=60$, $d_6=50$ mm,
phép nhân D--H chuẩn cho
\[
 p_{FK}=[7.033001,123.118569,299.074888]^T\ \mathrm{mm}.
\]
So với mục tiêu $[15,120,300]^T$ mm, sai số vị trí là $8.605485$ mm.
Kết quả này sử dụng đúng bảng và góc đã in, chưa giả định biến đổi đế hoặc
TCP bổ sung không được nêu. Vì vậy ví dụ trong mẫu chưa đủ để khẳng định
đã đạt chính xác tư thế đích. Không đánh giá sai số hướng khi chưa thống
nhất thứ tự góc Euler của ví dụ.

Ở trang in 63, không thể kết luận có nhiều nghiệm chỉ vì cánh tay có năm
biến khớp: tay năm bậc tự do nói chung không đáp ứng một tư thế sáu chiều
tùy ý. Phải xét số ràng buộc tác vụ độc lập và tính khả thi. Trong tài liệu
mẫu không tìm thấy phần thiết lập $M,C,g$ và kiểm chứng mômen đầy đủ tương
đương yêu cầu ở đây. Phần động lực học SR5 dưới đây được xây dựng từ thông
số khâu, tâm khối và tensor của mô hình SR5.

\subsection{Hai hướng tính toán được so sánh}
\begin{center}\small
\begin{tabularx}{\textwidth}{@{}p{0.17\textwidth}YY@{}}\toprule
Bài toán & Tự lập công thức & Triển khai trong phần mềm\\\midrule
Động học ngược & Hình học theo nhánh và giải một ẩn bằng Brent: \emph{bán giải tích}. & MoveIt 2/KDL: lặp số với bước khớp giải bằng SVD.\\
Động lực học ngược & Newton--Euler đệ quy; Lagrange để đối chiếu chéo. & MuJoCo: tính ma trận quán tính, lực thiên lệch và động lực học nghịch.\\\bottomrule
\end{tabularx}\end{center}
``Đại số'' không phải tên của một phương pháp đối lập với ``giải tích''
trong hai phần mềm. Cấu hình hiện tại của MoveIt 2 sử dụng KDL, là bộ giải
số~\cite{moveit-config}. MuJoCo cũng thực hiện các thuật toán cơ học, gồm
RNE cho lực thiên lệch và CRB cho ma trận quán tính~\cite{mujoco-computation}.
So sánh đúng là giữa các cách triển khai trên cùng mô hình và điều kiện.

Bản tính này dùng robot ROKAE xMateSR5 của đồ án: đế cố định, sáu khớp quay,
TCP mỏ hàn cách mặt bích 0.18 m. Ngày 09/12/2026 đã biên dịch và chạy lại
mã MoveIt 2/KDL trên 882 tư thế đường hàn phôi T. Ba mô hình tải của phép
thử động lực học là robot trần, robot gắn mỏ hàn và robot gắn camera cùng gá.
Các phiên bản, đầu vào, mã băm và kết quả chi tiết lưu trong bộ dữ liệu đi kèm.

'''
a=src.index(r'\section{Mô hình hình học');b=src.index(r'\section{Kết quả định lượng')
body=src[a:b]
start=body.index(r'\subsection{Chọn nghiệm và giới hạn của mã hiện tại}')
end=body.index(r'\section{Động lực học giải tích')
selection=r'''\subsection{Chọn nhánh liên tục và kiểm tra giới hạn}
Bộ tính giữ nguyên cách giảm một ẩn, bổ sung nhận nghiệm gần zero tại cả
hai đầu ô lưới và bắt buộc lọc giới hạn trước khi chọn đại diện góc. Ngưỡng
nhận đầu mút là $|f|\leq10^{-12}$; sau đó vẫn phải kiểm tra FK. Đại diện
$\q+2\pi\vect k$ chỉ được chấp nhận nếu tất cả các khớp trong giới hạn:
\begin{equation}\label{eq:select}
 \q^*=\arg\min_{\q\in\mathcal S,\ \vect k\in\mathbb Z^6}
 \|\q+2\pi\vect k-\q_{ref}\|_\infty,
 \quad \q_{min}\leq\q+2\pi\vect k\leq\q_{max}.
\end{equation}
Nếu một khớp không có đại diện hợp lệ, loại cả nghiệm. Ở điểm đầu, hai bộ
giải dùng chung seed cố định của bài hàn. Từ điểm thứ hai, mỗi bộ giải dùng
nghiệm trước của chính nó; bộ bán giải tích không lấy nghiệm KDL tại từng
điểm làm tham chiếu. Nhờ đó có thể đánh giá hai chuỗi nghiệm được theo dõi
riêng rẽ trên cùng đường TCP.

Nghiệm bán giải tích được chấp nhận khi sai số vị trí của FK tự lập nhỏ hơn
$10^{-9}$ m và $\|R(q)-R_d\|_F<10^{-9}$. Bộ thử đã kiểm tra các trường hợp
$q_6=0,15,\pm180^\circ$, loại nghiệm vượt giới hạn và một tư thế ngoài tầm với.
Quét 720 khoảng vẫn có thể bỏ sót nghiệm tiếp xúc trục hoành, hai nghiệm
trong một ô hoặc miền khả thi quá hẹp; không bảo đảm tìm đủ mọi nghiệm.
Kiểm tra nghiệm tại đầu mút không giải quyết hết các miền suy biến.
Bản bán giải tích chưa kiểm tra va chạm, còn KDL sử dụng callback kiểm tra
va chạm trong chương trình gọi. Vì thế kết quả ở đây là đối chiếu hình học,
không thay cho kiểm chứng vận hành quỹ đạo bán giải tích.

'''
body=body[:start]+selection+body[end:]
body=body.replace('Mã chia $[-\\pi,\\pi]$', 'Bộ tính chia $[-\\pi,\\pi]$')
body=body.replace('Phiên bản mã tham chiếu cũng không tự chứng minh phiên bản nhị phân đã sinh\nCSV nếu thiếu log build.', 'Trong lần thử này, chương trình gọi được biên dịch lại với MoveIt 2.12.4 đang cài trên máy; log build, log chạy và phiên bản gói được lưu kèm kết quả.')
body=body.replace('Cần bổ sung bộ lọc bắt buộc trước khi sử dụng.', 'Đã lọc giới hạn; chưa kiểm tra va chạm.')
body=body.replace('Script đối chiếu Python đọc kết quả\nKDL từ CSV, không gọi lại MoveIt 2 và không đo thời gian KDL.', 'Chương trình C++ được chạy mới để sinh CSV, sau đó Python đọc CSV để đối chiếu. Báo cáo này không dùng timeout để so sánh tốc độ hai bộ giải.')
a=body.index('Nếu cần so sánh với một plugin');b=body.index(r'\section{So sánh với động lực học MuJoCo}')
body=body[:a]+body[b:]
body=body.replace('Các trạng thái ngẫu nhiên có thể nằm ngoài giới hạn cơ khí vì mục đích là\nkiểm tra phương trình khi ràng buộc bị tắt.', 'Các góc ngẫu nhiên được lấy trong giao của miền $[-2.5,2.5]$ rad với giới hạn từng khớp. Tuy các góc hợp lệ, bộ trạng thái ngẫu nhiên không được kiểm tra va chạm.')
body=body.replace(r'\file{NewtonEuler.tau()}',r'\file{NewtonEuler.tau()}')
# Sources match the copied implementation; the report contains formulas, not source dumps.
repro=r'''\section{Cách đọc và tái tạo kết quả}
\file{data/ik_comparison.csv} lưu hai chuỗi góc, sai lệch từng khớp và sai
số tư thế. Các tệp \file{data/dynamics_bare.csv},
\file{data/dynamics_torch.csv}, \file{data/dynamics_camera.csv} lưu trạng thái,
ba vectơ mômen và các sai lệch có dấu. \file{data/dynamic_states.csv} lưu
cùng tập trạng thái dùng cho cả ba tải. Quỹ đạo mômen nằm ở
\file{data/torch_trajectory_torques.csv}.

Từ thư mục gốc kho GitHub, chạy
\begin{quote}\small\ttfamily
.venv-ros-mujoco/bin/python\par
outputs/sr5\_comparison\_2026-12-09/compare.py
\end{quote}
Hai dòng trên là một lệnh liên tiếp. Script đọc kết quả KDL mới đã được lưu;
để chạy lại chính KDL, dùng hướng dẫn ở \file{HUONG_DAN.txt} trong gói tính
toán. Việc chạy KDL cần ROS 2/MoveIt và nguồn robot được cố định trong sources.json. Các phép
tính Python về IK và động lực học dùng đầu vào đã đóng gói, không cần mesh.

Không thay đổi tham số hoặc CSV của các lần báo cáo trước. Bộ giải bán giải
tích được sao chép vào \file{src/ik_ban_giai_tich.py} và hiệu chỉnh kiểm tra
đầu mút/giới hạn; các bộ Newton--Euler và Lagrange là bản sao của môđun đã
có. Mã băm trong \file{data/summary.json} gắn kết số liệu với đúng phiên bản
mã và mô hình. Chọn XeLaTeX để biên dịch \file{report/main.tex}.
'''
bib=src[src.index(r'\begin{thebibliography}'):]
bib=bib.replace('08/12/2026','09/12/2026').replace('tài liệu phiên bản 4.1.0','tài liệu chính thức').replace('https://mujoco.readthedocs.io/en/4.1.0/computation/index.html','https://mujoco.readthedocs.io/en/stable/computation/index.html')
bib=bib.replace(r'\end{thebibliography}',r'''\bibitem{humanoid} Lê Nguyễn Ngọc Vũ, \emph{Berkeley Humanoid Robot},
Đồ án Thiết kế hệ thống cơ khí -- Cơ điện tử thông minh, Trường Cơ khí,
Đại học Bách khoa Hà Nội, 02/2026; Chương 4, trang in 41--63.
\end{thebibliography}''')
intro=intro.replace('tháng 02/2026, có trong thư mục Weldcom.',r'tháng 02/2026, có trong thư mục Weldcom~\cite{humanoid}.')
(HERE/'report/thuat-toan.tex').write_text(intro+body+r'\input{ket-qua.tex}'+'\n'+repro+bib)
main=(ROOT/'archive/analytic_2026-12-08/report/main.tex').read_text().replace(r'\usepackage{amsmath,amssymb,bm}',r'\usepackage{amsmath,amssymb,bm,graphicx,float}')
main=main.replace('ROKAE SR5 • Thuật toán IK và động lực học','ROKAE SR5 • Tính toán và so sánh sai số')
main=main.replace('Thuật toán động học ngược\\par và động lực học giải tích','Tính động học ngược\\par và động lực học SR5')
main=main.replace('Xây dựng công thức, giả mã và đối chiếu','Giải thích công thức và so sánh sai số')
start=main.index(r'\textbf{Cơ sở biên soạn.}');end=main.index(r'\end{minipage}',start)
main=main[:start]+r'''\textbf{Nội dung.} Rà soát báo cáo humanoid mẫu; lập công thức cho robot
SR5; chạy lại MoveIt 2/KDL; đối chiếu Newton--Euler, Lagrange và MuJoCo.
\par\medskip
\textbf{Phạm vi.} So sánh tính toán trên cùng mô hình. Sai số vị trí,
sai số hướng, sai lệch góc khớp và sai số mômen được đánh giá riêng;
không suy ra độ chính xác của robot thực từ sai số số học.
'''+main[end:]
main=main.replace('Ngày 08 tháng 12 năm 2026','Ngày 09 tháng 12 năm 2026')
(HERE/'report/main.tex').write_text(main)
print('Prepared report formulas and review.')
