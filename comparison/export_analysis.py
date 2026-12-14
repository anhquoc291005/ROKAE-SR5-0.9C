#!/usr/bin/env python3
"""Generate the pairwise error tables from saved, verified numerical results."""
from pathlib import Path
import json
import numpy as np
P=Path(__file__).resolve().parent
s=json.loads((P/'data/summary.json').read_text())
k=json.loads((P/'data/kinematics_validation.json').read_text())

def num(x):
    if x==0:return '0'
    a,b=f'{x:.3e}'.split('e')
    return rf'{a}\times10^{{{int(b)}}}'

def table(title, rows):
    return '\\begin{table}[H]\n\\centering\\small\n\\caption{'+title+'}\n'+r'\begin{tabularx}{\textwidth}{@{}Yrr@{}}\toprule'+'\nChỉ tiêu & Cực đại & RMSE'+r'\\\midrule'+'\n'+'\n'.join(label+' & $'+num(d['max_abs'])+'$ & $'+num(d['rmse'])+r'$\\' for label,d in rows)+'\n'+r'\bottomrule\end{tabularx}\end{table}'+'\n'

x=r'''\subsection{So sánh động học thuận và Jacobi tại cùng góc khớp}
Phép kiểm tra ngày 14/12/2026 sử dụng đủ 882 bộ góc KDL trên phôi T.
Tích D--H của bảng trong báo cáo được đổi dấu khớp bằng $S$ và nhân biến đổi
cuối đã nêu; FK URDF độc lập, MoveIt và MuJoCo cùng trả tư thế TCP trong hệ đế.
Đây là so sánh cách tính tại cùng $q$, khác với sai số IK so với tư thế đích.
Với vị trí, dùng chuẩn Euclid; với hướng, dùng góc của phép quay tương đối.
'''
rows=[]
for label,prefix in [('D--H / URDF','dh_urdf'),('URDF / MoveIt','urdf_moveit'),('URDF / MuJoCo','urdf_mujoco')]:
    rows.extend([(label+' vị trí (m)',k['errors'][prefix+'_position_m']),(label+' hướng (rad)',k['errors'][prefix+'_rotation_rad'])])
x+=table('Sai khác động học thuận trên cùng 882 cấu hình.',rows)
x+=r'''\subsubsection*{Phân tích sai số động học thuận}
Sai khác cỡ $10^{-16}$--$10^{-15}$ phù hợp với tích lũy làm tròn khi nhân
ma trận theo thứ tự khác nhau. Phải đổi đúng hệ cuối, chiều khớp 2 và 6 và
độ dời TCP trước khi so sánh. Nếu bỏ các phép đổi này, sai khác là sai mô
hình/quy ước, không thể giải thích bằng dung sai bộ giải. Mã ký hiệu cũng
được thay số ở 102 cấu hình độc lập, sai khác vị trí dưới $10^{-15}$ m.
Bộ D--H trong tài liệu minh họa cũ dùng cách gán trục khác; chỉ so tư thế
sau khi chuyển về cùng hệ, không so trực tiếp từng hàng tham số.

Ma trận Jacobi hình học được biểu diễn trong hệ đế, hàng tịnh tiến trước,
hàng quay sau. Đối chiếu với MoveIt, MuJoCo và sai phân trung tâm có bước
$h=10^{-6}$ rad. RMSE được tính riêng trên 18 phần tử của mỗi khối và 882
mẫu, tránh cộng các đại lượng khác đơn vị.
'''
rows=[]
for label,prefix in [('URDF / MoveIt','jacobian_urdf_moveit'),('URDF / MuJoCo','jacobian_urdf_mujoco'),('URDF / sai phân','jacobian_urdf_finite_difference')]:
    rows.extend([(label+r': $J_v$ (m/rad)',k['errors'][prefix+'_linear_m_per_rad']),(label+r': $J_\omega$ (rad/rad)',k['errors'][prefix+'_angular_rad_per_rad'])])
x+=table('Sai khác Jacobi, tách riêng khối tịnh tiến và khối quay.',rows)
x+=r'''\subsubsection*{Phân tích sai số Jacobi}
Cách tính hình học tự lập và hai thư viện trùng nhau gần độ chính xác máy.
Sai phân có sai số lớn hơn do đồng thời có sai số cắt cụt $O(h^2)$ và
sai số làm tròn bị khuếch đại khi chia cho $h$. Giảm $h$ tùy ý không bảo đảm
kết quả tốt hơn. Sự phù hợp của $J$ không thay cho kiểm tra điều kiện kỳ dị;
khi một giá trị kỳ dị nhỏ, một sai số tư thế nhỏ vẫn có thể gây bước khớp lớn.
'''
(P/'report/fk-jacobian-errors.tex').write_text(x)
rows=[]
for name,label in [('bare','Trần'),('torch','Mỏ hàn'),('camera','Camera và gá')]:
    for pair,key in [('NE / Lagrange','ne_lagrange_Nm'),('NE / MuJoCo','ne_mujoco_Nm'),('Lagrange / MuJoCo','lagrange_mujoco_Nm')]:
        rows.append((label+': '+pair,s['dynamics'][name][key]))
x=table('Sai số đầy đủ từng cặp phương pháp trên 201 trạng thái/tải (N.m).',rows)
x+=r'''\subsubsection*{Phân tích sai số giữa từng cặp phương pháp động lực học}
Newton--Euler và Lagrange dùng cùng tensor gốc, nhưng đi từ hai cách triển
khai độc lập (đệ quy lực--mômen và năng lượng/Jacobi). Sai số cỡ $10^{-14}$
N.m xác nhận tính nhất quán số trên tập thử. Cả hai cặp so với MuJoCo có
sai số cỡ $10^{-7}$ N.m; việc chúng gần bằng nhau phù hợp với một nguồn sai
khác chung từ tensor đã biên dịch, được kiểm tra riêng ở mục tiếp theo.
Không dùng sai số phần trăm tại khớp có mômen gần zero. Bộ 201 trạng thái
có vận tốc/gia tốc lớn hơn các quỹ đạo hàn, nên không chuyển ngưỡng kiểm tra
của quỹ đạo hoặc bộ 52 trạng thái sang bộ này mà bỏ qua miền thử.
'''
(P/'report/dynamics-pairwise.tex').write_text(x)
rows=[]
for pair,key in [('NE / MuJoCo, phôi T (09/12)','ne_mujoco_Nm'),('NE / Lagrange, phôi T (09/12)','ne_lagrange_Nm'),('Lagrange / MuJoCo, phôi T (09/12)','lagrange_mujoco_Nm')]:
    rows.append((pair,s['torch_trajectory'][key]))
for name,label in [('tee','T'),('v_path','V')]:
    a=np.loadtxt(P.parent/'dynamics/results'/f'{name}_torques.csv',delimiter=',',skiprows=1)
    err=a[:,-6:]
    rows.append((f'Lagrange / MuJoCo, bộ ban đầu {label}',dict(max_abs=float(np.abs(err).max()),rmse=float(np.sqrt(np.mean(err**2))))))
x=r'\subsection{Phân tích sai số mômen trên quỹ đạo}'+'\n'
x+=table('Sai số mômen trên các quỹ đạo, cùng trạng thái cho từng cặp (N.m).',rows)
x+=r'''Trên quỹ đạo chậm, đóng góp quán tính và hạng vận tốc nhỏ nên ảnh hưởng
của chênh lệch tensor giảm so với tập ngẫu nhiên. Sai số nhỏ giữa các bộ
không đo sai số của phép lấy đạo hàm: cả ba nhận cùng vận tốc và gia tốc
sai phân nên cùng chịu sai số đầu vào đó. Xấp xỉ đạo hàm hai lần có thể
khuếch đại nhiễu nghiệm IK theo bậc $1/h^2$, đặc biệt quanh đoạn dừng và biên.
Muốn đánh giá sai số mômen vật lý cần xét thêm độ nhạy theo bước lấy mẫu,
quỹ đạo trơn, sai lệch tải, tâm khối, quán tính, ma sát và dữ liệu đo thực.
Bộ V có 1.969 mẫu; bộ T có 882 mẫu. Không gộp hai quỹ đạo thành một RMSE
rồi dùng để xếp hạng phương pháp. Các phép so sánh ở đây là động lực học
nghịch, không phải sai số bám của bộ điều khiển PD.
'''
(P/'report/trajectory-errors.tex').write_text(x)
# Repository report includes the exact same generated tables.
for filename in ['fk-jacobian-errors','dynamics-pairwise','trajectory-errors']:
    (P.parent/'bao_cao/chuong'/f'{filename}.tex').write_text((P/'report'/f'{filename}.tex').read_text())
print('Exported FK, Jacobian, all torque pairs and trajectory error analyses.')
