from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent
s=json.loads((P/'data/summary.json').read_text());ik=s['ik']
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.grid':True,'grid.alpha':.22,'axes.spines.top':False,'axes.spines.right':False})
a=np.loadtxt(P/'data/ik_comparison.csv',delimiter=',',skiprows=1);t=a[:,1]
f,axs=plt.subplots(2,1,figsize=(9,6),layout='constrained')
for ax,col,yl in [(axs[0],-4,'Sai số vị trí TCP (mm)'),(axs[1],-3,'Sai số hướng (độ)')]:
 ax.semilogy(t,np.maximum(a[:,col],1e-16),label='Bán giải tích',color='#087e8b')
 ax.semilogy(t,np.maximum(a[:,col+2],1e-16),label='MoveIt 2 / KDL',color='#c44e19')
 ax.set_ylabel(yl);ax.legend(loc='best');ax.set_xlabel('Thời gian (s)')
f.savefig(P/'figures/ik_pose_errors.png',dpi=190);plt.close(f)
f,axs=plt.subplots(3,2,figsize=(9,7),sharex=True,layout='constrained')
for i,ax in enumerate(axs.flat):
 ax.plot(t,a[:,15+i],lw=1.1,color='#2c5c94');ax.set_title(f'Khớp {i+1}');ax.set_ylabel('Δq (độ)')
for ax in axs[-1]:ax.set_xlabel('Thời gian (s)')
f.savefig(P/'figures/joint_differences.png',dpi=190);plt.close(f)
b=np.loadtxt(P/'data/torch_trajectory_torques.csv',delimiter=',',skiprows=1)
f,axs=plt.subplots(3,2,figsize=(9,7),sharex=True,layout='constrained')
for i,ax in enumerate(axs.flat):
 ax.plot(b[:,0],b[:,19+i],label='Newton–Euler',color='#087e8b',lw=1.6)
 ax.plot(b[::30,0],b[::30,25+i],'+',label='Lagrange',color='#9b2d30',ms=5)
 ax.plot(b[::45,0],b[::45,31+i],'o',label='MuJoCo',color='#2455a4',ms=3,mfc='none')
 ax.set_title(f'Khớp {i+1}');ax.set_ylabel('Mômen (N·m)')
axs[0,0].legend(fontsize=8)
for ax in axs[-1]:ax.set_xlabel('Thời gian (s)')
f.savefig(P/'figures/trajectory_torques.png',dpi=190);plt.close(f)
def sci(x):
 if x==0:return '0'
 v,e=f'{x:.3e}'.split('e');return rf'{v}\times10^{{{int(e)}}}'
def tbl(headers,rows,width='lrr'):
 return '\\begin{center}\\small\n\\begin{tabular}{@{}'+width+'@{}}\\toprule\n'+' & '.join(headers)+r'\\\midrule'+'\n'+'\n'.join(' & '.join(r)+r'\\' for r in rows)+'\n'+r'\bottomrule\end{tabular}\end{center}'+'\n'
x=r'''\section{Kết quả tính toán và so sánh sai số}
\input{fk-jacobian-errors.tex}
\subsection{Các chỉ tiêu đánh giá}
Tư thế mục tiêu là $(R_d,p_d)$. Với mỗi nghiệm IK, dùng FK của MuJoCo làm
bộ kiểm tra độc lập; đồng thời đối chiếu FK tự lập để kiểm tra hai mô hình.
\begin{align}
 e_p(k)&=\|p(q_k)-p_{d,k}\|_2,\\
 e_R(k)&=\|\operatorname{Log}(R(q_k)^TR_{d,k})^\vee\|_2,\\
 \Delta q_i(k)&=q_i^{semi}(k)-q_i^{KDL}(k),\\
 E_{\max}&=\max_{k,i}|e_i(k)|,\qquad
 E_{RMS}=\sqrt{\frac{1}{6N}\sum_{k=1}^N\sum_{i=1}^6 e_i(k)^2}.
\end{align}
Công thức RMSE cuối áp dụng cho sai lệch góc hoặc mômen gộp sáu khớp.
Với sai số vị trí/hướng đã là một số vô hướng tại mỗi mẫu, dùng
$E_{RMS}=\sqrt{N^{-1}\sum_ke(k)^2}$. Sai lệch mômen được tính trên cùng
$(q,\dot q,\ddot q)$; không lấy quỹ đạo khác nhau cho mỗi bộ giải động lực học.
Không dùng phần trăm tương đối khi mômen tham chiếu gần zero.

\subsection{Kết quả IK trên 882 tư thế hàn}
MoveIt 2.12.4 được biên dịch chương trình gọi và chạy lại; KDL giải đủ vị trí
và hướng, sử dụng kiểm tra giới hạn và va chạm. Hai chuỗi nghiệm có cùng
seed đầu và mỗi chuỗi dùng nghiệm trước của chính nó từ điểm thứ hai.
'''
rows=[]
for label,key in [('Bán giải tích: vị trí (mm)','semi_position_mm'),('KDL: vị trí (mm)','kdl_position_mm'),('Bán giải tích: hướng (độ)','semi_orientation_deg'),('KDL: hướng (độ)','kdl_orientation_deg'),('Sai lệch góc hai bộ giải (độ)','joint_gap_deg')]:
 rows.append([label,'$'+sci(ik[key]['max_abs'])+'$','$'+sci(ik[key]['rmse'])+'$'])
x+=tbl(['Chỉ tiêu','Cực đại','RMSE'],rows)
x+=r'''Tại mỗi tư thế tìm thấy tám nghiệm hình học; 882 nghiệm được chọn đều nằm
trong giới hạn khớp. Hai chuỗi nghiệm theo cùng nhánh, nên có thể diễn giải
sai lệch góc nhỏ trong bảng. Nếu chọn khác nhánh, góc có thể khác nhiều dù
hai tư thế TCP đều đúng; khi đó phải ưu tiên $e_p,e_R$ để đánh giá.
KDL đã kiểm tra thêm 5.286 mẫu nội suy và không phát hiện va chạm hoặc vượt
giới hạn. Nghiệm bán giải tích chưa được kiểm tra lại va chạm.

\subsubsection*{Phân tích sai số giữa hai bộ IK}
Sai số cực nhỏ của bán giải tích là sai số số học trên mô hình. KDL có sai
số dư lớn hơn vì dừng theo dung sai; kết quả này không chứng minh robot
thực có độ chính xác tương ứng, cũng không chứng minh một phương pháp
nhanh hơn. Không so thời gian Python với timeout KDL.
'''
x+=tbl(['Khớp',r'Cực đại $|\Delta q_i|$ (độ)',r'RMSE $\Delta q_i$ (độ)'],[[str(i+1),f'{ik["joint_gap_max_deg"][i]:.7f}',f'{ik["joint_gap_rmse_deg"][i]:.7f}'] for i in range(6)])
x+=r'''\begin{figure}[htbp]\centering
\includegraphics[width=.94\textwidth]{../figures/ik_pose_errors.png}
\caption{Sai số tư thế của hai bộ IK, được kiểm tra bằng FK MuJoCo. Trục tung dùng thang log; giá trị dưới $10^{-16}$ được đặt tại ngưỡng này khi vẽ.}
\end{figure}
\begin{figure}[htbp]\centering
\includegraphics[width=.94\textwidth]{../figures/joint_differences.png}
\caption{Sai lệch góc có dấu: nghiệm bán giải tích trừ nghiệm KDL theo thời gian.}
\end{figure}

\subsection{Ví dụ nghiệm tại điểm đầu đường hàn}
Tư thế đầu vào, vị trí tính bằng mét, là
\[
 p_d=\begin{bmatrix}0.49489514\\-0.05870000\\0.30397743\end{bmatrix},\qquad
 R_d\simeq\begin{bmatrix}0&0.79548593&0.60597206\\1&0&0\\0&0.60597206&-0.79548593\end{bmatrix}.
\]
Các số trong ma trận được làm tròn khi in. Kết quả góc (độ):
'''
x+=tbl(['Khớp','Bán giải tích','MoveIt 2/KDL'],[[str(i+1),f'{ik["example"]["q_semi_deg"][i]:.9f}',f'{ik["example"]["q_kdl_deg"][i]:.9f}'] for i in range(6)])
x+=r'''Seed đầu đã gần nghiệm nên sai lệch tại điểm đầu rất nhỏ; bảng cực đại
phía trên được tính trên toàn bộ 882 tư thế, không chỉ ví dụ này.

\subsection{Động lực học trên cùng bộ trạng thái của ba tải}
Dùng 201 trạng thái cho mỗi cấu hình tải, tổng 603 lần đối chiếu. Bộ 201
trạng thái gồm một trạng thái mẫu cố định và 200 trạng thái giả ngẫu nhiên
với hạt giống 20261209; cùng một bộ được dùng cho cả ba tải. Mỗi góc nằm
trong giao của $[-2.5,2.5]$ rad với giới hạn cơ khí tương ứng. Vận tốc lấy
trong $[-2,2]$ rad/s và gia tốc trong $[-5,5]$ rad/s$^2$.
Môi trường là Python 3.12.3, NumPy 1.26.4, SciPy 1.11.4, MuJoCo 3.12.0.

Các bảng sau dùng tensor gốc. Cản nhớt và armature được giữ giống nhau ở
mọi bộ tính; tắt ràng buộc, không có ngoại lực hoặc tiếp xúc.
'''
rows=[]
for key,label in [('bare','Trần'),('torch','Mỏ hàn'),('camera','Camera và gá')]:
 d=s['dynamics'][key]
 rows.append([label,'$'+sci(d['ne_mujoco_Nm']['max_abs'])+'$','$'+sci(d['ne_mujoco_Nm']['rmse'])+'$','$'+sci(d['ne_lagrange_Nm']['max_abs'])+'$'])
x+=tbl(['Tải','NE--MJ max (N.m)','NE--MJ RMSE','NE--Lagrange max'],rows,'lrrr')
x+=r'''NE là Newton--Euler, MJ là MuJoCo; toàn bộ cột sai số có đơn vị N.m.
Sai số của ba tải gần như trùng nhau khi làm tròn vì dùng cùng trạng thái
và cùng các tensor khâu robot. Đây không phải ba bộ ngẫu nhiên khác nhau
như phép thử cũ ngày 08/12. Bảng riêng từng khớp cho cấu hình mỏ hàn:
'''
d=s['dynamics']['torch']
x+=tbl(['Khớp','NE--MuJoCo max (N.m)','NE--MuJoCo RMSE (N.m)'],[[str(i+1),'$'+sci(d['per_joint_max_ne_mj_Nm'][i])+'$','$'+sci(d['per_joint_rmse_ne_mj_Nm'][i])+'$'] for i in range(6)])
x+=r'''\input{dynamics-pairwise.tex}
\subsection{Phân tích sai số do tensor}
Sai khác phần tử tensor lớn nhất giữa dữ liệu gốc và tensor dựng lại từ
mô hình MuJoCo đã biên dịch là $1.0402\times10^{-7}$ kg.m$^2$, ở khâu 2.
Phép chẩn đoán chỉ thay tensor trên một bản sao mô hình Lagrange, rồi tính
lại trên cùng bộ trạng thái. Sai số cực đại Lagrange--MuJoCo khi đó là
'''
x+=tbl(['Tải','Sai số khi dùng tensor đã biên dịch (N.m)'],[[label,'$'+sci(s['dynamics'][key]['compiled_tensor_lagrange_mujoco_Nm']['max_abs'])+'$'] for key,label in [('bare','Robot trần'),('torch','Mỏ hàn'),('camera','Camera và gá')]],'lr')
x+=r'''Đây là bằng chứng cho thấy chênh lệch tensor sau biên dịch là nguồn chính
của sai khác trong phép thử. Kết quả chính vẫn giữ tham số gốc. Sai số
Newton--Euler/Lagrange ở mức $10^{-14}$ N.m thể hiện hai triển khai cơ học
nhất quán, không phải sai số đo mômen trên robot thật.

\subsection{Ví dụ tính mômen sáu khớp}
Với robot gắn mỏ hàn, dùng
\begin{align*}
 q&=[0,30,-60,0,-90,0]^T\quad(\text{độ}),\\
 \dot q&=[0.20,-0.15,0.10,0.25,-0.20,0.30]^T\ \mathrm{rad/s},\\
 \ddot q&=[0.30,-0.20,0.15,-0.10,0.25,-0.30]^T\ \mathrm{rad/s^2}.
\end{align*}
Mômen dưới đây đã gồm armature và giảm chấn, không có ngoại lực.
'''
e=d['example']
x+=tbl(['Khớp','Newton--Euler','Lagrange','MuJoCo'],[[str(i+1)]+[f'{e[k][i]:.9f}' for k in ['tau_ne_Nm','tau_lagrange_Nm','tau_mujoco_Nm']] for i in range(6)],'lrrr')
x+=r'''Đơn vị là N.m, dấu theo chiều dương URDF. Những chênh lệch ở chữ số cuối
có thể không nhìn thấy khi làm tròn; dữ liệu CSV giữ đủ độ chính xác số.

\subsection{Mômen trên quỹ đạo hàn phôi T}
Dùng cùng 882 trạng thái góc từ lần chạy KDL mới. Vận tốc và gia tốc được
ước lượng bằng hai lần \file{numpy.gradient} theo vectơ thời gian thực,
\file{edge_order=2}. Mỗi bộ tính nhận cùng ba vectơ $(q,\dot q,\ddot q)$.
'''
d=s['torch_trajectory']
x+=tbl(['Đối chiếu trên quỹ đạo','Sai số cực đại (N.m)','RMSE (N.m)'],[[label,'$'+sci(d[k]['max_abs'])+'$','$'+sci(d[k]['rmse'])+'$'] for label,k in [('NE--MuJoCo','ne_mujoco_Nm'),('NE--Lagrange','ne_lagrange_Nm')]])
x+=tbl(['Khớp','Mômen yêu cầu cực đại tuyệt đối (N.m)'],[[str(i+1),f'{v:.6f}'] for i,v in enumerate(d['max_abs_tau_Nm'])],'lr')
x+=r'''\begin{figure}[H]\centering
\includegraphics[width=.96\textwidth]{../figures/trajectory_torques.png}
\caption{Mômen trên quỹ đạo phôi T. Ký hiệu Lagrange và MuJoCo được lấy thưa để dễ đọc; phép so sánh sai số dùng đủ 882 mẫu.}
\end{figure}
Các đường gần như chồng nhau. Đây là ước lượng mômen từ mẫu quỹ đạo, chưa
phải log mômen của servo. Các đỉnh nhọn có thể bị ảnh hưởng bởi đạo hàm sai
phân của nghiệm IK. Nội suy tuyến tính giữa các mẫu không có gia tốc liên
tục tại nút, nên cần làm trơn và kiểm tra lại trước khi sử dụng làm lệnh.

\input{trajectory-errors.tex}
\subsection{Kết luận trong phạm vi phép thử}
Hai bộ IK đều tái tạo được đường TCP đã chọn; sai lệch góc nhỏ khi theo cùng
nhánh. Newton--Euler, Lagrange và MuJoCo cho mômen nhất quán trên các trạng
thái và tải đã xét. Không suy rộng thành độ chính xác tuyệt đối của robot,
khả năng tìm mọi nghiệm IK, khả năng tránh va chạm của bộ bán giải tích
hoặc độ chính xác của bộ điều khiển thực.

'''
(P/'report/ket-qua.tex').write_text(x.rstrip()+'\n')
print('Exported figures and result tables.')
