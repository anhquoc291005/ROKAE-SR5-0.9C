import sys; sys.path.insert(0,'/tmp/ws/sr5_analytic'); sys.path.insert(0,'/tmp/ws/sr5_dynamics')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import ik_giai_tich as IK
from newton_euler import NewtonEuler
from dynamics import LagrangeModel
from matplotlib.patches import FancyArrowPatch, Arc
plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3})
OUT='/tmp/rep/'
def chain(q):
    R=IK.Rz(q[0]);P=[np.zeros(3),np.array([0,0,IK.D1])];Rs=[np.eye(3),R.copy()];ax=[np.array([0,0,1.])]
    R=R@IK.Ry(q[1]);ax.append(R[:,1]);P.append(P[-1]+R@[.05,0,.4]);R=R@IK.Ry(-q[2]);ax.append(-R[:,1])
    P.append(P[-1]+R@[-.05,0,.4]);ax.append(R[:,2]);R=R@IK.Rz(q[3]);P.append(P[-1]+R@[0,.136,0])
    R=R@IK.Ry(-q[4]);ax.append(-R[:,1]);P.append(P[-1]+R@[0,0,.1035]);ax.append(R[:,2]);R=R@IK.Rz(q[5]);P.append(P[-1]+R@[0,0,.18])
    return P,ax,R
# ---- Hinh 1: so do khau khop o q=0, hai hinh chieu
P,ax,_=chain(np.zeros(6)); names=['Đế','O1≡O2','O3','O4','O5','O6','TCP']
fig,axs=plt.subplots(1,2,figsize=(10,6.2))
for a,(i,j,lab) in zip(axs,[(0,2,'Nhìn bên (mặt phẳng x–z)'),(1,2,'Nhìn trước (mặt phẳng y–z)')]):
    X=[p[i] for p in P];Z=[p[j] for p in P]
    a.plot(X,Z,'-',color='#555',lw=4,solid_capstyle='round',zorder=1)
    a.scatter(X[1:6],Z[1:6],s=110,c='#1f77b4',zorder=3); a.scatter([X[6]],[Z[6]],s=90,marker='*',c='#d62728',zorder=3)
    for k,(x,z) in enumerate(zip(X,Z)): a.annotate(('O4, O5 (trùng)' if (i==0 and k==3) else '' if (i==0 and k==4) else names[k]),(x,z),xytext=(8,-4),textcoords='offset points',fontsize=9)
    a.set_title(lab); a.set_aspect('equal'); a.set_xlabel('x (m)' if i==0 else 'y (m)'); a.set_ylabel('z (m)')
    a.set_xlim(-.35,.45); a.set_ylim(-.05,1.5)
a=axs[0]
for (z0,z1,xx,t) in [(0,.328,-.12,'0,328'),(.328,.728,-.12,'0,400'),(.728,1.128,-.12,'0,400'),(1.128,1.2315,.25,'0,1035'),(1.2315,1.4115,.25,'0,18 (mỏ hàn)')]:
    a.annotate('',(xx,z0),(xx,z1),arrowprops=dict(arrowstyle='<->',color='g'));a.text(xx-.02,(z0+z1)/2,t,color='g',ha='right' if xx<0 else 'left',va='center',fontsize=8) if xx<0 else a.text(xx+.01,(z0+z1)/2,t,color='g',va='center',fontsize=8)
a.annotate('',(0,.80),(.05,.80),arrowprops=dict(arrowstyle='<->',color='m'));a.text(.06,.80,'0,05',color='m',fontsize=8,va='center')
a=axs[1]; a.annotate('',(0,1.08),(.136,1.08),arrowprops=dict(arrowstyle='<->',color='m'));a.text(.07,1.03,'0,136\n(lệch cổ tay)',color='m',fontsize=8,ha='center',va='top')
txt='Trục khớp: J1 z | J2 y | J3 −y | J4 z | J5 −y | J6 z'
fig.suptitle('Hình 1. Sơ đồ khâu–khớp SR5 ở tư thế q = 0 (đơn vị m)\n'+txt,fontsize=11); fig.tight_layout(); fig.savefig(OUT+'h1_so_do.png',dpi=140); plt.close()
# ---- Hinh 2: hinh hoc IK 3D
q0=np.deg2rad([10,30,-60,20,-70,15]);P,ax,R=chain(q0); p=P[6]; z6=R[:,2]; O5=P[4]; y5=np.sin(q0[5])*R[:,0]+np.cos(q0[5])*R[:,1]
fig=plt.figure(figsize=(8,7));a=fig.add_subplot(projection='3d')
Pa=np.array(P);a.plot(*Pa.T,'-o',color='#555',lw=3,ms=6)
for k,n in enumerate(['','O1','O3','O4','O5','O6','TCP p']): a.text(*(Pa[k]+[0,0,.03]),n,fontsize=9)
def arr(o,d,c,l,s=.18): a.quiver(*o,*(d*s),color=c,lw=2,arrow_length_ratio=.2); a.text(*(o+d*s*1.1),l,color=c,fontsize=10)
arr(p,R[:,2],'b','z6');arr(p,R[:,0],'r','x6',.12);arr(p,R[:,1],'g','y6',.12);arr(O5,y5,'purple','y5(q6)',.2)
a.plot(*np.c_[O5,p],'b--',lw=1)
# cung tron cac vi tri O4 khi q6 thay doi
t=np.linspace(-np.pi,np.pi,100);C=np.array([O5-.136*(np.sin(s)*R[:,0]+np.cos(s)*R[:,1]) for s in t]);a.plot(*C.T,':',color='purple',lw=1.5);a.text(*C[20],'quỹ tích O4(q6)',color='purple',fontsize=8)
th=np.linspace(0,1,2);a.plot([0,.8*np.cos(q0[0])],[0,.8*np.sin(q0[0])],[0,0],'k:',lw=1);a.text(.8*np.cos(q0[0]),.8*np.sin(q0[0]),0,'mặt phẳng q1',fontsize=8)
a.set_xlabel('x');a.set_ylabel('y');a.set_zlabel('z');a.set_box_aspect((1,1,1));a.set_xlim(-.1,.8);a.set_ylim(-.35,.55);a.set_zlim(0,.9);a.view_init(22,-62)
a.set_title('Hình 2. Hình học IK: lùi từ TCP về O5, rồi O4 = O5 − 0,136·y5(q6)\n(ví dụ q = [10, 30, −60, 20, −70, 15]°)',fontsize=10)
fig.tight_layout();fig.savefig(OUT+'h2_ik_hinh_hoc.png',dpi=140);plt.close()
# ---- Hinh 3: bai toan 2 khau phang
v=P[3]-[0,0,.328];vx=np.hypot(v[0],v[1]);vz=v[2];A=np.array([.05,.4]);Bv=np.array([-.05,.4])
fig,a=plt.subplots(figsize=(7,6))
for s3,c,lab in [(1,'#1f77b4','Khuỷu nhánh 1 (q3 = −60°)'),(-1,'#ff7f0e','Khuỷu nhánh 2 (q3 = 31,5°)')]:
    q1,q2,q3=IK.arm(P[3],1,s3); c2,s2=np.cos(q2),np.sin(q2)
    rot=lambda w,t:np.array([w[0]*np.cos(t)+w[1]*np.sin(t),-w[0]*np.sin(t)+w[1]*np.cos(t)])
    J3=rot(A,q2); J4=J3+rot(rot(Bv,-q3),q2)
    a.plot([0,J3[0],J4[0]],[0,J3[1],J4[1]],'-o',color=c,lw=3,label=lab)
a.annotate('',(vx,vz),(0,0),arrowprops=dict(arrowstyle='->',color='k',lw=1.5,ls='--'));a.text(vx/2+.02,vz/2-.04,'v = O4 − O2',fontsize=9)
a.plot([0,0],[0,.45],'k:',lw=1);a.text(.005,.44,'trục z₁',fontsize=8)
a.text(0,0,'  O2 (vai)',va='top',fontsize=9);a.text(vx,vz,'  O4',fontsize=9)
a.set_aspect('equal');a.set_xlabel('r = ‖(vx, vy)‖ (m)');a.set_ylabel('z − 0,328 (m)');a.legend(loc='lower right')
a.set_title('Hình 3. Bài toán 2 khâu phẳng tìm q2, q3\n|a| = |b| = 0,4031 m; hai nghiệm khuỷu',fontsize=10)
fig.tight_layout();fig.savefig(OUT+'h3_hai_khau.png',dpi=140);plt.close()
# ---- Hinh 4: f(q6)
R0,p0=IK.fk(q0);O5=p0-.2835*R0[:,2];g=np.linspace(-np.pi,np.pi,1441)
fig,a=plt.subplots(figsize=(9,4.8))
cols=['#1f77b4','#ff7f0e','#2ca02c','#d62728'];k=0
for s1 in(1,-1):
    for s3 in(1,-1):
        f=[IK._branch(R0,O5,t,s1,s3)[0] for t in g];f=np.array([np.nan if x is None else x for x in f])
        a.plot(np.rad2deg(g),f,color=cols[k],label=f'Vai {"trước" if s1>0 else "sau"}, khuỷu {1 if s3>0 else 2}');k+=1
for s in IK.ik(R0,p0): a.plot(np.rad2deg(s[5]),0,'kx',ms=9,mew=2)
a.axhline(0,color='k',lw=.8);a.set_xlabel('q6 (độ)');a.set_ylabel('f(q6) = z3 · y5');a.legend(fontsize=8,ncol=2)
a.set_title('Hình 4. Phương trình một ẩn f(q6) = 0 trên 4 nhánh: 8 nghiệm (dấu ×)',fontsize=10)
fig.tight_layout();fig.savefig(OUT+'h4_f_q6.png',dpi=140);plt.close()
# ---- Hinh 5: so do luc khau i
fig,a=plt.subplots(figsize=(8,5.5));a.axis('off');a.set_xlim(0,10);a.set_ylim(0,7);a.grid(False)
a.plot([2,8],[2,5],color='#888',lw=14,solid_capstyle='round',alpha=.6)
a.plot(2,2,'o',ms=14,color='#1f77b4');a.plot(8,5,'o',ms=14,color='#1f77b4');a.plot(5.2,3.6,'o',ms=10,color='k')
a.text(1.5,1.4,'Khớp i (Oᵢ)',fontsize=10);a.text(8.1,5.6,'Khớp i+1 (Oᵢ₊₁)',fontsize=10);a.text(5.35,3.2,'C (tâm khối)',fontsize=9)
def A_(x0,y0,dx,dy,c,t,tx=0,ty=0): a.add_patch(FancyArrowPatch((x0,y0),(x0+dx,y0+dy),arrowstyle='-|>',mutation_scale=18,color=c,lw=2)); a.text(x0+dx+tx,y0+dy+ty,t,color=c,fontsize=11)
A_(2,2,-1.2,1.3,'#d62728','fᵢ, nᵢ (từ khâu i−1)',-1.4,.2)
A_(8,5,1.3,-1.0,'#9467bd','−fᵢ₊₁, −nᵢ₊₁ (từ khâu i+1)',-1.0,-.5)
A_(5.2,3.6,0,-1.4,'#2ca02c','mᵢg',.1,-.1)
A_(5.2,3.6,1.6,.4,'#ff7f0e','Fᵢ = mᵢ a_c',.1,0)
a.add_patch(Arc((5.2,3.6),1.3,1.3,theta1=60,theta2=330,color='#ff7f0e',lw=1.5));a.text(4.0,4.4,'Nᵢ = Iᵢαᵢ + ωᵢ×Iᵢωᵢ',color='#ff7f0e',fontsize=10)
A_(2,2,1.1,-.9,'k','zᵢ (trục khớp)',.1,-.3)
a.text(0.2,6.6,'Lượt TIẾN (khâu 1→6): ωᵢ, αᵢ, aᵢ, a_c  →  Fᵢ, Nᵢ',fontsize=10,color='#1f77b4')
a.text(0.2,6.15,'Lượt LÙI (khâu 6→1): fᵢ = Fᵢ + fᵢ₊₁ ;  nᵢ = Nᵢ + r_c×Fᵢ + nᵢ₊₁ + rᵢ₊₁×fᵢ₊₁ ;  τᵢ = zᵢ·nᵢ',fontsize=10,color='#d62728')
a.set_title('Hình 5. Sơ đồ lực – mômen tác dụng lên khâu i (Newton–Euler)',fontsize=11)
fig.tight_layout();fig.savefig(OUT+'h5_so_do_luc.png',dpi=140);plt.close()
# ---- Hinh 6: thanh phan momen
lg=LagrangeModel('torch','/tmp/ws/sr5_dynamics/inputs/parameters.json')
q=np.deg2rad([0,30,-60,0,-90,0]);qd=np.array([.2,-.15,.1,.25,-.2,.3]);qdd=np.array([.3,-.2,.15,-.1,.25,-.3])
r=lg.evaluate(q,qd,qdd);x=np.arange(6);w=.2
fig,(a,b)=plt.subplots(1,2,figsize=(11,4.6),gridspec_kw=dict(width_ratios=[1,1.4]))
a.bar(x-.2,r['g'],.4,label='Trọng lực g(q)',color='#1f77b4');a.bar(x+.2,r['tau'],.4,label='Tổng τ',color='#444')
a.set_xticks(x,[f'K{i+1}' for i in x]);a.set_ylabel('N·m');a.axhline(0,color='k',lw=.8);a.legend(fontsize=8);a.set_title('Trọng lực chiếm gần hết mômen',fontsize=10)
for k,(v,lab,c) in enumerate([(r['inertial'],'Quán tính M·q̈','#ff7f0e'),(r['c'],'Coriolis/ly tâm C·q̇','#2ca02c'),(r['rotor']+r['damping'],'Armature + damping','#9467bd')]):
    b.bar(x+(k-1)*w,v,w,label=lab,color=c)
b.set_xticks(x,[f'K{i+1}' for i in x]);b.set_ylabel('N·m');b.axhline(0,color='k',lw=.8);b.legend(fontsize=8);b.set_title('Các thành phần động (thang phóng to)',fontsize=10)
fig.suptitle('Hình 6. Các thành phần mômen ở trạng thái ví dụ (robot có mỏ hàn)',fontsize=11)
fig.tight_layout();fig.savefig(OUT+'h6_thanh_phan.png',dpi=140);plt.close()
print({k:np.round(r[k],4) for k in ['g','inertial','c','rotor','damping','tau']})
