import sys; sys.path.insert(0,'/tmp/ws/sr5_analytic'); sys.path.insert(0,'/tmp/rep')
import numpy as np, ik_giai_tich as IK
from scipy.spatial.transform import Rotation as Rot
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
BETA=np.arctan2(.4,.05);A=np.array([0,np.hypot(.05,.4),-.05,0,0,0]);D=np.array([.328,0,0,.4,-.136,.1035]);AL=np.deg2rad([-90,180,-90,90,-90,0]);OFF=np.array([0,-BETA,-BETA,0,0,0])
def dh(q):
    T=np.eye(4);F=[T.copy()]
    for a,d,al,th in zip(A,D,AL,np.asarray(q)+OFF):
        c,s,ca,sa=np.cos(th),np.sin(th),np.cos(al),np.sin(al);T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]]);F.append(T.copy())
    return F
q0=np.deg2rad([10,30,-60,20,-70,15]);R,p=IK.fk(q0);T=dh(q0)[-1];
print('DH vs URDF flange pos',T[:3,3], p-0.18*R[:,2],'rot err',np.abs(T[:3,:3]-R).max())
for _ in range(50):
    q=np.random.uniform(-3,3,6);R1,p1=IK.fk(q);T=dh(q)[-1];assert np.allclose(T[:3,3],p1-.18*R1[:,2]) and np.allclose(T[:3,:3],R1)
print('DH ok 50 random')
print('p mm',p*1000,'RPY zyx deg (gamma,beta,alpha)',Rot.from_matrix(R).as_euler('ZYX',degrees=True))
lim=np.rad2deg(IK.LIMITS)
sols=IK.ik(R,p)
for s in sols:
    ok=all(lim[j,0]<=np.rad2deg(s[j])<=lim[j,1] for j in range(6));print(np.round(np.rad2deg(s),3),ok)
print('----')
qh=np.deg2rad([0,30,-60,0,-90,0])
pE=np.array([600,150,350])/1000; phi=[20,30,180]
Rt=Rot.from_euler('ZYX',phi,degrees=True).as_matrix(); print('R\n',np.round(Rt,4))
sols=IK.ik(Rt,pE); print(len(sols))
best=None
for s in sols:
    s2,_=IK.nearest([s],qh); ok=all(lim[j,0]<=np.rad2deg(s2[j])<=lim[j,1] for j in range(6)); d=np.linalg.norm(s2-qh)
    print(np.round(np.rad2deg(s2),3),ok,round(d,3), np.linalg.norm(IK.fk(s2)[1]-pE))
print('====')
W=[IK.wrap(s) for s in sols]; W.sort(key=lambda s:np.linalg.norm(IK.wrap(s-qh)))
for k,s in enumerate(W): print(k+1,np.round(np.rad2deg(s),2),round(np.linalg.norm(IK.wrap(s-qh)),3))
qs=W[0]
F=dh(qs); P=np.array([f[:3,3] for f in F]); tcp=P[-1]+.18*F[-1][:3,2]; P=np.vstack([P,tcp])*1000
rng=np.random.default_rng(1); Q=rng.uniform(lim[:,0],lim[:,1],(6000,6)); Q[:,3:]=0
Wk=np.array([IK.fk(np.deg2rad(q))[1] for q in Q])*1000; Wk=Wk[Wk[:,2]>0]
fig=plt.figure(figsize=(8,7));a=fig.add_subplot(projection='3d')
a.scatter(*Wk.T,s=3,c='0.55',alpha=.5,label='Không gian thao tác')
a.plot(*P.T,'-o',color='#d62728',lw=4,ms=6,label='Các khâu robot')
for k,n in enumerate(['O0','O1','O2','O3','O4','O5','O6','TCP']):
    if k in (0,1,3,4,6): a.text(*(P[k]+[0,0,30]),n,fontsize=9)
a.scatter(*(pE*1000),s=180,marker='*',c='b',label='Điểm đích',zorder=5)
a.set_xlabel('X (mm)');a.set_ylabel('Y (mm)');a.set_zlabel('Z (mm)');a.legend(loc='upper left',fontsize=8)
a.set_xlim(-900,900);a.set_ylim(-900,900);a.set_zlim(0,1400);a.view_init(20,-55)
a.set_title('Hình 7. Không gian thao tác và cấu hình SR5 tại nghiệm được chọn\nq_E = [600, 150, 350] mm, φ = [20°, 30°, 180°]',fontsize=10)
fig.tight_layout();fig.savefig('/home/user/hinh/h7_ket_qua_ik.png',dpi=140)
