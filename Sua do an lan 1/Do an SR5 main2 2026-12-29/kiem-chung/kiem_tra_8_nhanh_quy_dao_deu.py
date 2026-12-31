# Theo doi 8 nhanh IK tren 882 tu the phoi T: va cham (FCL) va gia tri ky di nho nhat. Can: numpy scipy trimesh python-fcl.
# Chay trong thu muc tam; ghi branches.json (da luu thanh kiem_tra_8_nhanh.json).
import sys,json,numpy as np,itertools,csv
from multiprocessing import Pool
U=__import__('os').environ.get('WELDCOM_ROOT',__import__('os').path.expanduser('~/Weldcom_2026')).rstrip('/')+'/'
sys.path.insert(0,U+'Do-an-1---ROKAE-SR5-0.9C-/comparison/src')
import ik_ban_giai_tich as K
import trimesh,fcl
from scipy.spatial.transform import Rotation as Ro
T=np.loadtxt(sys.argv[1],delimiter=',',skiprows=1)
SEED=np.array([2.640762309308077,-0.03260214516182112,2.153812866008137,-2.437374646541162,-0.4660958069607337,0.5109449762633808])
IA=50  # mau tai diem A, dau doan han
N=['base','link1','link2','link3','link4','link5','link6','torch']
def frames(q):
    H=np.eye(4);out=[H.copy()]
    for off,R in [((0,0,.328),K.Rz(q[0])),((0,0,0),K.Ry(q[1])),((.05,0,.4),K.Ry(-q[2])),((-.05,0,.4),K.Rz(q[3])),((0,.136,0),K.Ry(-q[4])),((0,0,.1035),K.Rz(q[5]))]:
        A=np.eye(4);A[:3,:3]=R;A[:3,3]=off;H=H@A;out.append(H.copy())
    A=np.eye(4);A[2,3]=.18;out.append(H@A);return out
def jac(q):
    F=frames(q);p=F[7][:3,3];J=np.zeros((6,6))
    ax=[(1,2,1),(2,1,1),(3,1,-1),(4,2,1),(5,1,-1),(6,2,1)]
    for j,(f,a,s) in enumerate(ax):
        z=s*F[f][:3,a];J[:3,j]=np.cross(z,p-F[f][:3,3]);J[3:,j]=z
    return J
def bvh(m):
    b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(np.array(m.vertices),np.array(m.faces));b.endModel();return b
def init():
    global G,W,TAB
    G=[]
    for n in N[:7]:
        m=trimesh.load(U+'external/rokae_ros2/rokae_description/meshes/xMateSR5/collision/xMateSR5_%s.stl'%n);m.apply_scale(.001);G.append(bvh(m))
    G.append(fcl.Cylinder(.006,.15))
    m=trimesh.load(U+'sr5_welding_demo/generated/workpiece_mm.stl');m.apply_scale(.001)
    W=fcl.CollisionObject(bvh(m),fcl.Transform(np.eye(3),np.array([.5,0,.3])))
    TAB=fcl.CollisionObject(fcl.Box(0.41538762513987015,0.2912229636508301,.05),fcl.Transform(np.eye(3),np.array([.5,0,.271])))
def scene(a):
    q,dist=a
    F=frames(q);O=[]
    for i,g in enumerate(G):
        H=F[i].copy()
        if i==7:H[:3,3]-=.095*H[:3,2]
        O.append(fcl.CollisionObject(g,fcl.Transform(H[:3,:3],H[:3,3])))
    pairs=[(N[i],N[j],O[i],O[j]) for i,j in itertools.combinations(range(8),2) if j-i>1]
    pairs+=[(N[i],n,O[i],o) for i in range(8) for n,o in(('phoi',W),('ban',TAB))]
    hit=[];d=[]
    for a_,b_,x,y in pairs:
        if fcl.collide(x,y,fcl.CollisionRequest(),fcl.CollisionResult())>0:hit.append(a_+'-'+b_)
        elif dist:d.append((fcl.distance(x,y,fcl.DistanceRequest(),fcl.DistanceResult()),a_+'-'+b_))
    return hit,sorted(d)[:3],float(O and min(F[k][2,3] for k in(3,)))
def sols(i):
    R=Ro.from_quat(T[i,4:8]).as_matrix();return K.ik(R,T[i,1:4])
def main():
    with Pool(initializer=init) as P:
        S=P.map(sols,range(len(T)),chunksize=8)
        from collections import Counter
        print('n solutions',Counter(map(len,S)))
        kdl=np.loadtxt(sys.argv[2],delimiter=',',skiprows=1)[:,1:]
        order=sorted(S[IA],key=lambda q:np.degrees(q[0]));res=[]
        for q0 in order:
            Q=[None]*len(T);Q[IA]=q0;ok=True
            for rng in (range(IA+1,len(T)),range(IA-1,-1,-1)):   # theo nhanh ve hai phia tu diem A
                p=q0
                for i in rng:
                    q,d=K.nearest(S[i],p)
                    if q is None or d>.05: ok=False;print('LOST',np.degrees(q0[0]),i,d);break
                    Q[i]=p=q
            if not ok: continue
            Q=np.array(Q);F=np.array([frames(q)[3][2,3] for q in Q])
            sg=[]
            for q in Q:
                J=jac(q);J[:3]/=.919;sg.append(np.linalg.svd(J,compute_uv=0)[-1])
            r=P.map(scene,[(q,k%40==0) for k,q in enumerate(Q)],chunksize=20)
            c=Counter(h for a in r for h in a[0]);nc=sum(bool(a[0]) for a in r)
            dm=sorted(x for a in r for x in a[1])[:1]
            lim=min((Q-K.LIMITS[:,0]).min(),(K.LIMITS[:,1]-Q).min())
            dk=np.degrees(np.abs(Q-kdl[:len(Q)]).max())
            e=dict(q0=np.degrees(q0).round(4).tolist(),n=len(Q),ok=ok,sigA=sg[IA],sigmin=min(sg),imin=int(np.argmin(sg)),q5=np.degrees([Q[:,4].min(),Q[:,4].max()]).tolist(),elbow_z=[F.min(),F.max()],ncol=nc,first=[i for i,a in enumerate(r) if a[0]][:1],colA=r[IA][0],qfirst=[np.degrees(Q[i]).tolist() for i,a in enumerate(r) if a[0]][:1],col=dict(c),dmin=dm,travel=np.degrees(np.abs(np.diff(Q,axis=0)).sum(0)).round(2).tolist(),step=np.degrees(np.abs(np.diff(Q,axis=0)).max()),lim=np.degrees(lim),dkdl=dk)
            res.append(e);print(json.dumps(e))
        json.dump(res,open(sys.argv[3],'w'),indent=1)
if __name__=='__main__':main()
