import json,sys
from pathlib import Path
import numpy as np
ROOT=Path.cwd()
sys.path[:0]=[str(ROOT/'sr5_analytic'),str(ROOT/'sr5_dynamics')]
import ik_giai_tich as ik
from newton_euler import NewtonEuler
from dynamics import LagrangeModel
from scipy.spatial.transform import Rotation
S=np.diag([1,-1,1,1,1,-1]);beta=np.arctan2(.4,.05)
def dh(q):
    q=S@q;T=np.eye(4)
    for th,d,a,al in zip(q+[0,beta,-beta,0,0,0],[.328,0,0,.4,-.136,.1035],[0,np.hypot(.4,.05),-.05,0,0,0],[np.pi/2,0,-np.pi/2,np.pi/2,np.pi/2,0]):
        c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
        T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
    return T
mx=np.zeros(2)
for q in np.random.default_rng(8).uniform(-2,2,(100,6)):
    R,p=ik.fk(q);T=dh(q)
    mx=np.maximum(mx,[np.linalg.norm(T[:3,3]+T[:3,:3]@[0,0,-.387]-p),np.linalg.norm(T[:3,:3]@np.diag([1,-1,-1])-R)])
assert max(mx)<1e-14
out={'dh':{'samples':100,'position_m':mx[0],'rotation_matrix_norm':mx[1]},'component_checks':{}}
q=np.deg2rad([0,30,-60,0,-90,0]);qd=np.array([.2,-.15,.1,.25,-.2,.3]);qdd=np.array([.3,-.2,.15,-.1,.25,-.3])
for model in ['bare','torch','camera']:
    ne=NewtonEuler(ROOT/'sr5_dynamics/inputs/parameters.json',model)
    lg=LagrangeModel(model,ROOT/'sr5_dynamics/inputs/parameters.json')
    ref=lg.evaluate(q,qd,qdd)
    g=ne.tau(q,np.zeros(6),np.zeros(6))
    M=np.column_stack([ne.tau(q,np.zeros(6),ei)-g-ne.arm*ei for ei in np.eye(6)])
    c=ne.tau(q,qd,np.zeros(6))-g-ne.damp*qd
    err={'M':float(np.max(np.abs(M-ref['M']))),'g':float(np.max(np.abs(g-ref['g']))),'c':float(np.max(np.abs(c-ref['c'])))}
    assert max(err.values())<1e-12,err
    out['component_checks'][model]=err
row=np.loadtxt(ROOT/'sr5_welding_demo/generated/targets.csv',delimiter=',',skiprows=1)[0]
qr=np.loadtxt(ROOT/'sr5_welding_demo/results/trajectory.csv',delimiter=',',skiprows=1)[0,1:]
R=Rotation.from_quat(row[4:8]).as_matrix();p=row[1:4];qa,_=ik.nearest(ik.ik(R,p),qr)
O5=p-(ik.DT+ik.D5)*R[:,2];y5=np.sin(qa[5])*R[:,0]+np.cos(qa[5])*R[:,1];O4=O5-ik.D4Y*y5
arm=ik.arm(O4,-1,-1)
assert np.max(np.abs(ik.wrap(np.array(arm)-qa[:3])))<1e-12
out['ik_example']={'p_m':p.tolist(),'R':R.tolist(),'q_deg':np.rad2deg(qa).tolist(),'O5_m':O5.tolist(),'O4_m':O4.tolist(),'y5':y5.tolist(),'position_error_m':float(np.linalg.norm(ik.fk(qa)[1]-p))}
path=ROOT/'outputs/bao_cao_sr5_latex/kiem-chung/additions_verification.json'
path.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
