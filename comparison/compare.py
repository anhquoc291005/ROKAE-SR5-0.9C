#!/usr/bin/env python3
"""Reproducible SR5 comparison using fresh MoveIt results and independent physics."""
from pathlib import Path
import sys,json,hashlib,copy,platform,subprocess
from datetime import datetime, timezone
import numpy as np
import scipy
from scipy.spatial.transform import Rotation
import mujoco
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'src'))
import ik_ban_giai_tich as IK
from newton_euler import NewtonEuler
from dynamics import LagrangeModel,inertia_matrix,rpy_rotation
DATA=HERE/'data';DATA.mkdir(exist_ok=True)
def save(name,arr,cols):
    np.savetxt(DATA/name,np.asarray(arr),delimiter=',',header=','.join(cols),comments='',fmt='%.17g')
def stats(x):
    x=np.asarray(x)
    return {'max_abs':float(np.max(np.abs(x))),'rmse':float(np.sqrt(np.mean(x*x))),
            'mean_abs':float(np.mean(np.abs(x)))}
def rot_err(R,Rd):return float(Rotation.from_matrix(R.T@Rd).magnitude())
T=np.loadtxt(HERE/'inputs/targets.csv',delimiter=',',skiprows=1)
Q=np.loadtxt(HERE/'moveit/results/trajectory.csv',delimiter=',',skiprows=1)
assert T.shape[0]==Q.shape[0] and Q.shape[1]==7
assert np.allclose(T[:,0],Q[:,0],rtol=0,atol=1e-12)
summary=json.loads((HERE/'moveit/results/summary.json').read_text());assert summary['success']
model=mujoco.MjModel.from_xml_path(str(HERE/'inputs/torch.xml'));d=mujoco.MjData(model)
bid=model.body('welding_tcp').id
seed=np.array([2.640762309308077,-.03260214516182112,2.153812866008137,-2.437374646541162,-.4660958069607337,.5109449762633808])
qa_prev=seed.copy();rows=[];QA=[];counts=[];fk_discrepancy=[];matched_gap=[]
for idx,(target,qr) in enumerate(zip(T,Q)):
    R=Rotation.from_quat(target[4:8]).as_matrix();p=target[1:4];qk=qr[1:]
    solutions=IK.ik(R,p)
    qa,gap=IK.nearest(solutions,qa_prev)
    assert qa is not None,f'No legal analytic solution at {idx}'
    assert np.all(qa>=IK.LIMITS[:,0]) and np.all(qa<=IK.LIMITS[:,1])
    qm,_=IK.nearest(solutions,qk)
    matched_gap.append(qm-qk)
    QA.append(qa);counts.append(len(solutions))
    errs=[]
    for q in (qa,qk):
        d.qpos[:]=q;mujoco.mj_kinematics(model,d)
        Rm=d.xmat[bid].reshape(3,3);pm=d.xpos[bid]
        Rf,pf=IK.fk(q)
        fk_discrepancy.append([np.linalg.norm(pm-pf),np.linalg.norm(Rm-Rf)])
        errs.extend([np.linalg.norm(pm-p)*1000,np.rad2deg(rot_err(Rm,R))])
    rows.append([idx,target[0],len(solutions),*qa,*qk,*np.rad2deg(qa-qk),*errs])
    qa_prev=qa
    if (idx+1)%200==0:print(f'IK {idx+1}/{len(T)}',flush=True)
QA=np.array(QA);rows=np.array(rows);dq=np.rad2deg(QA-Q[:,1:])
save('ik_comparison.csv',rows,['index','time_s','geometric_solutions']+[f'q_semi_{i}_rad' for i in range(1,7)]+[f'q_kdl_{i}_rad' for i in range(1,7)]+[f'dq_{i}_deg' for i in range(1,7)]+['position_semi_mm','rotation_semi_deg','position_kdl_mm','rotation_kdl_deg'])
out={'date':'2026-12-09','verified_at_utc':datetime.now(timezone.utc).isoformat(),'robot':'ROKAE xMateSR5 URDF, torch TCP +0.18 m',
     'environment':{'python':platform.python_version(),'numpy':np.__version__,'scipy':scipy.__version__,'mujoco':mujoco.__version__},
     'ik':{'samples':len(T),'selection':'Shared fixed initial seed; each solver uses its own previous solution afterwards.',
           'error_reference':'Independent MuJoCo FK at welding_tcp, compared to target.',
           'geometric_solutions_min':min(counts),'geometric_solutions_max':max(counts),
           'semi_position_mm':stats(rows[:,-4]),'semi_orientation_deg':stats(rows[:,-3]),
           'kdl_position_mm':stats(rows[:,-2]),'kdl_orientation_deg':stats(rows[:,-1]),
           'joint_gap_deg':stats(dq),'joint_gap_max_deg':np.max(np.abs(dq),axis=0).tolist(),
           'joint_gap_rmse_deg':np.sqrt(np.mean(dq*dq,axis=0)).tolist(),
           'max_step_semi_deg':float(np.max(np.abs(np.rad2deg(np.diff(QA,axis=0))))),
           'max_step_kdl_deg':float(np.max(np.abs(np.rad2deg(np.diff(Q[:,1:],axis=0))))),
           'fk_crosscheck_max_m':float(np.max(np.array(fk_discrepancy)[:,0])),
           'fk_crosscheck_max_R_fro':float(np.max(np.array(fk_discrepancy)[:,1])),
           'selected_within_limits':len(T),'semi_collision_checked':False,
           'kdl_validation':summary,'example':{'target_xyz_m':T[0,1:4].tolist(),'target_R':Rotation.from_quat(T[0,4:8]).as_matrix().tolist(),
           'q_semi_deg':np.rad2deg(QA[0]).tolist(),'q_kdl_deg':np.rad2deg(Q[0,1:]).tolist()}},'dynamics':{}}
try:out['environment']['moveit_packages']=subprocess.check_output(['dpkg-query','-W','-f=${Package} ${Version}\n','ros-jazzy-moveit-kinematics','ros-jazzy-moveit-core'],text=True).strip().splitlines()
except (FileNotFoundError,subprocess.CalledProcessError):out['environment']['moveit_packages']='not available on this host'
# The same legal random states are used for all payload configurations.
rng=np.random.default_rng(20261209)
lo=np.maximum(IK.LIMITS[:,0],-2.5);hi=np.minimum(IK.LIMITS[:,1],2.5)
q0=np.deg2rad([0,30,-60,0,-90,0]);v0=np.array([.2,-.15,.1,.25,-.2,.3]);a0=np.array([.3,-.2,.15,-.1,.25,-.3])
states=[(q0,v0,a0)]+[(rng.uniform(lo,hi),rng.uniform(-2,2,6),rng.uniform(-5,5,6)) for _ in range(200)]
save('dynamic_states.csv',np.array([np.r_[q,v,a] for q,v,a in states]),[f'{s}{j}' for s in ('q','qd','qdd') for j in range(1,7)])
out['dynamic_design']={'states_per_model':len(states),'same_states_for_all_models':True,'seed':20261209,'q_lower_rad':lo.tolist(),'q_upper_rad':hi.tolist(),'qd_range_rad_s':[-2,2],'qdd_range_rad_s2':[-5,5],'constraints':'disabled','external_wrench':'zero'}
params=json.loads((HERE/'inputs/parameters.json').read_text())
assert all(np.allclose(j['rpy'],0) for j in params['joints'])
for name in ('bare','torch','camera'):
    ne=NewtonEuler(HERE/'inputs/parameters.json',name);lg=LagrangeModel(name,HERE/'inputs/parameters.json')
    assert all(np.allclose(b['inertial_rpy'],0) for b in lg.bodies)
    m=mujoco.MjModel.from_xml_path(str(HERE/f'inputs/{name}.xml'))
    m.opt.disableflags|=mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    md=mujoco.MjData(m)
    compiled=copy.deepcopy(lg);tensor_error={}
    for b in compiled.bodies:
        id=m.body(b['name']).id;rot=np.zeros(9);mujoco.mju_quat2Mat(rot,m.body_iquat[id]);rot=rot.reshape(3,3)
        I=rot@np.diag(m.body_inertia[id])@rot.T
        tensor_error[b['name']]=float(np.max(np.abs(I-inertia_matrix(b['inertia']))))
        b['inertia']=[I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]];b['inertial_rpy']=[0,0,0]
    records=[];ec=[];component=[]
    for i,(q,v,a) in enumerate(states):
        tn=ne.tau(q,v,a);ld=lg.evaluate(q,v,a);tl=ld['tau']
        md.qpos[:]=q;md.qvel[:]=v;md.qacc[:]=a;mujoco.mj_inverse(m,md);tm=md.qfrc_inverse.copy()
        Mc=np.zeros((6,6));mujoco.mj_fullM(m,md,Mc)
        component.append([np.max(np.abs(Mc-ld['M_effective'])),np.max(np.abs(md.qfrc_bias-ld['c']-ld['g'])),np.max(np.abs(md.qfrc_passive+ld['damping']))])
        ec.append(compiled.evaluate(q,v,a)['tau']-tm)
        records.append([i,*q,*v,*a,*tn,*tl,*tm,*(tn-tm),*(tn-tl)])
    records=np.array(records);err_mj=records[:,-12:-6];err_lg=records[:,-6:]
    save(f'dynamics_{name}.csv',records,['index']+[f'{s}{j}' for s in ('q','qd','qdd','tau_ne_','tau_lg_','tau_mj_','err_ne_mj_','err_ne_lg_') for j in range(1,7)])
    out['dynamics'][name]={'samples':len(states),'ne_mujoco_Nm':stats(err_mj),'ne_lagrange_Nm':stats(err_lg),'lagrange_mujoco_Nm':stats(records[:,25:31]-records[:,31:37]),
       'per_joint_max_ne_mj_Nm':np.max(np.abs(err_mj),axis=0).tolist(),'per_joint_rmse_ne_mj_Nm':np.sqrt(np.mean(err_mj**2,axis=0)).tolist(),
       'compiled_tensor_lagrange_mujoco_Nm':stats(ec),'tensor_max_error_kg_m2':max(tensor_error.values()),
       'M_effective_max_error_kg_m2':float(np.max(np.array(component)[:,0])),
       'bias_max_error_Nm':float(np.max(np.array(component)[:,1])),
       'passive_max_error_Nm':float(np.max(np.array(component)[:,2])),
       'example':{'q_deg':np.rad2deg(q0).tolist(),'qd_rad_s':v0.tolist(),'qdd_rad_s2':a0.tolist(),'tau_ne_Nm':records[0,19:25].tolist(),'tau_lagrange_Nm':records[0,25:31].tolist(),'tau_mujoco_Nm':records[0,31:37].tolist()}}
    assert np.max(np.abs(err_lg))<1e-11
    print(name,out['dynamics'][name]['ne_mujoco_Nm'],flush=True)
# All solvers receive precisely the same sampled KDL trajectory for the torque comparison.
t=Q[:,0];q=Q[:,1:];v=np.gradient(q,t,axis=0,edge_order=2);a=np.gradient(v,t,axis=0,edge_order=2)
ne=NewtonEuler(HERE/'inputs/parameters.json','torch');lg=LagrangeModel('torch',HERE/'inputs/parameters.json')
m=mujoco.MjModel.from_xml_path(str(HERE/'inputs/torch.xml'));m.opt.disableflags|=mujoco.mjtDisableBit.mjDSBL_CONSTRAINT;md=mujoco.MjData(m)
rec=[]
for ti,qi,vi,ai in zip(t,q,v,a):
    tn=ne.tau(qi,vi,ai);tl=lg.evaluate(qi,vi,ai)['tau'];md.qpos[:]=qi;md.qvel[:]=vi;md.qacc[:]=ai;mujoco.mj_inverse(m,md);tm=md.qfrc_inverse.copy()
    rec.append([ti,*qi,*vi,*ai,*tn,*tl,*tm,*(tn-tm)])
rec=np.array(rec)
save('torch_trajectory_torques.csv',rec,['time_s']+[f'{s}{j}' for s in ('q','qd','qdd','tau_ne_','tau_lg_','tau_mj_','err_ne_mj_') for j in range(1,7)])
out['torch_trajectory']={'samples':len(t),'duration_s':float(t[-1]-t[0]),'derivatives':'numpy.gradient twice, actual time, edge_order=2','ne_mujoco_Nm':stats(rec[:,-6:]),'ne_lagrange_Nm':stats(rec[:,19:25]-rec[:,25:31]),'lagrange_mujoco_Nm':stats(rec[:,25:31]-rec[:,31:37]),'max_abs_tau_Nm':np.max(np.abs(rec[:,19:25]),axis=0).tolist()}
paths=list((HERE/'src').glob('*.py'))+list((HERE/'inputs').glob('*'))+[HERE/'compare.py',HERE/'moveit/results/trajectory.csv',HERE/'moveit/results/fk.csv',HERE/'moveit/results/summary.json',HERE/'moveit/kinematics.cpp',HERE/'moveit/build/sr5_demo']
out['sha256']={str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths if p.is_file()}
(DATA/'summary.json').write_text(json.dumps(out,indent=2,ensure_ascii=False)+'\n')
print('COMPLETE',flush=True)
