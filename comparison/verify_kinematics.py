#!/usr/bin/env python3
"""Validate report DH, independent URDF FK/Jacobian, MoveIt and MuJoCo at identical q."""
from pathlib import Path
import sys, json
import numpy as np
from scipy.spatial.transform import Rotation
import mujoco
P = Path(__file__).resolve().parent
sys.path[:0] = [str(P/'src'), str(P.parent/'forward_kinematics')]
import ik_ban_giai_tich as ik
from fk import Robot

def stats(x):
    x = np.asarray(x)
    return dict(max_abs=float(np.max(np.abs(x))), rmse=float(np.sqrt(np.mean(x*x))))

def dh(t,d,a,alpha):
    c,s,C,S=np.cos(t),np.sin(t),np.cos(alpha),np.sin(alpha)
    return np.array([[c,-s*C,s*S,a*c],[s,c*C,-c*S,a*s],[0,S,C,d],[0,0,0,1.]])

def report_fk(q):
    b=np.arctan2(.4,.05)
    theta=q*np.array([1,-1,1,1,1,-1])+[0,b,-b,0,0,0]
    T=np.eye(4)
    for row in zip(theta,[.328,0,0,.4,-.136,.1035],[0,np.hypot(.4,.05),-.05,0,0,0],[np.pi/2,0,-np.pi/2,np.pi/2,np.pi/2,0]):
        T=T@dh(*row)
    return T@np.array([[1,0,0,0],[0,-1,0,0],[0,0,-1,-.387],[0,0,0,1.]])

qlog=np.loadtxt(P/'moveit/results/trajectory.csv',delimiter=',',skiprows=1)
fklog=np.loadtxt(P/'moveit/results/fk.csv',delimiter=',',skiprows=1)
jlog=np.loadtxt(P/'moveit/results/jacobian.csv',delimiter=',',skiprows=1)
robot=Robot(P/'inputs/sr5_torch.urdf')
m=mujoco.MjModel.from_xml_path(str(P/'inputs/torch.xml'));d=mujoco.MjData(m)
bid=m.body('welding_tcp').id
errors={k:[] for k in ['dh_urdf_position_m','dh_urdf_rotation_rad','urdf_moveit_position_m','urdf_moveit_rotation_rad','urdf_mujoco_position_m','urdf_mujoco_rotation_rad','jacobian_urdf_moveit','jacobian_urdf_mujoco','jacobian_urdf_finite_difference']}
for k,(_, *q) in enumerate(qlog):
    q=np.array(q);T,J,_=robot.fk_jacobian(q);Td=report_fk(q)
    d.qpos[:]=q;mujoco.mj_forward(m,d)
    for prefix,pos,rot in [('dh_urdf',Td[:3,3],Td[:3,:3]),('urdf_moveit',fklog[k,2:5],Rotation.from_quat(fklog[k,5:9]).as_matrix()),('urdf_mujoco',d.xpos[bid],d.xmat[bid].reshape(3,3))]:
        errors[prefix+'_position_m'].append(np.linalg.norm(T[:3,3]-pos))
        errors[prefix+'_rotation_rad'].append(Rotation.from_matrix(T[:3,:3].T@rot).magnitude())
    jp,jr=np.zeros((3,6)),np.zeros((3,6))
    mujoco.mj_jac(m,d,jp,jr,d.xpos[bid],bid)
    errors['jacobian_urdf_mujoco'].append(J-np.vstack([jp,jr]))
    errors['jacobian_urdf_moveit'].append(J-jlog[k,2:38].reshape(6,6))
    h=1e-6;Jfd=np.empty((6,6))
    for j in range(6):
        delta=np.eye(6)[j]*h
        plus=robot.fk_jacobian(q+delta)[0];minus=robot.fk_jacobian(q-delta)[0]
        Jfd[:3,j]=(plus[:3,3]-minus[:3,3])/(2*h)
        Jfd[3:,j]=Rotation.from_matrix(plus[:3,:3]@minus[:3,:3].T).as_rotvec()/(2*h)
    errors['jacobian_urdf_finite_difference'].append(J-Jfd)
for key in list(errors):
    if key.startswith('jacobian_'):
        values=np.asarray(errors.pop(key))
        errors[key+'_linear_m_per_rad']=values[:,:3,:]
        errors[key+'_angular_rad_per_rad']=values[:,3:,:]
checks=[]
for angle in [0,15,-180,180]:
    q=np.deg2rad([0,30,-60,20,-70,angle]);R,p=ik.fk(q)
    nearest,_=ik.nearest(ik.ik(R,p),q)
    assert nearest is not None and np.max(np.abs(nearest-q))<1e-8
    checks.append(dict(q6_deg=angle,max_joint_error_rad=float(np.max(np.abs(nearest-q)))))
assert not ik.ik(np.eye(3),np.array([10.,10.,10.]))
assert ik.nearest([np.array([0,0,np.pi,0,0,0])],np.zeros(6))[0] is None
summary=dict(samples=len(qlog),jacobian_order='linear xyz then angular xyz; world frame',finite_difference_step_rad=1e-6,
             rmse='Pose: over samples; Jacobian: separate linear/angular blocks, over 18 entries and samples.',errors={k:stats(v) for k,v in errors.items()},boundary_checks=checks)
for key,v in summary['errors'].items():
    assert v['max_abs']<(1e-8 if 'finite_difference' in key else 1e-10),(key,v)
summary['passed']=True
(P/'data/kinematics_validation.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
