#!/usr/bin/env python3
"""Diagnostic only: compare with MuJoCo-compiled tensors on the same states."""
import copy
import json
import sys
from pathlib import Path
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'sr5_dynamics'))
from dynamics import LagrangeModel,inertia_matrix,rpy_rotation
rng=np.random.default_rng(0)
out={'mujoco':mujoco.__version__,'purpose':'Diagnostic using compiled tensors; original parameters unchanged.'}
for name in ('bare','torch','camera'):
    m=mujoco.MjModel.from_xml_path(str(ROOT/f'sr5_dynamics/inputs/{name}.xml'))
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d=mujoco.MjData(m)
    lg=LagrangeModel(name,ROOT/'sr5_dynamics/inputs/parameters.json')
    lg.bodies=copy.deepcopy(lg.bodies)
    diffs={}
    for body in lg.bodies:
        bid=m.body(body['name']).id
        mat=np.zeros(9); mujoco.mju_quat2Mat(mat,m.body_iquat[bid]); R=mat.reshape(3,3)
        tensor=R@np.diag(m.body_inertia[bid])@R.T
        Ri=rpy_rotation(body['inertial_rpy'])
        diffs[body['name']]=float(np.max(np.abs(tensor-Ri@inertia_matrix(body['inertia'])@Ri.T)))
        body['inertia']=[tensor[0,0],tensor[1,1],tensor[2,2],tensor[0,1],tensor[0,2],tensor[1,2]]
        body['inertial_rpy']=[0,0,0]
    states=[(np.deg2rad([0,30,-60,0,-90,0]),[.2,-.15,.1,.25,-.2,.3],[.3,-.2,.15,-.1,.25,-.3])]
    states += [(rng.uniform(-2.5,2.5,6),rng.uniform(-2,2,6),rng.uniform(-5,5,6)) for _ in range(200)]
    err=0.
    for q,v,a in states:
        d.qpos[:],d.qvel[:],d.qacc[:]=q,v,a
        mujoco.mj_inverse(m,d)
        err=max(err,float(np.max(np.abs(lg.evaluate(q,v,a)['tau']-d.qfrc_inverse))))
    out[name]={'tensor_differences_kg_m2':diffs,'compiled_tensor_torque_error_Nm':err}
Path(__file__).with_name('inertia_diagnostic.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
