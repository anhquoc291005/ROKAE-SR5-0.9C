#!/usr/bin/env python3
"""Recheck report data without modifying the original ket_qua.json.
Run from any directory using the project's NumPy/SciPy/MuJoCo environment.
"""
import hashlib
import json
import platform
import sys
import time
from pathlib import Path
import numpy as np
import scipy
import mujoco
from scipy.spatial.transform import Rotation
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'sr5_analytic'), str(ROOT / 'sr5_dynamics')]
import ik_giai_tich as IK
from newton_euler import NewtonEuler
from dynamics import LagrangeModel
T = np.loadtxt(ROOT/'sr5_welding_demo/generated/targets.csv', delimiter=',', skiprows=1)
Q = np.loadtxt(ROOT/'sr5_welding_demo/results/trajectory.csv', delimiter=',', skiprows=1)
assert len(T) == len(Q)
assert np.allclose(T[:, 0], Q[:, 0], atol=1e-9, rtol=0)
metrics = []
for row, qrow in zip(T, Q):
    R, p = Rotation.from_quat(row[4:8]).as_matrix(), row[1:4]
    qm = qrow[1:]
    start = time.perf_counter()
    sols = IK.ik(R, p)
    elapsed = time.perf_counter() - start
    qa, gap = IK.nearest(sols, qm)
    assert qa is not None
    Ra, pa = IK.fk(qa)
    Rm, pm = IK.fk(qm)
    metrics.append([len(sols), gap, np.linalg.norm(pa-p), Rotation.from_matrix(Ra.T@R).magnitude(),
                    np.linalg.norm(pm-p), Rotation.from_matrix(Rm.T@R).magnitude(), elapsed,
                    bool(np.all((qa >= IK.LIMITS[:,0]) & (qa <= IK.LIMITS[:,1])))])
arr = np.array(metrics)
out = {'environment': {'python': platform.python_version(), 'numpy': np.__version__,
                       'scipy': scipy.__version__, 'mujoco': mujoco.__version__},
       'scope': 'Stored KDL trajectory; constraints disabled for inverse dynamics; no new MoveIt run.',
       'ik': {'samples':len(T), 'solutions_min':int(arr[:,0].min()), 'solutions_max':int(arr[:,0].max()),
              'joint_gap_deg':float(np.rad2deg(arr[:,1].max())), 'analytic_position_mm':float(arr[:,2].max()*1e3),
              'analytic_rotation_deg':float(np.rad2deg(arr[:,3].max())), 'kdl_position_mm':float(arr[:,4].max()*1e3),
              'kdl_rotation_deg':float(np.rad2deg(arr[:,5].max())), 'analytic_mean_ms':float(arr[:,6].mean()*1e3),
              'selected_solutions_within_limits':int(arr[:,7].sum())}}
rng = np.random.default_rng(0)
for name in ('bare','torch','camera'):
    ne = NewtonEuler(ROOT/'sr5_dynamics/inputs/parameters.json', name)
    lg = LagrangeModel(name, ROOT/'sr5_dynamics/inputs/parameters.json')
    m = mujoco.MjModel.from_xml_path(str(ROOT/f'sr5_dynamics/inputs/{name}.xml'))
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    states = [(np.deg2rad([0,30,-60,0,-90,0]), np.array([.2,-.15,.1,.25,-.2,.3]), np.array([.3,-.2,.15,-.1,.25,-.3]))]
    states += [(rng.uniform(-2.5,2.5,6),rng.uniform(-2,2,6),rng.uniform(-5,5,6)) for _ in range(200)]
    records=[]
    for q,qd,qdd in states:
        start=time.perf_counter(); a=ne.tau(q,qd,qdd); tn=time.perf_counter()-start
        start=time.perf_counter(); b=lg.evaluate(q,qd,qdd)['tau']; tl=time.perf_counter()-start
        d.qpos[:],d.qvel[:],d.qacc[:]=q,qd,qdd
        start=time.perf_counter(); mujoco.mj_inverse(m,d); tm=time.perf_counter()-start
        records.append([np.max(np.abs(a-d.qfrc_inverse)),np.max(np.abs(a-b)),tn,tl,tm])
    ar=np.array(records)
    out[name]={'samples':len(states),'ne_mujoco_error_Nm':float(ar[:,0].max()),'ne_lagrange_error_Nm':float(ar[:,1].max()),
               'mean_us':dict(zip(('ne','lagrange','mujoco'),(ar[:,2:].mean(axis=0)*1e6).tolist())),
               'example_tau_Nm':ne.tau(*states[0]).tolist()}
paths=['sr5_analytic/ik_giai_tich.py','sr5_analytic/newton_euler.py','sr5_dynamics/dynamics.py',
       'sr5_dynamics/inputs/parameters.json','sr5_welding_demo/generated/targets.csv',
       'sr5_welding_demo/results/trajectory.csv']+[f'sr5_dynamics/inputs/{x}.xml' for x in ('bare','torch','camera')]
out['sha256']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in paths}
Path(__file__).with_name('verification.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in out.items() if k!='sha256'},indent=2))
