#!/usr/bin/env python3
"""So sánh: IK giải tích vs MoveIt2 (KDL); Newton-Euler vs Lagrange vs MuJoCo.
Chạy từ thư mục gốc Weldcom_2026:
  .venv-ros-mujoco/bin/python sr5_analytic/so_sanh.py
"""
import sys, time, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
HERE = Path(__file__).resolve().parent
WS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent
sys.path[:0] = [str(HERE), str(WS/'sr5_dynamics')]
import ik_giai_tich as IK
from newton_euler import NewtonEuler
out = {}

# ---------- 1. IK giải tích vs MoveIt2 (KDLKinematicsPlugin) ----------
T = np.loadtxt(WS/'sr5_welding_demo/generated/targets.csv', delimiter=',', skiprows=1)
Q = np.loadtxt(WS/'sr5_welding_demo/results/trajectory.csv', delimiter=',', skiprows=1)[:, 1:]
dq, e_an, e_mv, e_mv_rot, nsol, dt = [], [], [], [], [], []
for row, qm in zip(T, Q):
    R = Rot.from_quat(row[4:8]).as_matrix(); p = row[1:4]
    t0 = time.perf_counter(); sols = IK.ik(R, p); dt.append(time.perf_counter()-t0)
    qa, d = IK.nearest(sols, qm)
    nsol.append(len(sols)); dq.append(d)
    e_an.append(np.linalg.norm(IK.fk(qa)[1]-p))
    Rm, pm = IK.fk(qm); e_mv.append(np.linalg.norm(pm-p))
    e_mv_rot.append(Rot.from_matrix(Rm.T@R).magnitude())
out['ik'] = dict(diem=len(T), so_nghiem_min=int(min(nsol)), so_nghiem_max=int(max(nsol)),
    lech_khop_max_do=float(np.rad2deg(max(dq))),
    sai_so_vitri_giaitich_max_mm=float(max(e_an)*1e3),
    sai_so_vitri_moveit_max_mm=float(max(e_mv)*1e3),
    sai_so_huong_moveit_max_do=float(np.rad2deg(max(e_mv_rot))),
    thoi_gian_ik_tb_ms=float(np.mean(dt)*1e3))

# ---------- 2. Động lực học: Newton-Euler vs Lagrange vs MuJoCo ----------
import mujoco
from dynamics import LagrangeModel
rng = np.random.default_rng(0)
for model in ('bare', 'torch', 'camera'):
    ne = NewtonEuler(WS/'sr5_dynamics/inputs/parameters.json', model)
    lg = LagrangeModel(model, WS/'sr5_dynamics/inputs/parameters.json')
    m = mujoco.MjModel.from_xml_path(str(WS/f'sr5_dynamics/inputs/{model}.xml'))
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    e_mj, e_lg, tn, tl, tm = [], [], [], [], []
    states = [(np.deg2rad([0, 30, -60, 0, -90, 0]), [.2, -.15, .1, .25, -.2, .3], [.3, -.2, .15, -.1, .25, -.3])]
    states += [(rng.uniform(-2.5, 2.5, 6), rng.uniform(-2, 2, 6), rng.uniform(-5, 5, 6)) for _ in range(200)]
    for q, qd, qdd in states:
        t0 = time.perf_counter(); a = ne.tau(q, qd, qdd); tn.append(time.perf_counter()-t0)
        t0 = time.perf_counter(); b = lg.evaluate(q, qd, qdd)['tau']; tl.append(time.perf_counter()-t0)
        d.qpos[:], d.qvel[:], d.qacc[:] = q, qd, qdd
        t0 = time.perf_counter(); mujoco.mj_inverse(m, d); tm.append(time.perf_counter()-t0)
        e_mj.append(np.max(np.abs(a-d.qfrc_inverse))); e_lg.append(np.max(np.abs(a-b)))
    q, qd, qdd = states[0]
    out[f'dyn_{model}'] = dict(trang_thai=len(states),
        tau_mau_NE_Nm=np.round(ne.tau(q, qd, qdd), 6).tolist(),
        sai_so_NE_vs_MuJoCo_max_Nm=float(max(e_mj)), sai_so_NE_vs_Lagrange_max_Nm=float(max(e_lg)),
        thoi_gian_us=dict(newton_euler=np.mean(tn)*1e6, lagrange=np.mean(tl)*1e6, mujoco=np.mean(tm)*1e6))

print(json.dumps(out, indent=1, ensure_ascii=False))
(HERE/'ket_qua.json').write_text(json.dumps(out, indent=1, ensure_ascii=False))
