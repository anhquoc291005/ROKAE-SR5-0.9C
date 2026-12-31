#!/usr/bin/env python3
"""Van toc, gia toc khop tinh bang giai tich (q' = J^-1 x', q'' = J^-1 (x'' - J' q')) tu nghiem IK ban giai tich,
va mom khop theo Newton-Euler, Lagrange, MuJoCo cho hai duong han. So voi cach cu: sai phan hai lan nghiem KDL.
Dung: momen_giai_tich.py <tee|v_path> <targets.csv> <trajectory.csv cua KDL> <thu muc ra>"""
import sys, os, json
from pathlib import Path
import numpy as np, mujoco
from scipy.spatial.transform import Rotation
W = Path(os.environ.get('WELDCOM_ROOT', Path.home()/'Weldcom_2026')); D = W/'Do-an-1---ROKAE-SR5-0.9C-'
sys.path[:0] = [str(D/'comparison/src'), str(D/'dynamics'), str(Path(__file__).parent)]
import ik_ban_giai_tich as IK
from newton_euler import NewtonEuler
from dynamics import LagrangeModel
import quy_dao_deu as TQ, quy_dao_chu_v as VQ
SEED = np.array([2.640762309308077,-.03260214516182112,2.153812866008137,-2.437374646541162,-.4660958069607337,.5109449762633808])
kind, ft, fk, out = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4]); out.mkdir(exist_ok=True, parents=True)
T = np.loadtxt(ft, delimiter=',', skiprows=1); K = np.loadtxt(fk, delimiter=',', skiprows=1)
t, P, QT = T[:, 0], T[:, 1:4], T[:, 4:8]; assert np.allclose(t, K[:, 0], atol=1e-9)
if kind == 'tee':
    d, v, a = TQ.law(t); e = np.array([0, 1., 0])
    A = np.array([.49489513970604065, -.0587, .3039774296472833])
    X, Xd, Xdd = A+d[:, None]*e, v[:, None]*e, a[:, None]*e
else:
    s = json.load(open(D/'trajectory/v_path/generated/scene.json')); c = np.array(s['tcp_endpoints_world_m'])
    X, Xd, Xdd = VQ.law(t, c)
assert np.abs(X-P).max() < 1e-9, np.abs(X-P).max()
lg = LagrangeModel('torch', D/'dynamics/inputs/parameters.json'); ne = NewtonEuler(D/'dynamics/inputs/parameters.json', 'torch')
m = mujoco.MjModel.from_xml_path(str(D/'dynamics/inputs/torch.xml')); m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
md = mujoco.MjData(m); bid = m.body('welding_tcp').id
def jac(q):
    """J hinh hoc cua TCP (he de) va dJ[k] = dao ham rieng theo q_k, dung quy tac nhan."""
    fr, o, z, do, dz = lg.kinematics(q); R, p, dR, dp = fr[-1]; l = np.array([0, 0, .18])
    pt = p+R@l; dpt = dp+dR@l; J = np.zeros((6, 6)); dJ = np.zeros((6, 6, 6))
    for j in range(6):
        J[:3, j] = np.cross(z[j], pt-o[j]); J[3:, j] = z[j]
        dJ[:, :3, j] = np.cross(dz[j], pt-o[j])+np.cross(z[j], dpt-do[j]); dJ[:, 3:, j] = dz[j]
    return J, dJ
q = []; ref = K[0, 1:7] if kind != 'tee' else SEED; ns = []
for i in range(len(t)):
    S = IK.ik(Rotation.from_quat(QT[i]).as_matrix(), P[i]); x, g = IK.nearest(S, ref); assert x is not None and (i == 0 or g < .05), (i, g)
    q.append(x); ref = x; ns.append(len(S))
q = np.array(q); qk = K[:, 1:7]
qd, qdd, sg, cond = np.zeros_like(q), np.zeros_like(q), [], []
for i in range(len(t)):
    J, dJ = jac(q[i]); qd[i] = np.linalg.solve(J, np.r_[Xd[i], 0, 0, 0])
    Jd = np.einsum('kab,k->ab', dJ, qd[i]); qdd[i] = np.linalg.solve(J, np.r_[Xdd[i], 0, 0, 0]-Jd@qd[i])
    Js = J.copy(); Js[:3] /= .919; sv = np.linalg.svd(Js, compute_uv=0); sg.append(sv[-1]); cond.append(sv[0]/sv[-1])
def mj(q, v, a):
    md.qpos[:] = q; md.qvel[:] = v; md.qacc[:] = a; mujoco.mj_inverse(m, md); return md.qfrc_inverse.copy()
def tau(q, v, a, alls=False):
    n = np.array([ne.tau(*x) for x in zip(q, v, a)])
    return (n, np.array([lg.evaluate(*x)['tau'] for x in zip(q, v, a)]), np.array([mj(*x) for x in zip(q, v, a)])) if alls else n
gr = lambda x: np.gradient(x, t, axis=0, edge_order=2)
tn, tl, tm = tau(q, qd, qdd, True)
vk = gr(qk); ak = gr(vk); tk = tau(qk, vk, ak)             # cach cu
vs = gr(q); as_ = gr(vs); ts = tau(q, vs, as_)             # IK ban giai tich, van sai phan
tg = tau(q, 0*q, 0*q)
st = lambda x: dict(max=float(np.abs(x).max()), rmse=float(np.sqrt(np.mean(x**2))))
def pose(q):
    r = []
    for i, x in enumerate(q):
        md.qpos[:] = x; mujoco.mj_kinematics(m, md); r.append((np.linalg.norm(md.xpos[bid]-P[i])*1000, np.degrees(Rotation.from_matrix(md.xmat[bid].reshape(3, 3).T@Rotation.from_quat(QT[i]).as_matrix()).magnitude())))
    return np.array(r)
es, ek = pose(q), pose(qk); step = np.linalg.norm(np.diff(P, axis=0), axis=1)
hold = np.abs(np.diff(qk, axis=0)).max(1) == 0             # KDL giu nguyen goc khop cu
R = dict(n=len(t), T=t[-1], nsol=[min(ns), max(ns)], semi_mm=st(es[:, 0]), semi_deg=st(es[:, 1]), kdl_mm=st(ek[:, 0]), kdl_deg=st(ek[:, 1]),
  gap_deg=st(np.degrees(q-qk)), gap_joint_max=np.degrees(np.abs(q-qk).max(0)).tolist(), gap_joint_rmse=np.degrees(np.sqrt(((q-qk)**2).mean(0))).tolist(),
  step_semi=np.degrees(np.abs(np.diff(q, axis=0)).max()), step_kdl=np.degrees(np.abs(np.diff(qk, axis=0)).max()), sigma_min=min(sg), cond_max=max(cond),
  hold=int(hold.sum()), hold_t=[[float(t[i]), float(t[i+1])] for i in np.flatnonzero(hold)], small=int((step < 1e-5).sum()), small_idx=np.flatnonzero(step < 1e-5).tolist(), hold_step_max=float(step[hold].max()) if hold.any() else 0,
  ne_mj=st(tn-tm), ne_lg=st(tn-tl), lg_mj=st(tl-tm), peak=np.abs(tl).max(0).tolist(), peak_old=np.abs(tk).max(0).tolist(),
  peak_qd=np.abs(qd).max(0).tolist(), peak_qdd=np.abs(qdd).max(0).tolist(), peak_qdd_old=np.abs(ak).max(0).tolist(), peak_qdd_semifd=np.abs(as_).max(0).tolist(),
  d_old=np.abs(tk-tn).max(0).tolist(), d_old_rms=np.sqrt(((tk-tn)**2).mean(0)).tolist(), d_semifd=np.abs(ts-tn).max(0).tolist(), dyn=np.abs(tn-tg).max(0).tolist(), qd_vs_fd=float(np.abs(qd-vs)[2:-2].max()), qdd_vs_fd=float(np.abs(qdd-as_)[3:-3].max()),
  speed=[float(x) for x in (np.linalg.norm(np.einsum('nij,nj->ni', np.array([jac(x)[0][:3] for x in qk]), vk), axis=1)*1000)[[0, len(t)//2]]])
(out/f'{kind}.json').write_text(json.dumps(R, indent=1))
np.savez(out/f'{kind}.npz', t=t, X=X, Xd=Xd, Xdd=Xdd, q=q, qk=qk, qd=qd, qdd=qdd, vk=vk, ak=ak, tn=tn, tl=tl, tm=tm, tk=tk, ts=ts, es=es, ek=ek, hold=hold, step=step, speedk=np.linalg.norm(np.einsum('nij,nj->ni', np.array([jac(x)[0][:3] for x in qk]), vk), axis=1)*1000)
print(json.dumps(R))
