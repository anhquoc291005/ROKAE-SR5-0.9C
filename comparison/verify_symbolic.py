#!/usr/bin/env python3
"""Substitute measured SR5 parameters into symbolic DH and compare URDF TCP."""
from pathlib import Path
import sys, json
import numpy as np
import sympy as sp
P=Path(__file__).resolve().parent
sys.path[:0]=[str(P.parent/'forward_kinematics'),str(P/'src')]
import fk_symbolic as f
from ik_ban_giai_tich import fk
sub={f.beta:sp.atan2(sp.Rational(4,10),sp.Rational(5,100)),f.delta_1:0,f.delta_6:0,
     f.d_1:.328,f.d_4:.4,f.d_5:-.136,f.d_6:.1035,f.a_2:np.hypot(.4,.05),f.a_3:-.05}
fn=sp.lambdify([f.q_1,f.q_2,f.q_3,f.q_4,f.q_5,f.q_6],f.symbolic_tcp_fk().subs(sub),'numpy')
qs=np.vstack([np.zeros(6),np.deg2rad([0,30,-60,0,-90,0]),np.random.default_rng(20261214).uniform(-2,2,(100,6))])
errors=[]
for q in qs:
    T=fn(*q);R,p=fk(q)
    errors.append([np.max(np.abs(T[:3,:3]-R)),np.linalg.norm(T[:3,3]-p)])
errors=np.array(errors)
assert np.max(errors)<1e-12
out=dict(samples=len(qs),max_rotation_element_error=float(errors[:,0].max()),max_position_error_m=float(errors[:,1].max()),passed=True)
(P/'data/symbolic_validation.json').write_text(json.dumps(out,indent=2)+'\n')
print(out)
