#!/usr/bin/env python3
"""Check that published metrics agree with CSVs and retain numerical acceptance bounds."""
from pathlib import Path
import json,hashlib
import numpy as np
P=Path(__file__).resolve().parent
s=json.loads((P/'data/summary.json').read_text())
def stats(x):return float(np.max(np.abs(x))),float(np.sqrt(np.mean(x*x)))
def check(x,expected):
    np.testing.assert_allclose(stats(x),[expected['max_abs'],expected['rmse']],rtol=1e-10,atol=1e-20)
assert s['ik']['samples']==882 and s['ik']['selected_within_limits']==882
assert s['ik']['kdl_validation']['success']
assert s['ik']['kdl_validation']['dense_collision_samples']==0
assert s['ik']['kdl_validation']['dense_out_of_bounds_samples']==0
assert s['ik']['semi_position_mm']['max_abs']<1e-8
assert s['ik']['kdl_position_mm']['max_abs']<.011
assert s['ik']['kdl_orientation_deg']['max_abs']<1e-4
assert s['ik']['joint_gap_deg']['max_abs']<.01
ik=np.loadtxt(P/'data/ik_comparison.csv',delimiter=',',skiprows=1)
for col,key in [(-4,'semi_position_mm'),(-3,'semi_orientation_deg'),(-2,'kdl_position_mm'),(-1,'kdl_orientation_deg')]:check(ik[:,col],s['ik'][key])
check(ik[:,15:21],s['ik']['joint_gap_deg'])
states=np.loadtxt(P/'data/dynamic_states.csv',delimiter=',',skiprows=1)
for name in ['bare','torch','camera']:
    a=np.loadtxt(P/'data'/f'dynamics_{name}.csv',delimiter=',',skiprows=1)
    np.testing.assert_array_equal(a[:,1:19],states)
    d=s['dynamics'][name]
    for x,key in [(a[:,19:25]-a[:,31:37],'ne_mujoco_Nm'),(a[:,19:25]-a[:,25:31],'ne_lagrange_Nm'),(a[:,25:31]-a[:,31:37],'lagrange_mujoco_Nm')]:check(x,d[key])
    assert d['ne_mujoco_Nm']['max_abs']<1e-6
    assert d['ne_lagrange_Nm']['max_abs']<1e-11
    assert d['compiled_tensor_lagrange_mujoco_Nm']['max_abs']<1e-11
    assert d['passive_max_error_Nm']<1e-12
assert s['torch_trajectory']['ne_mujoco_Nm']['max_abs']<1e-8
for filename in ['kinematics_validation.json','symbolic_validation.json']:
    assert json.loads((P/'data'/filename).read_text())['passed']
assert json.loads((P.parent/'evidence/dynamics/validation_summary.json').read_text())['passed']
for name,digest in s['sha256'].items():
    if name.startswith('moveit/build/'):continue # Runtime binary is deliberately not distributed.
    assert hashlib.sha256((P/name).read_bytes()).hexdigest()==digest,name
print('PASS: published CSV/JSON agreement, shared states, numerical bounds, model/code hashes.')
