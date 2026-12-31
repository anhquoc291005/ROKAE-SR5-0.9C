#!/usr/bin/env python3
"""Vẽ hình kết quả điều khiển qua ROS 2 từ results/ros_*.csv. Dùng: ve_hinh_ros.py <thư mục results> <tệp png>"""
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .25})
D = {c: np.genfromtxt(f'{sys.argv[1]}/ros_{c}.csv', delimiter=',', names=True) for c in ('T', 'V')}
BLU, ORG = '#2a5b93', '#c44e1a'
f, a = plt.subplots(2, 2, figsize=(8.6, 4.5), layout='constrained')
for ax, c, n in ((a[0, 0], 'T', '(a) Phôi chữ T'), (a[0, 1], 'V', '(b) Đường chữ V')):
    ax.plot(D[c]['time_s'], D[c]['tcp_error_path_m']*1e3, color=BLU, lw=1.1); ax.set(title=n, ylabel='Sai số TCP (mm)', ylim=(0, .0145))
for x, s in ((2, 'A'), (25.48, 'B')): a[0, 0].axvline(x, color='.45', lw=.8, ls=':'); a[0, 0].text(x+.3, .0133, s)
for x, s, h in ((2, 'V₁', 'left'), (28.077, 'V₂', 'right'), (34.077, 'V₂', 'left'), (60.154, 'V₃', 'right')): a[0, 1].axvline(x, color='.45', lw=.8, ls=':'); a[0, 1].text(x+(.6 if h == 'left' else -.6), .0133, s, ha=h)
for ax, c, n in ((a[1, 0], 'T', '(c) Mômen động cơ, phôi chữ T'), (a[1, 1], 'V', '(d) Mômen động cơ, đường chữ V')):
    for j, k in ((2, BLU), (3, ORG), (4, '#087e8b'), (5, '#7a4fa3')): ax.plot(D[c]['time_s'], D[c][f'torque_Nm_{j}'], color=k, label=f'Khớp {j}')
    ax.set(title=n, ylabel='Mômen (N·m)')
a[1, 0].legend(fontsize=8, ncol=2, loc='center', bbox_to_anchor=(.5, .38))
for ax in a.flat: ax.set_xlabel('Thời gian (s)')
f.savefig(sys.argv[2], dpi=200)
