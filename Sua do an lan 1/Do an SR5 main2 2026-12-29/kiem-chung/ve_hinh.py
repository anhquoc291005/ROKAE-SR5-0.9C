#!/usr/bin/env python3
"""Ve lai cac hinh sai so IK, toc do va mom tu tee.npz, v_path.npz. Dung: ve_hinh.py <thu muc npz> <thu muc hinh>"""
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
S, O = sys.argv[1], sys.argv[2]
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .25})
T, V = np.load(S+'/tee.npz'), np.load(S+'/v_path.npz'); t = T['t']; TEAL, ORG, BLU, RED = '#087e8b', '#c44e1a', '#2a5b93', '#9b2c2c'
def ab(ax):
    for x in (2, 25.48): ax.axvline(x, color='.45', lw=.8, ls=':')
def vv(ax):
    for x in (2, 28.077, 34.077, 60.154): ax.axvline(x, color='.45', lw=.8, ls=':')
def save(f, n): f.savefig(O+'/'+n, dpi=200); plt.close(f)
f, a = plt.subplots(2, 1, figsize=(8.6, 4.7), layout='constrained')
for ax, j, l in zip(a, (0, 1), ('Sai số vị trí TCP (mm)', 'Sai số hướng (độ)')):
    ax.semilogy(t, np.maximum(T['es'][:, j], 1e-16), color=TEAL, label='Bán giải tích'); ax.semilogy(t, np.maximum(T['ek'][:, j], 1e-16), color=ORG, label='MoveIt 2 / KDL')
    ab(ax); ax.set(xlabel='Thời gian (s)', ylabel=l); ax.legend(loc='center', bbox_to_anchor=(.5, .42), fontsize=8)
save(f, '02-dong-hoc/2.4-so-sanh-ik/ik_pose_errors.png')
f, a = plt.subplots(3, 2, figsize=(8.6, 5.3), sharex=True, layout='constrained')
for j, ax in enumerate(a.flat): ax.plot(t, np.degrees(T['q']-T['qk'])[:, j], color=BLU, lw=1.1); ab(ax); ax.set(title=f'Khớp {j+1}', ylabel='Δq (độ)')
for ax in a[-1]: ax.set_xlabel('Thời gian (s)')
save(f, '02-dong-hoc/2.4-so-sanh-ik/joint_differences.png')
f, a = plt.subplots(1, 2, figsize=(10, 3.44), layout='constrained')
a[0].plot(t, T['speedk'], color=BLU, lw=3, label='Tính từ Jacobi'); a[0].plot(t, np.linalg.norm(T['Xd'], axis=1)*1e3, '--', color='#d9702a', label='Giá trị đặt')
a[0].set(xlabel='Thời gian (s)', ylabel='Tốc độ TCP (mm/s)', ylim=(-.2, 6.3)); a[0].legend(frameon=False, loc='center'); ab(a[0])
for x, s in ((13.74, 'Đoạn hàn AB'), (2.2, 'A'), (24.7, 'B')): a[0].text(x, 5.4, s, ha='center' if s[0] == 'Đ' else 'left')
a[1].plot(t, T['ek'][:, 0]*1e3, color=BLU); ab(a[1]); a[1].set(xlabel='Thời gian (s)', ylabel='Sai số vị trí TCP (µm)')
save(f, '03-mo-phong/3.3-han-thang/hinh-3-3-quy-dao.png')
def six(D, name, full):
    f, a = plt.subplots(3, 2, figsize=(8.6, 5.3), sharex=True, layout='constrained'); t = D['t']
    for j, ax in enumerate(a.flat):
        if full:
            ax.plot(t, D['tn'][:, j], color=TEAL, label='Newton–Euler'); n = len(t)//30
            ax.plot(t[::n], D['tl'][::n, j], '+', color=RED, ms=6, label='Lagrange'); ax.plot(t[n//2::int(1.5*n)], D['tm'][n//2::int(1.5*n), j], 'o', mfc='none', color='#2d4fa3', ms=3.5, label='MuJoCo')
        else:
            ax.plot(t, D['tl'][:, j], color='#1f77b4', label='Lagrange'); n = len(t)//30; ax.plot(t[::n], D['tm'][::n, j], '.', color=RED, ms=4, label='MuJoCo')
        (ab if D is T else vv)(ax)
        if np.ptp(D['tl'][:, j]) < 1e-3: ax.ticklabel_format(axis='y', style='sci', scilimits=(0, 0))
        ax.set(title=f'Khớp {j+1}', ylabel='Mômen (N·m)')
    a[0, 0].legend(fontsize=8); [ax.set_xlabel('Thời gian (s)') for ax in a[-1]]; save(f, '04-dong-luc-hoc/'+name)
six(T, 'trajectory_torques.png', 1); six(T, 'tee_torques-don-vi.png', 0); six(V, 'v_path_torques-don-vi.png', 0)
f, a = plt.subplots(3, 2, figsize=(8.6, 5.3), layout='constrained')
for r, j in enumerate((0, 4, 5)):
    for c, (D, n) in enumerate(((T, 'phôi T'), (V, 'chữ V'))):
        ax = a[r, c]; ax.plot(D['t'], D['tk'][:, j]*1e3, color='#e08a4f', lw=1, label='KDL, sai phân hai lần'); ax.plot(D['t'], D['tn'][:, j]*1e3, color='#123f6d', lw=1.3, label='Bán giải tích, đạo hàm giải tích'); (ab if c == 0 else vv)(ax)
        ax.set(title=f'Khớp {j+1}, {n}', ylabel='Mômen (10⁻³ N·m)')
a[1, 0].legend(fontsize=7.5, loc='upper left'); [ax.set_xlabel('Thời gian (s)') for ax in a[-1]]; save(f, '04-dong-luc-hoc/so-sanh-dao-ham.png')
