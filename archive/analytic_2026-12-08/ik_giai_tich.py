#!/usr/bin/env python3
"""Động học ngược GIẢI TÍCH cho ROKAE xMateSR5 (theo URDF sr5_torch.urdf).

Kích thước (m) lấy từ URDF:
  d1 = 0.328  (đế -> khớp 1/2)
  khớp2 -> khớp3 = (0.05, 0, 0.400)     khớp3 -> khớp4 = (-0.05, 0, 0.400)
  khớp4 -> khớp5 = (0, 0.136, 0)  (lệch bên cổ tay, dọc trục khớp 5)
  khớp5 -> khớp6 = (0, 0, 0.1035)       mặt bích -> TCP mỏ hàn = (0, 0, 0.18)
Trục: j1 z, j2 y, j3 -y, j4 z, j5 -y, j6 z.

Vì cổ tay lệch 0.136 m, 3 trục cổ tay KHÔNG cắt nhau tại 1 điểm (không phải
cổ tay cầu) nên không có nghiệm đóng hoàn toàn kiểu Pieper. Cách giải:
  1) Từ TCP lùi lại 0.18 + 0.1035 theo z6 -> tâm khớp 5 (O5): giải tích.
  2) Trục khớp 5 (y5) vuông góc z6 => y5 = sin(q6) x6 + cos(q6) y6.
     O4 = O5 - 0.136*y5(q6)  -> mọi thứ chỉ còn phụ thuộc 1 ẩn q6.
  3) Với mỗi q6: q1, q2, q3 có công thức đóng (bài toán 2 khâu phẳng).
  4) Điều kiện còn lại: z3 . y5(q6) = 0  -> 1 phương trình 1 ẩn, tìm TẤT CẢ
     nghiệm q6 bằng quét + Brent (chính xác tới sai số máy).
  5) q4, q5 tính đóng từ ma trận quay.
"""
import numpy as np
from scipy.optimize import brentq

D1, A = 0.328, np.array([0.05, 0.4])          # (x, z) khâu 2
B = np.array([-0.05, 0.4])                     # (x, z) khâu 3
D4Y, D5, DT = 0.136, 0.1035, 0.18
LIMITS = np.array([[-6.2832, 6.2832], [-2.7925, 2.618], [-2.9671, 2.4435],
                   [-6.2832, 6.2832], [-6.2832, 6.2832], [-6.2832, 6.2832]])


def Rz(t):
    c, s = np.cos(t), np.sin(t); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def Ry(t):
    c, s = np.cos(t), np.sin(t); return np.array([[c, 0, s], [0, 1., 0], [-s, 0, c]])


def fk(q):
    """Động học thuận -> (R, p) của TCP mỏ hàn trong hệ đế."""
    R = Rz(q[0]); p = np.array([0, 0, D1])
    R = R @ Ry(q[1]); p = p + R @ [A[0], 0, A[1]]
    R = R @ Ry(-q[2]); p = p + R @ [B[0], 0, B[1]]
    R = R @ Rz(q[3]); p = p + R @ [0, D4Y, 0]
    R = R @ Ry(-q[4]); p = p + R @ [0, 0, D5]
    R = R @ Rz(q[5]); p = p + R @ [0, 0, DT]
    return R, p


KA = A @ A + B @ B
CA, CB = A @ B, A[0]*B[1] - A[1]*B[0]          # A cos t + B sin t


def arm(O4, s1, s3):
    """q1,q2,q3 đóng cho tâm khớp 4. s1, s3 = ±1 chọn nhánh (vai, khuỷu)."""
    v = O4 - [0, 0, D1]
    q1 = np.arctan2(v[1], v[0]) + (0 if s1 > 0 else np.pi)
    vx = s1*np.hypot(v[0], v[1]); vz = v[2]
    k = (vx*vx + vz*vz - KA) / 2
    r = np.hypot(CA, CB)
    if abs(k) > r: return None
    t = np.arctan2(CB, CA) + s3*np.arccos(k / r)  # t = -q3
    w = A + np.array([B[0]*np.cos(t) + B[1]*np.sin(t), -B[0]*np.sin(t) + B[1]*np.cos(t)])
    q2 = np.arctan2(vx, vz) - np.arctan2(w[0], w[1])
    return q1, q2, -t


def _branch(R, O5, q6, s1, s3):
    y5 = np.sin(q6)*R[:, 0] + np.cos(q6)*R[:, 1]
    a = arm(O5 - D4Y*y5, s1, s3)
    if a is None: return None, None
    R3 = Rz(a[0]) @ Ry(a[1]) @ Ry(-a[2])
    return R3[:, 2] @ y5, (a, R3)


def wrap(q):
    return (q + np.pi) % (2*np.pi) - np.pi


def ik(R, p, n=720, tol=1e-9):
    """Trả về danh sách mọi nghiệm q (rad) đạt tư thế (R, p)."""
    z6 = R[:, 2]; O5 = p - (DT + D5)*z6
    sols = []
    grid = np.linspace(-np.pi, np.pi, n + 1)
    for s1 in (1, -1):
        for s3 in (1, -1):
            f = [(_branch(R, O5, t, s1, s3)[0]) for t in grid]
            for i in range(n):
                fa, fb = f[i], f[i+1]
                if fa is None or fb is None or fa*fb > 0: continue
                g = lambda t: _branch(R, O5, t, s1, s3)[0]
                q6 = brentq(g, grid[i], grid[i+1], xtol=1e-14) if fa*fb < 0 else grid[i]
                (q1, q2, q3), R3 = _branch(R, O5, q6, s1, s3)[1]
                M = R3.T @ R @ Rz(-q6)               # = Rz(q4) Ry(-q5)
                q4 = np.arctan2(-M[0, 1], M[1, 1])
                N = Rz(-q4) @ M
                q5 = np.arctan2(-N[0, 2], N[2, 2])
                q = wrap(np.array([q1, q2, q3, q4, q5, q6]))
                Rq, pq = fk(q)
                if np.linalg.norm(pq - p) < tol*1e3 and np.linalg.norm(Rq - R) < 1e-6:
                    if all(np.linalg.norm(wrap(q - s)) > 1e-6 for s in sols):
                        sols.append(q)
    return sols


def nearest(sols, q_ref):
    """Chọn nghiệm gần q_ref nhất (cho phép cộng/trừ 2π ở khớp ±360°)."""
    best, bd = None, np.inf
    for q in sols:
        q = q.copy()
        for j in range(6):
            cand = [q[j] + k*2*np.pi for k in (-1, 0, 1)
                    if LIMITS[j, 0] <= q[j] + k*2*np.pi <= LIMITS[j, 1]]
            if cand: q[j] = min(cand, key=lambda x: abs(x - q_ref[j]))
        d = np.max(np.abs(q - q_ref))
        if d < bd: best, bd = q, d
    return best, bd


if __name__ == '__main__':
    q = np.deg2rad([10, 30, -60, 20, -70, 15])
    R, p = fk(q)
    s = ik(R, p)
    print('Số nghiệm:', len(s))
    for x in s: print(np.round(np.rad2deg(x), 4))
    print('Nghiệm gần q gốc, sai lệch (rad):', nearest(s, q)[1])
