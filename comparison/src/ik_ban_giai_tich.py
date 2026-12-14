#!/usr/bin/env python3
"""IK bán giải tích SR5: hình học theo nhánh + tìm nghiệm vô hướng Brent.
Bản dùng cho phép so sánh ngày 09/12/2026. Quét lưới không bảo đảm tìm đủ nghiệm.
Sửa nhận nghiệm đầu phải, bỏ khoảng không xác định; lọc giới hạn bắt buộc
khi chọn đại diện góc. Các hằng số và quy ước FK lấy từ mô hình URDF SR5.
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
    """Trả về các nghiệm hình học tìm thấy; chưa lọc giới hạn hoặc va chạm."""
    z6 = R[:, 2]; O5 = p - (DT + D5)*z6
    sols = []
    grid = np.linspace(-np.pi, np.pi, n + 1)
    for s1 in (1, -1):
        for s3 in (1, -1):
            f = [(_branch(R, O5, t, s1, s3)[0]) for t in grid]
            for i in range(n):
                fa, fb = f[i], f[i+1]
                if fa is None or fb is None: continue
                if fa*fb > 0 and min(abs(fa),abs(fb)) > 1e-12: continue
                g = lambda t: _branch(R, O5, t, s1, s3)[0]
                try:
                    q6 = (grid[i] if abs(fa) <= 1e-12 else grid[i+1] if abs(fb) <= 1e-12
                          else brentq(g, grid[i], grid[i+1], xtol=1e-14))
                except (ValueError, TypeError):
                    continue  # Không kẹp nghiệm nếu nhánh mất tính xác định.
                (q1, q2, q3), R3 = _branch(R, O5, q6, s1, s3)[1]
                M = R3.T @ R @ Rz(-q6)               # = Rz(q4) Ry(-q5)
                q4 = np.arctan2(-M[0, 1], M[1, 1])
                N = Rz(-q4) @ M
                q5 = np.arctan2(-N[0, 2], N[2, 2])
                q = wrap(np.array([q1, q2, q3, q4, q5, q6]))
                Rq, pq = fk(q)
                if np.linalg.norm(pq - p) < tol and np.linalg.norm(Rq - R) < 1e-9:
                    if all(np.linalg.norm(wrap(q - s)) > 1e-6 for s in sols):
                        sols.append(q)
    return sols


def nearest(sols, q_ref):
    """Chọn nghiệm gần tham chiếu trong giới hạn; không có nghiệm trả None."""
    best, bd = None, np.inf
    for original in sols:
        q = original.copy()
        valid = True
        for j in range(6):
            kmin = int(np.ceil((LIMITS[j, 0] - q[j])/(2*np.pi)))
            kmax = int(np.floor((LIMITS[j, 1] - q[j])/(2*np.pi)))
            if kmin > kmax:
                valid = False
                break
            q[j] = min((q[j]+2*np.pi*k for k in range(kmin,kmax+1)),
                       key=lambda value: abs(value-q_ref[j]))
        if valid:
            d = np.max(np.abs(q-q_ref))
            if d < bd:
                best, bd = q, d
    return best, bd


if __name__ == '__main__':
    q = np.deg2rad([10, 30, -60, 20, -70, 15])
    R, p = fk(q)
    s = ik(R, p)
    print('Số nghiệm:', len(s))
    for x in s: print(np.round(np.rad2deg(x), 4))
    print('Nghiệm gần q gốc, sai lệch (rad):', nearest(s, q)[1])
