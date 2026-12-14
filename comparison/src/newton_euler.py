#!/usr/bin/env python3
"""Động lực học ngược GIẢI TÍCH bằng Newton-Euler đệ quy (RNEA) cho SR5.
Thông số (khối lượng, COM, tensor quán tính, armature, damping) đọc từ
sr5_dynamics/inputs/parameters.json (trích từ URDF + tải MJCF).
tau = M(q) qdd + C(q,qd) qd + g(q)  + armature*qdd + damping*qd
"""
import json
import numpy as np


def skewR(axis, t):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(t)*k + (1-np.cos(t))*k@k


def Iof(v):
    xx, yy, zz, xy, xz, yz = v
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


class NewtonEuler:
    def __init__(self, params_path, model='torch'):
        P = json.load(open(params_path))
        spec = P['models'][model]
        self.J = [(np.array(j['xyz']), np.array(j['axis'])) for j in P['joints']]
        self.g = np.array(spec['gravity']); self.arm = spec['armature']; self.damp = spec['damping']
        # gộp các vật trên cùng một khâu (tải gắn khâu 6) thành 1 vật tương đương
        self.body = []
        for i in range(6):
            parts = [b for b in P['links'] + spec['payloads'] if b['parent'] == i]
            m = sum(b['mass'] for b in parts)
            c = sum(b['mass']*np.array(b['com']) for b in parts) / m
            I = np.zeros((3, 3))
            for b in parts:  # định lý trục song song (Steiner)
                d = np.array(b['com']) - c
                I += Iof(b['inertia']) + b['mass']*(d@d*np.eye(3) - np.outer(d, d))
            self.body.append((m, c, I))

    def tau(self, q, qd, qdd):
        R, p = np.eye(3), np.zeros(3)
        w, al, a = np.zeros(3), np.zeros(3), -self.g    # gia tốc đế = -g
        F, N, P, C, Z = [], [], [], [], []
        for i, (off, ax) in enumerate(self.J):           # lượt TIẾN: vận tốc, gia tốc
            r = R@off
            a = a + np.cross(al, r) + np.cross(w, np.cross(w, r))
            p = p + r
            z = R@ax
            al = al + z*qdd[i] + np.cross(w, z*qd[i])
            w = w + z*qd[i]
            R = R@skewR(ax, q[i])
            m, c, I = self.body[i]
            rc = R@c; Iw = R@I@R.T
            ac = a + np.cross(al, rc) + np.cross(w, np.cross(w, rc))
            F.append(m*ac); N.append(Iw@al + np.cross(w, Iw@w))
            P.append(p.copy()); C.append(rc); Z.append(z)
        t = np.zeros(6); f, n = np.zeros(3), np.zeros(3)
        for i in reversed(range(6)):                      # lượt LÙI: lực, mômen
            n = N[i] + np.cross(C[i], F[i]) + n + (np.cross(P[i+1]-P[i], f) if i < 5 else 0)
            f = F[i] + f
            t[i] = Z[i]@n
        return t + self.arm*np.asarray(qdd) + self.damp*np.asarray(qd)
