#!/usr/bin/env python3
"""Quy dao phoi T ba doan: tiep can (tang toc) - han toc do deu - rut ra (giam toc).
Toc do trong hai doan dau/cuoi theo da thuc bac nam nen gia toc va jerk lien tuc.
law(t) tra ve (d, v, a) doc duong han, d = 0 tai A. Ghi targets.csv khi chay truc tiep."""
import sys, json
import numpy as np
V, TA, L, DT = .005, 2., .1174, .04
TW = L/V; T = TW + 2*TA; LA = V*TA/2
def law(t):
    t = np.asarray(t, float)
    def ramp(u):                      # tich phan, gia tri, dao ham cua S(u)
        return 2.5*u**4-3*u**5+u**6, 10*u**3-15*u**4+6*u**5, 30*u**2*(1-u)**2
    u = np.clip(t/TA, 0, 1); w = np.clip((T-t)/TA, 0, 1)
    I, S, Sd = ramp(u); Iw, Sw, Swd = ramp(w)
    mid = np.clip(t-TA, 0, TW)
    d = -LA + V*TA*I + V*mid + V*TA*(.5-Iw)*(t > TA+TW)
    v = np.where(t < TA, V*S, np.where(t > TA+TW, V*Sw, V))
    a = np.where(t < TA, V*Sd/TA, np.where(t > TA+TW, -V*Swd/TA, 0.))
    return d, v, a
def main(scene, out):
    s = json.load(open(scene)); p = np.array(s['tcp_endpoints_world_m']); q = np.array(s['quaternion_xyzw'])
    assert abs(np.linalg.norm(p[1]-p[0])-L) < 1e-12
    n = round(T/DT); assert abs(n*DT-T) < 1e-9
    t = np.linspace(0, T, n+1); e = (p[1]-p[0])/L
    P = p[0] + law(t)[0][:, None]*e
    np.savetxt(out, np.c_[t, P, np.tile(q, (n+1, 1))], delimiter=',', comments='',
               header='time_s,x_m,y_m,z_m,qx,qy,qz,qw', fmt='%.17g')
    print(n+1, 'mau', T, 's', P[0], P[-1])
if __name__ == '__main__': main(*sys.argv[1:])
