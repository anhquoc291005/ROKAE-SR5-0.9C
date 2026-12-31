#!/usr/bin/env python3
"""Quỹ đạo TCP đường hàn chữ V, mỗi cạnh ba đoạn: tiếp cận, hàn đều 5 mm/s, rút ra.

Giữa hai cạnh, mỏ chuyển từ cuối đoạn rút ra sang đầu đoạn tiếp cận kế tiếp, nằm ngoài đường hàn.
Đọc generated/scene.json, ghi generated/targets.csv và bổ sung mốc thời gian vào scene.json.
"""
import json
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent / 'generated'
SPEED, RAMP, TURN, STEP = 0.005, 2.0, 2.0, 0.04  # m/s, s, s, s


def phases(points):
    """Các đoạn (kiểu, thời điểm đầu, thời gian, điểm đầu, vectơ) của cả quỹ đạo."""
    points = np.asarray(points, float)
    result, start, last = [], 0.0, None
    for a, b in zip(points[:-1], points[1:]):
        length = np.linalg.norm(b - a)
        axis = (b - a) / length
        run = SPEED * RAMP / 2
        pieces = [('ramp_up', RAMP, a - run * axis, axis), ('weld', length / SPEED, a, axis),
                  ('ramp_down', RAMP, b, axis)]
        if last is not None:
            pieces.insert(0, ('turn', TURN, last, a - run * axis - last))
        for kind, duration, origin, vector in pieces:
            result.append((kind, start, duration, origin, vector))
            start += duration
        last = b + run * axis
    return result


def law(t, points):
    """Vị trí, vận tốc, gia tốc TCP tại các thời điểm t."""
    parts = phases(points)
    x, v, a = (np.zeros((len(t), 3)) for _ in range(3))
    for i, time in enumerate(t):
        kind, start, duration, origin, vector = next(
            p for p in reversed(parts) if time >= p[1] - 1e-9)
        u = np.clip((time - start) / duration, 0, 1)
        beta = 10 * u**3 - 15 * u**4 + 6 * u**5
        slope = 30 * u**2 * (1 - u)**2
        integral = 2.5 * u**4 - 3 * u**5 + u**6
        if kind == 'turn':  # luật bậc năm cho vị trí
            s, ds = beta, slope / duration
            dds = (60 * u - 180 * u**2 + 120 * u**3) / duration**2
        elif kind == 'weld':
            s, ds, dds = SPEED * u * duration, SPEED, 0
        elif kind == 'ramp_up':  # luật bậc năm cho tốc độ
            s, ds, dds = SPEED * duration * integral, SPEED * beta, SPEED * slope / duration
        else:
            s, ds, dds = SPEED * duration * (u - integral), SPEED * (1 - beta), -SPEED * slope / duration
        x[i], v[i], a[i] = origin + s * vector, ds * vector, dds * vector
    return x, v, a


def samples(points):
    """Mốc lấy mẫu, bước khoảng 0.04 s, trùng đúng các điểm nối giữa các đoạn."""
    times = [np.zeros(1)]
    for _, start, duration, _, _ in phases(points):
        times.append(np.linspace(start, start + duration, round(duration / STEP) + 1)[1:])
    return np.concatenate(times)


def main():
    scene = json.loads((OUT / 'scene.json').read_text())
    points = scene['tcp_endpoints_world_m']
    t = samples(points)
    x, _, _ = law(t, points)
    rows = np.c_[t, x, np.tile(scene['quaternion_xyzw'], (len(t), 1))]
    np.savetxt(OUT / 'targets.csv', rows, delimiter=',', comments='', fmt='%.17g',
               header='time_s,x_m,y_m,z_m,qx,qy,qz,qw')
    for key in ('corner_time_s', 'corner_pause_s', 'peak_tcp_speed_m_s'):
        scene.pop(key, None)
    scene['duration_s'] = float(t[-1])
    scene['weld_speed_m_s'] = SPEED
    scene['weld_window_s'] = [[p[1], p[1] + p[2]] for p in phases(points) if p[0] == 'weld']
    scene['notes'] = ('Hai cạnh thẳng, mỏ hướng xuống. Mỗi cạnh: tiếp cận 5 mm, hàn đều 5 mm/s, rút ra 5 mm; '
                      'mỏ đổi hướng ngoài đường hàn.')
    (OUT / 'scene.json').write_text(json.dumps(scene, indent=2, ensure_ascii=False))
    print(f'Quỹ đạo chữ V: {len(t)} tư thế, {t[-1]:.3f} s, hàn đều trong các khoảng '
          + ', '.join(f'{a:.3f}-{b:.3f} s' for a, b in scene['weld_window_s']))


if __name__ == '__main__':
    main()
