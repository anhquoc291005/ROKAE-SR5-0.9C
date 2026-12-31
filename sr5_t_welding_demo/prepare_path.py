#!/usr/bin/env python3
"""Quỹ đạo TCP phôi chữ T: tăng tốc trước A, hàn AB đều 5 mm/s, giảm tốc sau B.

Đọc generated/scene.json, ghi generated/targets.csv và generated/scene_params.yaml.
"""
import json
from pathlib import Path

import numpy as np
import yaml

OUT = Path(__file__).resolve().parent / 'generated'
SPEED, RAMP, STEP = 0.005, 2.0, 0.04  # m/s, s, s


def distance(t, length):
    """Quãng đường dọc đường hàn, bằng 0 tại A; tốc độ hai đầu theo đa thức bậc năm."""
    weld = length / SPEED
    total = weld + 2 * RAMP

    def ramp(u):
        return 2.5 * u**4 - 3 * u**5 + u**6
    start = ramp(np.clip(t / RAMP, 0, 1))
    end = 0.5 - ramp(np.clip((total - t) / RAMP, 0, 1))
    return SPEED * (RAMP * (start - 0.5) + np.clip(t - RAMP, 0, weld) + RAMP * end * (t > RAMP + weld))


def main():
    scene = json.loads((OUT / 'scene.json').read_text())
    a, b = np.array(scene['tcp_endpoints_world_m'])
    length = np.linalg.norm(b - a)
    total = length / SPEED + 2 * RAMP
    count = round(total / STEP)
    if abs(count * STEP - total) > 1e-9:
        raise ValueError('Thời gian quỹ đạo phải là bội của bước lấy mẫu')
    t = np.linspace(0, total, count + 1)
    points = a + distance(t, length)[:, None] * (b - a) / length
    rows = np.c_[t, points, np.tile(scene['quaternion_xyzw'], (len(t), 1))]
    np.savetxt(OUT / 'targets.csv', rows, delimiter=',', comments='', fmt='%.17g',
               header='time_s,x_m,y_m,z_m,qx,qy,qz,qw')
    params = {'table_center': [float(x) for x in scene['table']['center']],
              'table_size': [float(x) for x in scene['table']['size']],
              'workpiece_origin': [float(x) for x in scene['work_origin_m']]}
    (OUT / 'scene_params.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    print(f'Quỹ đạo phôi T: {len(t)} tư thế, {total:.2f} s, đoạn hàn {1000 * length:.1f} mm')


if __name__ == '__main__':
    main()
