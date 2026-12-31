#!/usr/bin/env python3
"""Cảnh MuJoCo phôi chữ T: giữ nguyên robot của sr5_scene.xml, chỉ thay bàn, phôi và đường hàn."""
import json
import re
import struct
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parent / 'sr5_t_welding_demo/generated'
OUT = ROOT / 'generated/sr5_t_scene.xml'


def fmt(v):
    return ' '.join(f'{float(x):.15g}' for x in np.ravel(v))


def plates(path):
    """Hai tấm lồi của phôi (tấm đế z <= 0, tấm đứng z >= 0), để tiếp xúc không dùng bao lồi chung."""
    raw = path.read_bytes()
    count = struct.unpack('<I', raw[80:84])[0]
    vertices = np.vstack([np.array(struct.unpack('<12f', raw[84 + 50 * i:132 + 50 * i])[3:]).reshape(3, 3)
                          for i in range(count)])
    vertices = np.unique(vertices.round(4), axis=0) / 1000
    half = np.abs(vertices[:, 0]).max()
    base = vertices[np.isclose(np.abs(vertices[:, 0]), half)]
    upright = vertices[~np.isclose(np.abs(vertices[:, 0]), half)]
    if len(base) != 8 or len(upright) != 8:
        raise ValueError(f'{path}: cần đúng hai tấm hộp')
    return {'base': base, 'upright': upright}


def main():
    scene = json.loads((SOURCE / 'scene.json').read_text())
    xml = E.parse(ROOT / 'generated/sr5_scene.xml').getroot()
    xml.set('model', 'ROKAE_SR5_T_fillet_physics')
    world, asset = xml.find('worldbody'), xml.find('asset')
    for item in list(world):
        if item.get('name', '').startswith(('workpiece_', 'V_seam_', 'path_', 'contact_probe')):
            world.remove(item)
    asset.remove(asset.find("mesh[@name='workpiece']"))
    for mesh in asset.findall('mesh'):
        local = ROOT.parent / re.sub('^.*/external/', 'external/', mesh.get('file'))
        mesh.set('file', str(local))
    table = world.find("geom[@name='table']")
    table.set('pos', fmt(scene['table']['center']))
    table.set('size', fmt(np.array(scene['table']['size']) / 2))
    for name, vertices in plates(SOURCE / 'workpiece_mm.stl').items():
        E.SubElement(asset, 'mesh', name=f'workpiece_{name}', vertex=fmt(vertices))
        # MuJoCo tự đưa gốc mesh về tâm khối và bù lại trong tư thế geom.
        E.SubElement(world, 'geom', name=f'workpiece_{name}', type='mesh', mesh=f'workpiece_{name}',
                     pos=fmt(scene['work_origin_m']), rgba='.38 .52 .63 1')
    a, b = np.array(scene['seam_endpoints_world_m'])
    E.SubElement(world, 'geom', name='T_seam', type='capsule', fromto=fmt([a, b]), size='.0012',
                 contype='0', conaffinity='0', rgba='1 .2 .1 1')
    for name, point in zip('AB', (a, b)):
        E.SubElement(world, 'site', name=f'path_{name}', pos=fmt(point), size='.003', rgba='1 .7 .1 1')
    E.indent(xml)
    E.ElementTree(xml).write(OUT, encoding='unicode')
    model = mujoco.MjModel.from_xml_path(str(OUT))
    print(f'Cảnh phôi T: nq={model.nq}, motor={model.nu}; {OUT}')


if __name__ == '__main__':
    main()
