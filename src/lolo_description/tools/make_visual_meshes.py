#!/usr/bin/env python3
"""Make coloured display meshes (COLLADA) from the original CAD STL files.

Run from anywhere:  python3 tools/make_visual_meshes.py

Two sets are written, with identical geometry:
  meshes/visual/         for RViz
  meshes/visual_gazebo/  for Gazebo (used with use_sim:=true)
Gazebo renders COLLADA colour values as linear light, which looks washed out,
so the Gazebo set stores the colours converted from sRGB to linear.
Needs only numpy. The CAD files are read, never written.

Geometry is unchanged: every STL triangle is kept, in the same coordinates,
converted from millimetres to metres. Only a colour is assigned to each one.
Colours follow the reference renders in docs/images/robot_real/ and are chosen
by eye; they are display colours, not paint or material specifications.
Parts are selected by connected mesh body or by position (CAD frame, mm).
"""
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]

COLOURS = {
    'body_black': '#282828', 'frame_black': '#282828', 'fork_black': '#282828',
    'cover_orange': '#E4522F', 'tyre_tan': '#C3854F', 'hub_dark': '#323232',
    'bumper_grey': '#4A4C4E', 'metal_silver': '#9D9D9C', 'chain_grey': '#6C6E71',
    'lamp_red': '#C21807', 'lamp_white': '#E4E4E0', 'screen_teal': '#45585A',
    'grip_maroon': '#5E2428', 'switch_yellow': '#D6A21E', 'console_grey': '#6A6E73',
    'plate_tan': '#C9875F', 'sensor_blue': '#35628F',
}

# Gazebo only: replaces a colour above before the conversion to linear, to look
# closer to the reference renders under the world lighting. Chosen by eye.
GAZEBO_TUNING = {'cover_orange': '#FF653F'}


def load(stem):
    path = next((PKG / 'meshes' / 'stl').glob(stem + '_[0-9]*.stl'))
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    kind = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.frombuffer(data, kind, count, 84)['v'].reshape(-1, 3, 3).astype(float)


def components(tri):
    """Label connected mesh bodies (vertices equal to 0.01 mm are joined)."""
    keys = (tri.reshape(-1, 3) * 100).round().astype(np.int64)
    _, index = np.unique(keys, axis=0, return_inverse=True)
    faces = index.reshape(-1, 3)
    label = np.arange(faces.max() + 1)
    while True:
        low = label[faces].min(1)
        new = label.copy()
        for i in range(3):
            np.minimum.at(new, faces[:, i], low)
        while True:
            jumped = new[new]
            if (jumped == new).all():
                break
            new = jumped
        if (new == label).all():
            return label[faces[:, 0]]
        label = new


class Part:
    def __init__(self, stem, default):
        self.tri = load(stem)
        self.colour = np.full(len(self.tri), default, dtype=object)
        self.c = self.tri.mean(1)          # triangle centroids, mm
        self._labels = None

    def body(self, lo, hi, tol=1.0):
        """Mask of the connected body with these bounds (mm)."""
        if self._labels is None:
            self._labels = components(self.tri)
        for label in np.unique(self._labels):
            mask = self._labels == label
            points = self.tri[mask].reshape(-1, 3)
            if (np.abs(points.min(0) - lo) < tol).all() and \
                    (np.abs(points.max(0) - hi) < tol).all():
                return mask
        raise SystemExit(f'mesh body not found: {lo} {hi}; has the CAD changed?')

    def paint(self, mask, colour):
        self.colour[mask] = colour


def chassis():
    p = Part('Body', 'body_black')
    x, y, z = p.c.T
    p.paint(p.body((700.7, -402.5, 235.1), (1050.1, 402.5, 826.7)), 'cover_orange')
    p.paint(p.body((915.2, -459.0, -26.2), (1109.1, 454.5, 9.8)), 'bumper_grey')
    p.paint((x > 1060) & (np.abs(y) < 91.5) & (z > 14) & (z < 96.5), 'plate_tan')
    # screen face, light bars, red top part (provisionally a LiDAR) and lamp below
    p.paint(p.body((-9.5, -373.9, 1299.1), (247.2, -370.4, 1473.8)), 'screen_teal')
    for lo, hi in [((-39.6, -373.6, 1542.1), (37.7, -355.1, 1554.5)),
                   ((-39.6, 355.1, 1542.1), (37.7, 373.6, 1554.5))]:
        p.paint(p.body(lo, hi), 'metal_silver')
    # red band of the top LiDAR: the 40 mm section of its outer tube
    # (radius 35 mm about x=238.6, y=0). The tube is part of the main body mesh.
    radius = np.hypot(p.tri[:, :, 0] - 238.6, p.tri[:, :, 1])
    band = ((np.abs(radius - 35) < 0.1).all(1)
            & (np.abs(p.tri[:, :, 2].min(1) - 1740.3) < 0.5)
            & (np.abs(p.tri[:, :, 2].max(1) - 1780.2) < 0.5))
    if band.sum() != 58:
        raise SystemExit(f'LiDAR band: expected 58 triangles, found {band.sum()}; '
                         'has the CAD changed?')
    p.paint(band, 'lamp_red')
    beacon = p.body((182.7, -48.5, 1487.3), (279.6, 48.5, 1657.3))
    p.paint(beacon & (z < 1594), 'lamp_red')
    p.paint(beacon & (z >= 1594) & (z < 1647), 'lamp_white')
    # red buttons on the top cover
    cover = p.body((587.9, -402.5, 713.1), (1023.0, 402.5, 880.5))
    p.paint(cover & (np.hypot(x - 760, y + 295) < 34) & (z > 856), 'lamp_red')
    p.paint(p.body((712.0, 263.0, 828.5), (743.6, 294.6, 853.5)), 'lamp_red')
    # tiller head: console, yellow controls, top pad
    tiller = p.body((674.9, -212.3, 780.5), (864.8, 212.3, 1423.4))
    p.paint(tiller & (np.abs(y) < 43) & (z > 1165) & (z < 1385), 'console_grey')
    p.paint(tiller & (np.abs(y) > 38) & (np.abs(y) < 82) & (z > 1300) & (z < 1386),
            'switch_yellow')
    p.paint(tiller & (np.abs(y) < 45) & (z >= 1386), 'grip_maroon')
    return p


def inner_mast():
    p = Part('Lifting_Part', 'frame_black')
    for side in [((-48.7, -172.8, 278.6), (98.2, -152.7, 1601.1)),
                 ((-48.7, 152.7, 278.6), (98.2, 172.8, 1601.1))]:
        p.paint(p.body(*side), 'chain_grey')
    return p


def fork_carriage():
    p = Part('Fork_Holder', 'fork_black')
    p.paint(p.body((-217.0, 4.8, 9.0), (-170.7, 16.1, 44.1)), 'sensor_blue')
    return p


def load_wheel():
    p = Part('Big_Wheel', 'tyre_tan')
    p.paint(np.hypot(p.c[:, 0], p.c[:, 2]) < 70.8, 'hub_dark')
    return p


def drive_wheel():
    p = Part('Main_Wheel', 'tyre_tan')
    radius = np.hypot(p.c[:, 0], p.c[:, 2])
    p.paint((radius < 65.5) | (p.c[:, 1] < -40.05), 'hub_dark')
    return p


def drive_unit():
    return Part('Main_Wheel_Motor', 'frame_black')


def castor():
    p = Part('Castor_Wheel', 'metal_silver')
    # wheel: within the 100 mm diameter, 54 mm wide, centred on its axle
    radius = np.hypot(p.tri[:, :, 0] - 775.2, p.tri[:, :, 2] + 56.3).max(1)
    wheel = (radius < 50.3) & (np.abs(p.c[:, 1] + 325.5) < 27.2)
    p.paint(wheel & (np.hypot(p.c[:, 0] - 775.2, p.c[:, 2] + 56.3) > 12), 'tyre_tan')
    return p


def rgba(name, gazebo):
    h = GAZEBO_TUNING.get(name, COLOURS[name]) if gazebo else COLOURS[name]
    values = np.array([int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    if gazebo:  # sRGB to linear
        values = np.where(values <= 0.04045, values / 12.92,
                          ((values + 0.055) / 1.055) ** 2.4)
    return ' '.join(f'{v:.4f}' for v in values) + ' 1'


def write_dae(path, part, gazebo):
    """Write metres, Z up, no node transforms, one triangle group per colour."""
    vertex_keys = (part.tri.reshape(-1, 3) * 1000).round().astype(np.int64)  # 0.001 mm
    vertices, vertex_index = np.unique(vertex_keys, axis=0, return_inverse=True)
    vertex_index = vertex_index.reshape(-1, 3)
    normal = np.cross(part.tri[:, 1] - part.tri[:, 0], part.tri[:, 2] - part.tri[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None]
    normals, normal_index = np.unique((normal * 100).round().astype(np.int16),
                                      axis=0, return_inverse=True)
    used = sorted(set(part.colour))
    with open(path, 'w') as f:
        f.write('<?xml version="1.0" encoding="utf-8"?>\n'
                '<!-- Generated by tools/make_visual_meshes.py. Do not edit. -->\n'
                '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
                '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>\n'
                '<library_effects>\n')
        for n in used:
            f.write(f'<effect id="{n}-fx"><profile_COMMON><technique sid="common"><lambert>'
                    f'<diffuse><color sid="diffuse">{rgba(n, gazebo)}</color></diffuse>'
                    '</lambert></technique></profile_COMMON></effect>\n')
        f.write('</library_effects>\n<library_materials>\n')
        for n in used:
            f.write(f'<material id="{n}" name="{n}"><instance_effect url="#{n}-fx"/></material>\n')
        f.write('</library_materials>\n<library_geometries><geometry id="mesh" name="mesh"><mesh>\n')
        for ident, data, fmt in [('pos', vertices / 1e6, '%.6f'), ('nrm', normals / 100, '%.2f')]:
            f.write(f'<source id="{ident}"><float_array id="{ident}-a" count="{data.size}">')
            np.savetxt(f, data, fmt=fmt, newline=' ')
            f.write(f'</float_array><technique_common><accessor source="#{ident}-a" '
                    f'count="{len(data)}" stride="3"><param name="X" type="float"/>'
                    '<param name="Y" type="float"/><param name="Z" type="float"/>'
                    '</accessor></technique_common></source>\n')
        f.write('<vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>\n')
        for n in used:
            mask = part.colour == n
            pairs = np.empty((mask.sum(), 6), np.int64)
            pairs[:, 0::2] = vertex_index[mask]
            pairs[:, 1::2] = normal_index.reshape(-1)[mask][:, None]
            f.write(f'<triangles count="{len(pairs)}" material="{n}">'
                    '<input semantic="VERTEX" source="#vtx" offset="0"/>'
                    '<input semantic="NORMAL" source="#nrm" offset="1"/><p>')
            np.savetxt(f, pairs, fmt='%d', newline=' ')
            f.write('</p></triangles>\n')
        f.write('</mesh></geometry></library_geometries>\n'
                '<library_visual_scenes><visual_scene id="scene"><node id="node">'
                '<instance_geometry url="#mesh"><bind_material><technique_common>\n')
        for n in used:
            f.write(f'<instance_material symbol="{n}" target="#{n}"/>\n')
        f.write('</technique_common></bind_material></instance_geometry></node>'
                '</visual_scene></library_visual_scenes>\n'
                '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n')


def main():
    sets = [(PKG / 'meshes' / 'visual', False), (PKG / 'meshes' / 'visual_gazebo', True)]
    for out, _ in sets:
        out.mkdir(exist_ok=True)
    for builder in (chassis, inner_mast, fork_carriage, load_wheel, drive_wheel,
                    drive_unit, castor):
        part = builder()
        name = f'{builder.__name__}.dae'
        for out, gazebo in sets:
            write_dae(out / name, part, gazebo)
        names, counts = np.unique(part.colour.astype(str), return_counts=True)
        size = (sets[0][0] / name).stat().st_size / 1e6
        print(f'{name:20s} {len(part.tri):8d} triangles {size:6.1f} MB  '
              + ', '.join(f'{n}={c}' for n, c in zip(names, counts)))


if __name__ == '__main__':
    main()
