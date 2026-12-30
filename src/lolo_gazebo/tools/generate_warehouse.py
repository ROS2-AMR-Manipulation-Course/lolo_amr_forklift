#!/usr/bin/env python3
"""Generate the LOLO warehouse models and worlds (SDF 1.9, Gazebo Harmonic).

Run from anywhere:  python3 src/lolo_gazebo/tools/generate_warehouse.py
It overwrites worlds/lolo_warehouse*.sdf, worlds/lolo_physics_test.sdf and the
LOLO model folders listed in OWN_MODELS and DYNAMIC_MODELS. Third-party model folders are not touched. Edit the values here,
not the generated files.

All sizes are SIMULATION CHOICES (see docs/03_GAZEBO.md Part 1).
Pallet size is a placeholder until the LOLO pallet type is confirmed.
"""
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]

# --- adjustable values -----------------------------------------------------
HALF_X, HALF_Y, WALL_H, WALL_T = 12.0, 9.0, 3.0, 0.2
RACK_LEVEL_1, RACK_LEVEL_2 = 1.40, 2.70   # top of the support beams [m]
BEAM_H, POST = 0.08, 0.08
RACK_W, RACK_D, RACK_H = 2.56, 1.10, 3.0
ROWS = {'A': 8.20, 'B': 3.60, 'C': -1.00}
BAYS = [-5.92, -3.32, -0.72, 1.88]
SLOT_DX = 0.6
CARGO_H = 0.60
# Surface friction (ESTIMATED, Step 06B). dartsim is expected to use the lower
# value of two touching surfaces (checked by test P3).
MU_FLOOR, MU_PALLET, MU_BEAM = 1.0, 0.6, 0.4
# Dynamic test pallets (ESTIMATED test masses, NOT a load capacity)
PALLET_MASS = 20.0
# Step 08 (your request 2026-12-03): every placed pallet is a MOVABLE dynamic model so the
# forks can lift it (pallet_empty -> pallet_dynamic_empty 20 kg, pallet_loaded ->
# pallet_dynamic_loaded 50 kg; masses ESTIMATED, not a load capacity). pallet_stack stays
# static. Set to False to get the old static pallets back.
DYNAMIC_PALLETS = True
DYNAMIC_PALLET_MODELS = {'pallet_empty': 'pallet_dynamic_empty',
                         'pallet_loaded': 'pallet_dynamic_loaded'}
DYNAMIC_PALLET_DZ = 0.002   # m, ESTIMATED: spawn just above the floor or beam, not in contact
YAW90 = 1.5708

WOOD, BLOCK, CARD, CARD2 = (0.62, 0.45, 0.25), (0.5, 0.36, 0.2), (0.70, 0.54, 0.33), (0.64, 0.48, 0.29)
BLUE, ORANGE, YELLOW, BLACK = (0.10, 0.26, 0.55), (0.85, 0.40, 0.05), (0.92, 0.72, 0.02), (0.08, 0.08, 0.08)
WALL, GREY, FLOOR, RED = (0.74, 0.73, 0.69), (0.45, 0.46, 0.48), (0.52, 0.53, 0.54), (0.62, 0.22, 0.20)
GREEN, WHITE, DARK = (0.10, 0.60, 0.22), (0.90, 0.90, 0.90), (0.22, 0.24, 0.27)


def num(value):
    text = f'{value:.4f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text


def vec(values):
    return ' '.join(num(v) for v in values)


def geometry(size):
    return f'<geometry><box><size>{vec(size)}</size></box></geometry>'


def visual(name, pos, size, colour):
    c = vec(colour) + ' 1'
    return (f'<visual name="{name}_visual"><pose>{vec(pos)} 0 0 0</pose>{geometry(size)}'
            f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse>'
            '<specular>0.05 0.05 0.05 1</specular></material></visual>')


def surface(mu):
    return f'<surface><friction><ode><mu>{num(mu)}</mu><mu2>{num(mu)}</mu2></ode></friction></surface>'


def collision(name, pos, size, mu=None):
    extra = '' if mu is None else surface(mu)
    return f'<collision name="{name}_collision"><pose>{vec(pos)} 0 0 0</pose>{geometry(size)}{extra}</collision>'


def solid(name, pos, size, colour):
    return [visual(name, pos, size, colour), collision(name, pos, size)]


# --- own models ------------------------------------------------------------
def pallet_parts(z=0.0, prefix=''):
    """1.2 (x, fork entry) x 0.8 x 0.144 m. Openings 0.100 high, |y| 0.0725-0.300."""
    out = []
    boards = ((-0.35, 0.10), (0.0, 0.145), (0.35, 0.10))
    for j, (y, width) in enumerate(boards):
        out += solid(f'{prefix}bottom_{j}', (0, y, z + 0.011), (1.2, width, 0.022), WOOD)
        for i, x in enumerate((-0.5275, 0.0, 0.5275)):
            out += solid(f'{prefix}block_{j}_{i}', (x, y, z + 0.061), (0.145, width, 0.078), BLOCK)
    for i, x in enumerate((-0.5275, 0.0, 0.5275)):
        out += solid(f'{prefix}cross_{i}', (x, 0, z + 0.111), (0.145, 0.8, 0.022), WOOD)
    for i, (y, width) in enumerate(((-0.3275, 0.145), (-0.1675, 0.1), (0, 0.145), (0.1675, 0.1), (0.3275, 0.145))):
        out.append(visual(f'{prefix}top_{i}', (0, y, z + 0.133), (1.2, width, 0.022), WOOD))
    out.append(collision(f'{prefix}deck', (0, 0, z + 0.133), (1.2, 0.8, 0.022)))
    return out


def loaded_parts():
    out = pallet_parts()
    layer = CARGO_H / 2
    for k in range(2):
        for i, x in enumerate((-0.295, 0.295)):
            for j, y in enumerate((-0.195, 0.195)):
                out.append(visual(f'carton_{k}_{i}_{j}', (x, y, 0.144 + layer * (k + 0.5)),
                                  (0.575, 0.375, layer - 0.006), CARD if (i + j + k) % 2 else CARD2))
    out.append(collision('cargo', (0, 0, 0.144 + CARGO_H / 2), (1.17, 0.77, CARGO_H)))
    return out


def stack_parts():
    return [p for n in range(5) for p in pallet_parts(0.144 * n, f'p{n}_')]


def rack_parts():
    """Open at floor level. Front and back beams lie inside the 1.2 m pallet length."""
    out = []
    px, py = (RACK_W - POST) / 2, (RACK_D - POST) / 2
    for i, x in enumerate((-px, px)):
        for j, y in enumerate((-py, py)):
            out += solid(f'upright_{i}_{j}', (x, y, RACK_H / 2), (POST, POST, RACK_H), BLUE)
        for k, z in enumerate((0.25, RACK_LEVEL_1 + 0.45, RACK_H - 0.05)):
            out += solid(f'end_brace_{i}_{k}', (x, 0, z), (0.03, RACK_D - 2 * POST, 0.04), BLUE)
    for k, top in enumerate((RACK_LEVEL_1, RACK_LEVEL_2), 1):
        for j, y in enumerate((-py, py)):
            pos, size = (0, y, top - BEAM_H / 2), (RACK_W - 2 * POST, POST, BEAM_H)
            out += [visual(f'beam_{k}_{j}', pos, size, ORANGE), collision(f'beam_{k}_{j}', pos, size, MU_BEAM)]
    return out


def carton_parts():
    return solid('carton', (0, 0, 0.15), (0.4, 0.3, 0.3), CARD) + [
        visual('tape', (0, 0, 0.3005), (0.402, 0.05, 0.001), BLOCK)]


def barrier_parts():
    out = []
    for i, x in enumerate((-0.95, 0.0, 0.95)):
        out += solid(f'post_{i}', (x, 0, 0.5), (0.1, 0.1, 1.0), YELLOW)
        out.append(visual(f'foot_{i}', (x, 0, 0.006), (0.1, 0.2, 0.012), BLACK))
    for i, z in enumerate((0.45, 0.9)):
        out += solid(f'rail_{i}', (0, 0, z), (2.0, 0.06, 0.12), YELLOW)
    return out


def dock_parts():
    """Closed dock door panel, appearance only. Front faces -x; the wall stays solid."""
    out = [visual('panel', (-0.01, 0, 1.35), (0.02, 3.0, 2.7), GREY)]
    for k in range(1, 9):
        out.append(visual(f'slat_{k}', (-0.022, 0, 0.3 * k), (0.004, 3.0, 0.02), DARK))
    for i, y in enumerate((-1.55, 1.55)):
        out.append(visual(f'frame_{i}', (-0.025, y, 1.4), (0.05, 0.1, 2.8), YELLOW))
    out.append(visual('lintel', (-0.025, 0, 2.77), (0.05, 3.2, 0.1), YELLOW))
    return out


def column_parts():
    return solid('column', (0, 0, 2.0), (0.3, 0.3, 4.0), GREY) + [
        visual('guard', (0, 0, 0.25), (0.31, 0.31, 0.5), YELLOW)]


def obstacle_parts():
    return solid('crate', (0, 0, 0.25), (0.6, 0.6, 0.5), RED)


OWN_MODELS = {
    'pallet_empty': (pallet_parts, 'Empty pallet 1.2 x 0.8 x 0.144 m (placeholder size). Fork entry along x.'),
    'pallet_loaded': (loaded_parts, f'Pallet with {CARGO_H} m of cartons. Static; payload mass TBD.'),
    'pallet_stack': (stack_parts, 'Five stacked empty pallets, 0.72 m.'),
    'pallet_rack': (rack_parts, f'Pallet rack bay, beam tops {RACK_LEVEL_1} and {RACK_LEVEL_2} m.'),
    'cardboard_box': (carton_parts, 'Cardboard box 0.4 x 0.3 x 0.3 m.'),
    'safety_barrier': (barrier_parts, 'Safety barrier 2.0 x 0.2 x 1.0 m.'),
    'loading_dock': (dock_parts, 'Closed loading dock door panel, appearance only.'),
    'warehouse_column': (column_parts, 'Structural column 0.3 x 0.3 x 4.0 m.'),
    'warehouse_obstacle': (obstacle_parts, 'Static test crate 0.6 x 0.6 x 0.5 m.'),
}


def model_xml(name, parts, indent='    '):
    body = '\n'.join(f'{indent}  {p}' for p in parts)
    return f'{indent}<link name="link">\n{body}\n{indent}</link>'


def write_models():
    for name, (builder, text) in OWN_MODELS.items():
        folder = PKG / 'models' / name
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'model.config').write_text(
            f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n  <description>{text}</description>\n</model>\n')
        (folder / 'model.sdf').write_text(
            f'<?xml version="1.0"?>\n<!-- Generated by tools/generate_warehouse.py. {text} -->\n'
            f'<sdf version="1.9">\n  <model name="{name}">\n    <static>true</static>\n'
            f'{model_xml(name, builder())}\n  </model>\n</sdf>\n')


# --- dynamic test pallets (Step 06B) ------------------------------------------
def box_inertia(m, size):
    a, b, c = size
    return (m * (b * b + c * c) / 12, m * (a * a + c * c) / 12, m * (a * a + b * b) / 12)


def combined_inertial(bodies):
    """bodies: (mass, (x, y, z), box size). Returns mass, CoM and inertia about the CoM."""
    mass = sum(b[0] for b in bodies)
    com = [sum(b[0] * b[1][k] for b in bodies) / mass for k in range(3)]
    ixx = iyy = izz = ixy = ixz = iyz = 0.0
    for m, pos, size in bodies:
        a, b, c = box_inertia(m, size)
        dx, dy, dz = (pos[k] - com[k] for k in range(3))
        ixx += a + m * (dy * dy + dz * dz)
        iyy += b + m * (dx * dx + dz * dz)
        izz += c + m * (dx * dx + dy * dy)
        ixy -= m * dx * dy
        ixz -= m * dx * dz
        iyz -= m * dy * dz
    return mass, com, (ixx, ixy, ixz, iyy, iyz, izz)


def dynamic_model(name, text, cargo_mass=0.0, cargo_x=0.0):
    """Pallet that can move. Cargo is part of the same rigid body and cannot shift."""
    parts = [p.replace('</geometry></collision>', f'</geometry>{surface(MU_PALLET)}</collision>')
             for p in pallet_parts()]
    bodies = [(PALLET_MASS, (0, 0, 0.072), (1.2, 0.8, 0.144))]  # solid-box approximation
    if cargo_mass:
        pos, size = (cargo_x, 0, 0.144 + CARGO_H / 2), (1.17, 0.77, CARGO_H)
        parts += [visual('cargo', pos, size, CARD), collision('cargo', pos, size, MU_PALLET)]
        bodies.append((cargo_mass, pos, size))
    mass, com, i = combined_inertial(bodies)
    tags = ''.join(f'<{k}>{num(v)}</{k}>' for k, v in zip(('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'), i))
    inertial = f'<inertial><pose>{vec(com)} 0 0 0</pose><mass>{num(mass)}</mass><inertia>{tags}</inertia></inertial>'
    folder = PKG / 'models' / name
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
        f'  <sdf version="1.9">model.sdf</sdf>\n  <description>{text}</description>\n</model>\n')
    (folder / 'model.sdf').write_text(
        f'<?xml version="1.0"?>\n<!-- Generated by tools/generate_warehouse.py. {text} -->\n'
        f'<sdf version="1.9">\n  <model name="{name}">\n'
        f'{model_xml(name, [inertial] + parts)}\n  </model>\n</sdf>\n')


# name: (description, cargo mass [kg], cargo offset toward +x [m])
DYNAMIC_MODELS = {
    'pallet_dynamic_empty': ('Movable test pallet, 20 kg (ESTIMATE).', 0.0, 0.0),
    'pallet_dynamic_loaded': ('Movable test pallet with cargo, 50 kg total (ESTIMATE).', 30.0, 0.0),
    'pallet_dynamic_offset_100': ('Test only: 50 kg, cargo 0.10 m off centre.', 30.0, 0.10),
    'pallet_dynamic_offset_150': ('Test only: 50 kg, cargo 0.15 m off centre.', 30.0, 0.15),
    'pallet_dynamic_overload': ('Negative test only: 150 kg, above the simulated lift effort.', 130.0, 0.0),
}


# --- worlds ----------------------------------------------------------------
def include(model, name, x, y, z=0.0, yaw=0.0):
    static = 'true'
    if DYNAMIC_PALLETS and model in DYNAMIC_PALLET_MODELS:
        model, static, z = DYNAMIC_PALLET_MODELS[model], 'false', z + DYNAMIC_PALLET_DZ
    return (f'    <include><uri>model://{model}</uri><name>{name}</name><static>{static}</static>'
            f'<pose>{vec((x, y, z))} 0 0 {num(yaw)}</pose></include>')


def inline(name, parts):
    return f'    <model name="{name}">\n      <static>true</static>\n{model_xml(name, parts, "      ")}\n    </model>'


def shell():
    ground = ('    <model name="ground_plane">\n      <static>true</static>\n      <link name="link">\n'
              '        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>'
              f'{surface(MU_FLOOR)}</collision>\n'
              '        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>'
              '<material><ambient>0.25 0.26 0.27 1</ambient><diffuse>0.25 0.26 0.27 1</diffuse></material></visual>\n'
              '      </link>\n    </model>')
    floor = inline('warehouse_floor', [visual('floor', (0, 0, 0.0005), (2 * HALF_X, 2 * HALF_Y, 0.001), FLOOR)])
    walls = []
    for name, pos, size in (
            ('wall_north', (0, HALF_Y + WALL_T / 2, WALL_H / 2), (2 * HALF_X + 2 * WALL_T, WALL_T, WALL_H)),
            ('wall_south', (0, -HALF_Y - WALL_T / 2, WALL_H / 2), (2 * HALF_X + 2 * WALL_T, WALL_T, WALL_H)),
            ('wall_east', (HALF_X + WALL_T / 2, 0, WALL_H / 2), (WALL_T, 2 * HALF_Y, WALL_H)),
            ('wall_west', (-HALF_X - WALL_T / 2, 0, WALL_H / 2), (WALL_T, 2 * HALF_Y, WALL_H))):
        walls += solid(name, pos, size, WALL)
    return [ground, floor, inline('boundary_walls', walls)]


def outline(prefix, x0, x1, y0, y1, colour, z=0.002, width=0.06):
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    return [visual(f'{prefix}_s', (cx, y0, z), (x1 - x0, width, 0.001), colour),
            visual(f'{prefix}_n', (cx, y1, z), (x1 - x0, width, 0.001), colour),
            visual(f'{prefix}_w', (x0, cy, z), (width, y1 - y0, 0.001), colour),
            visual(f'{prefix}_e', (x1, cy, z), (width, y1 - y0, 0.001), colour)]


def markings(full):
    parts = outline('home', -11.6, -8.0, -7.8, -5.7, GREEN)
    parts += outline('dock_inbound', 8.0, 11.8, 3.0, 8.0, YELLOW) if full else []
    parts += outline('dock_outbound', 8.0, 11.8, -5.0, 0.0, ORANGE) if full else []
    parts += outline('staging', -3.9, 3.9, -6.32, -4.98, YELLOW)
    if full:
        # Painted walkway between pallet staging and packing
        for k, y in enumerate((-6.45, -7.85)):
            parts.append(visual(f'walkway_edge_{k}', (0, y, 0.002), (8.0, 0.08, 0.001), WHITE))
        for k in range(-7, 8):
            parts.append(visual(f'walkway_stripe_{k + 7}', (0.5 * k, -7.15, 0.0015), (0.2, 1.3, 0.001), (0.3, 0.55, 0.36)))
        # Aisle centre lines
        for name, y, x0, x1 in (('aisle_1', 5.9, -7.0, 3.0), ('aisle_2', 1.3, -7.0, 3.0), ('main', -3.3, -7.0, 6.3)):
            n = int((x1 - x0) / 0.8)
            parts += [visual(f'{name}_dash_{i}', (x0 + 0.8 * i + 0.2, y, 0.0018), (0.4, 0.05, 0.001), YELLOW) for i in range(n)]
    return inline('floor_markings', parts)


def rack_slot(row, bay, side):
    """side 'W' or 'E'. Returns (x, y). The pallet length lies along the rack depth (y)."""
    return BAYS[bay - 1] + (-SLOT_DX if side == 'W' else SLOT_DX), ROWS[row]


# Rack contents: (row, bay, side, level, model). Every other position is empty.
FULL_RACK_LOADS = [
    ('A', 1, 'W', 0, 'pallet_loaded'), ('A', 1, 'E', 1, 'pallet_loaded'), ('A', 2, 'W', 1, 'pallet_loaded'),
    ('A', 2, 'E', 0, 'pallet_empty'), ('A', 3, 'E', 0, 'pallet_loaded'), ('A', 4, 'W', 1, 'pallet_empty'),
    ('A', 4, 'E', 0, 'pallet_loaded'), ('A', 1, 'W', 2, 'pallet_loaded'), ('A', 3, 'W', 2, 'pallet_loaded'),
    ('A', 4, 'E', 2, 'pallet_loaded'),
    ('B', 1, 'E', 0, 'pallet_loaded'), ('B', 2, 'W', 0, 'pallet_empty'), ('B', 2, 'E', 1, 'pallet_loaded'),
    ('B', 3, 'W', 1, 'pallet_empty'), ('B', 4, 'W', 0, 'pallet_loaded'), ('B', 4, 'E', 1, 'pallet_loaded'),
    ('B', 2, 'W', 2, 'pallet_loaded'), ('B', 3, 'E', 2, 'pallet_loaded'),
    ('C', 1, 'W', 0, 'pallet_loaded'), ('C', 1, 'E', 1, 'pallet_empty'), ('C', 3, 'W', 0, 'pallet_empty'),
    ('C', 3, 'E', 1, 'pallet_loaded'), ('C', 4, 'E', 0, 'pallet_loaded'), ('C', 1, 'W', 2, 'pallet_loaded'),
    ('C', 4, 'W', 2, 'pallet_loaded'),
]
DEV_RACK_LOADS = [
    ('B', 1, 'E', 0, 'pallet_loaded'), ('B', 2, 'W', 0, 'pallet_empty'), ('B', 3, 'W', 1, 'pallet_empty'),
    ('C', 1, 'W', 0, 'pallet_loaded'), ('C', 3, 'W', 0, 'pallet_empty'), ('C', 3, 'E', 1, 'pallet_loaded'),
]
LEVEL_Z = {0: 0.0, 1: RACK_LEVEL_1, 2: RACK_LEVEL_2}


def racks(rows, loads):
    out = [include('pallet_rack', f'rack_{r}{i}', x, ROWS[r]) for r in rows for i, x in enumerate(BAYS, 1)]
    for row, bay, side, level, model in loads:
        x, y = rack_slot(row, bay, side)
        out.append(include(model, f'slot_{row}{bay}{side}_L{level}', x, y, LEVEL_Z[level], YAW90))
    return out


def obstacles():
    return [include('warehouse_obstacle', 'obstacle_crate', -9.8, 3.0),
            inline('obstacle_low', solid('low', (-9.0, 6.0, 0.15), (0.8, 0.5, 0.3), RED)),
            inline('obstacle_pillar', solid('pillar', (-10.4, 7.0, 1.25), (0.3, 0.3, 2.5), RED))]


def light(kind, name, pose, diffuse, extra):
    return (f'    <light type="{kind}" name="{name}"><cast_shadows>false</cast_shadows><pose>{pose} 0 0 0</pose>'
            f'<diffuse>{diffuse} 1</diffuse><specular>0.05 0.05 0.05 1</specular>{extra}</light>')


def world(title, items, lamps, name='lolo_warehouse'):
    sun = [light('directional', 'sun', '0 0 10', '0.70 0.70 0.67', '<direction>-0.4 0.2 -0.9</direction>'),
           light('directional', 'fill_light', '0 0 10', '0.30 0.30 0.33', '<direction>0.5 -0.3 -0.8</direction>')]
    return f'''<?xml version="1.0"?>
<!--
  {title}
  Gazebo Harmonic. Generated by tools/generate_warehouse.py: edit that file.
  All sizes and positions are simulation choices. The robot is not included.
  Home pose (reserved for spawning): x=-9.75 y=-6.75 z=0 yaw=0.
-->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <!-- Listing any system replaces the server defaults, so all are named -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- Step 06C. These do nothing unless a model has the matching sensor -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.50 0.50 0.50 1</ambient>
      <background>0.70 0.72 0.75 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>
{chr(10).join(sun + lamps)}

{chr(10).join(items)}
  </world>
</sdf>
'''


# One ArUco ID per pallet of the development world (marker on both 0.8 m faces).
# The pallet_aruco_<id> models come from tools/generate_marker_pallets.py.
DEV_PALLET_MARKERS = {
    'slot_B1E_L0': 0, 'slot_B2W_L0': 1, 'slot_B3W_L1': 2,
    'slot_C1W_L0': 3, 'slot_C3W_L0': 4, 'slot_C3E_L1': 5,
    'staging_P1': 6, 'dock_in_DI1': 7, 'dock_out_DO1': 8,
}


# Charging station at home (docking only, no battery behaviour). Model written by generate_marker_pallets.py.
# Marker face 1.46 m behind the home position: external_detection_translation_x of docking_server.yaml, so the
# docked pose is home and the fork tips stop 0.196 m short. SIMULATION values: the real contacts are TBD.
STATION_ID = 9
STATION_MODEL = f'charging_station_aruco_{STATION_ID}'
STATION_X, STATION_Y = -9.75 - 1.46, -6.75


def charging_station():
    return include(STATION_MODEL, 'charging_station', STATION_X, STATION_Y)


def with_marker(item):
    for name, marker_id in DEV_PALLET_MARKERS.items():
        if DYNAMIC_PALLETS and f'<name>{name}</name>' in item:
            start, end = item.index('model://'), item.index('</uri>')
            return f'{item[:start]}model://pallet_aruco_{marker_id}{item[end:]}'
    return item


def dev_items(markers=True):
    out = shell() + [markings(False)] + racks('BC', DEV_RACK_LOADS)
    out += [include('pallet_loaded', 'staging_P1', -2.6, -5.65, 0, YAW90),
            include('pallet_loaded', 'dock_in_DI1', 10.0, 7.0),
            include('pallet_empty', 'dock_out_DO1', 10.0, -1.0)]
    out += obstacles() + [charging_station()]
    return [with_marker(item) for item in out] if markers else out


def full_items():
    out = shell() + [markings(True)] + racks('ABC', FULL_RACK_LOADS)
    for i, x in enumerate((-2.6, 0.0, 2.6), 1):
        out.append(include('pallet_loaded', f'staging_P{i}', x, -5.65, 0, YAW90))
    for i, y in enumerate((7.0, 5.5, 4.0), 1):
        out.append(include('pallet_loaded', f'dock_in_DI{i}', 10.0, y))
    for i, y in enumerate((-1.0, -2.5, -4.0), 1):
        out.append(include('pallet_empty', f'dock_out_DO{i}', 10.0, y))
    out += obstacles() + [charging_station()]
    columns = [(x, y) for y in (-8.85, 8.85) for x in (-11.85, -7.6, 6.0, 11.85)]
    out += [include('warehouse_column', f'column_{i}', x, y) for i, (x, y) in enumerate(columns, 1)]
    out += [include('safety_barrier', 'barrier_south', 7.9, -6.0), include('safety_barrier', 'barrier_north', 7.9, 8.6),
            include('loading_dock', 'dock_door_inbound', HALF_X, 5.5), include('loading_dock', 'dock_door_outbound', HALF_X, -2.5),
            include('pallet_stack', 'pallet_stack_1', 5.0, -8.2)]

    out.append('\n    <!-- ===== DECORATION START (removable: nothing else depends on it) ===== -->')
    out += [include('Packing_Station', f'packing_station_{i}', x, -8.40, 0, YAW90) for i, x in enumerate((-2.6, 0.0, 2.6), 1)]
    boxes = [(-1.3, -8.55, 0.0), (-1.3, -8.55, 0.3), (1.3, -8.55, 0.0), (-4.2, -8.6, 0.0), (-4.65, -8.6, 0.0), (-4.42, -8.6, 0.3), (-4.2, -8.2, 0.0)]
    out += [include('cardboard_box', f'carton_{i}', x, y, z) for i, (x, y, z) in enumerate(boxes, 1)]
    out += [include('Pallet_Jack', 'pallet_jack_1', 6.6, -7.0, 0, YAW90),
            include('55gal_Drum', 'drum_1', 11.5, -5.7),
            include('Cable_Spool', 'cable_spool_1', 11.2, -7.2),
            include('Ladder', 'ladder_1', -11.55, 0.35),
            include('Hand_Cart', 'hand_cart_1', 8.0, -8.2, 0, -YAW90)]
    out.append('    <!-- ===== DECORATION END ===== -->')
    return out


def test_items():
    """Flat floor and one rack bay far from the spawn point (physics tests)."""
    return [shell()[0], include('pallet_rack', 'rack_test', -8.0, 0.0, 0, 0)]


def main():
    write_models()
    for name, (text, cargo_mass, cargo_x) in DYNAMIC_MODELS.items():
        dynamic_model(name, text, cargo_mass, cargo_x)
    lamps = [light('point', f'lamp_{i}', f'{x} {y} 3.8', '0.25 0.25 0.23',
                   '<attenuation><range>14</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>')
             for i, (x, y) in enumerate(((-6, 4), (5, 4), (-6, -5), (5, -5)), 1)]
    worlds = PKG / 'worlds'
    (worlds / 'lolo_warehouse_dev.sdf').write_text(world('LOLO warehouse: light development world.', dev_items(), []))
    (worlds / 'lolo_warehouse.sdf').write_text(world('LOLO warehouse: full demonstration world.', full_items(), lamps))
    (worlds / 'lolo_physics_test.sdf').write_text(
        world('LOLO physics test world (Step 06B): flat floor and one rack bay.', test_items(), [], 'lolo_physics_test'))
    print(f'Generated {len(OWN_MODELS) + len(DYNAMIC_MODELS)} models and 3 worlds in {PKG}')


if __name__ == '__main__':
    main()
