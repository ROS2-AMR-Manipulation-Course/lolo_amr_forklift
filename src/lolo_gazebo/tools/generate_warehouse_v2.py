#!/usr/bin/env python3
"""Generate worlds/lolo_warehouse_v2.sdf (docs/13_WAREHOUSE_V2.md, stage W1: static world).

    python3 tools/generate_warehouse_v2.py

Reuses the helpers and models of generate_warehouse.py and changes none of its outputs. All sizes and
positions are ESTIMATED simulation choices. No moving obstacles (W4). Marker pallets on IN1-IN4, S1-S3 and in the racks (W3).

The layout below is written with (0, 0) at the middle of the building. shift_to_home() then moves the whole
world so that the home position in front of charger 1 is the world origin, which is also the map origin.
"""
import re

import generate_warehouse as gw

gw.HALF_X, gw.HALF_Y = 20.0, 15.0          # 40 x 30 m

ROAD, ROAD_LINE = (0.30, 0.31, 0.33), gw.WHITE
PURPLE, TEAL = (0.45, 0.30, 0.65), (0.05, 0.50, 0.47)

# Roads: outer ring 3.5 m (one-way, counter-clockwise), centre road 4.5 m (two-way)
ROADS = (('north', -13.0, 13.0, 8.0, 11.5), ('south', -13.0, 13.0, -11.5, -8.0),
         ('west', -13.0, -9.5, -8.0, 8.0), ('east', 9.5, 13.0, -8.0, 8.0),
         ('centre', -2.25, 2.25, -8.0, 8.0))

# Racks: blocks A (west) and B (east), 4 rows of two modules each; rows 2 and 3 back to back
RACK_ROWS = {1: 6.3, 2: 0.6, 3: -0.6, 4: -6.3}
RACK_BAYS = {'A': (-7.155, -4.595), 'B': (4.595, 7.155)}
# Static cargo in the racks (decoration and lidar features): (block, row, module, side, level)
LOADS = [('A', 1, 1, -1, 0), ('A', 1, 2, 1, 1), ('A', 2, 1, 1, 1), ('A', 2, 2, -1, 0), ('A', 3, 2, 1, 2),
         ('A', 4, 1, -1, 1), ('A', 4, 2, 1, 0), ('B', 1, 1, 1, 0), ('B', 1, 2, -1, 2), ('B', 2, 2, 1, 1),
         ('B', 3, 1, -1, 0), ('B', 3, 2, -1, 1), ('B', 4, 1, 1, 2), ('B', 4, 2, 1, 0)]

MOVABLE_LEVELS = (0, 1, 2)              # all rack loads are NOT static (level 2 is above the lift reach; docs/10 section 13)
RACK_FIRST_ID = 10                       # marker pallets 10 to 23 for the 14 LOADS (generate_marker_pallets.py)
CHARGERS = {1: -5.0, 2: -8.2}              # y of the two charging stations
STATION_X = -19.75
HOME = (STATION_X + 1.46, CHARGERS[1])     # tail-first in front of charger 1, as in the old world
SPOTS = {'IN': [(18.6, y) for y in (9.3, 7.4, 5.5, 3.6)],
         'OUT': [(18.6, y) for y in (-4.6, -6.5, -8.4, -10.3)],
         'S': [(-18.2, y) for y in (8.8, 6.6, 4.4)]}
# Movable marker pallets (W3, docs/13_WAREHOUSE_V2.md): ArUco ids 0-6 on IN1-IN4 and S1-S3, in the SPOTS above.
# Models pallet_aruco_<id> come from generate_marker_pallets.py; ids 7 and 8 stay free, 9 is the charger.
# Pallet long axis along x (yaw 0), as the dock pallets of the development world; markers are on both x faces.
MARKER_PALLETS = [(f'pallet_IN{i}', n, SPOTS['IN'][i - 1]) for i, n in enumerate(range(0, 4), 1)] + \
                 [(f'pallet_S{i}', n, SPOTS['S'][i - 1]) for i, n in enumerate(range(4, 7), 1)]


def marker_pallets():
    # written directly: gw.include() would make the model static
    return [f'    <include><uri>model://pallet_aruco_{n}</uri><name>{name}</name><static>false</static>'
            f'<pose>{gw.vec((x, y, gw.DYNAMIC_PALLET_DZ))} 0 0 0</pose></include>' for name, n, (x, y) in MARKER_PALLETS]


def flat(name, x0, x1, y0, y1, colour, z):
    """Paint: visual only, no collision."""
    return gw.visual(name, ((x0 + x1) / 2, (y0 + y1) / 2, z), (x1 - x0, y1 - y0, 0.001), colour)


def arrow(name, x, y, dx, dy):
    """Lane arrow at (x, y) pointing along (dx, dy), one of the four axis directions."""
    def bar(part, along, across, length, width):
        cx, cy = x + dx * along - dy * across, y + dy * along + dx * across
        size = (length, width) if dx else (width, length)
        return gw.visual(f'{name}_{part}', (cx, cy, 0.0035), (*size, 0.001), gw.YELLOW)
    return [bar('shaft', -0.2, 0, 1.0, 0.14), bar('head_a', 0.4, 0, 0.2, 0.5), bar('head_b', 0.6, 0, 0.2, 0.22)]


def road_paint():
    parts = [flat(f'road_{n}', x0, x1, y0, y1, ROAD, 0.0015) for n, x0, x1, y0, y1 in ROADS]
    # dashed centre lines: along the ring and the centre road
    for k in range(26):
        for n, y in (('n', 9.75), ('s', -9.75)):
            parts.append(flat(f'dash_{n}{k}', -13 + k, -12.4 + k, y - 0.03, y + 0.03, ROAD_LINE, 0.0025))
    for k in range(16):
        for n, x, colour in (('w', -11.25, ROAD_LINE), ('c', 0.0, gw.YELLOW), ('e', 11.25, ROAD_LINE)):
            parts.append(flat(f'dash_{n}{k}', x - 0.03, x + 0.03, -8 + k, -7.4 + k, colour, 0.0025))
    for i, x in enumerate((-6.0, 6.0)):
        parts += arrow(f'arrow_n{i}', x, 10.6, -1, 0) + arrow(f'arrow_s{i}', x, -10.6, 1, 0)
    for i, y in enumerate((-4.0, 4.0)):
        parts += arrow(f'arrow_w{i}', -12.1, y, 0, -1) + arrow(f'arrow_e{i}', 12.1, y, 0, 1)
    parts += arrow('arrow_c_down', -1.15, 3.4, 0, -1) + arrow('arrow_c_up', 1.15, -3.4, 0, 1)
    # zebra crossings
    for k in range(6):
        parts.append(flat(f'zebra_s{k}', -3.5 + 0.3 * k, -3.35 + 0.3 * k, -11.5, -8.0, ROAD_LINE, 0.003))
        parts.append(flat(f'zebra_n{k}', -3.5 + 0.3 * k, -3.35 + 0.3 * k, 8.0, 11.5, ROAD_LINE, 0.003))
        parts.append(flat(f'zebra_e{k}', 9.5, 13.0, -2.2 + 0.27 * k, -2.065 + 0.27 * k, ROAD_LINE, 0.003))
    return gw.inline('road_markings', parts)


def zone_paint():
    parts = []
    for name, x0, x1, y0, y1, colour in (
            ('inbound', 13.3, 19.8, 2.5, 11.5, gw.GREEN), ('outbound', 13.3, 19.8, -11.5, -2.5, gw.ORANGE),
            ('staging', -19.8, -13.3, 2.0, 11.5, PURPLE), ('charging', -19.9, -13.3, -13.8, -2.0, TEAL)):
        parts += gw.outline(name, x0, x1, y0, y1, colour, z=0.002, width=0.1)
    for group, spots in SPOTS.items():
        for i, (x, y) in enumerate(spots, 1):
            parts += gw.outline(f'spot_{group}{i}', x - 0.65, x + 0.65, y - 0.45, y + 0.45, gw.YELLOW)
    for n, y in CHARGERS.items():
        parts += gw.outline(f'bay_{n}', STATION_X + 0.1, -16.0, y - 0.75, y + 0.75, TEAL)
    # pedestrian walkway
    for k in range(36):
        parts.append(flat(f'walk_{k}', -9 + 0.5 * k, -8.75 + 0.5 * k, -14.7, -12.2, (0.3, 0.55, 0.36), 0.0015))
    return gw.inline('zone_markings', parts)


def rack_items():
    out = []
    for block, modules in RACK_BAYS.items():
        for row, y in RACK_ROWS.items():
            out += [gw.include('pallet_rack', f'rack_{block}{row}_{m}', x, y) for m, x in enumerate(modules, 1)]
    for k, (block, row, module, side, level) in enumerate(LOADS):
        x, y, z = RACK_BAYS[block][module - 1] + side * gw.SLOT_DX, RACK_ROWS[row], gw.LEVEL_Z[level]
        # written directly (static): gw.include() would turn a pallet into a movable one. Marker pallet 10 + k
        # (ArUco ids 10 + k, 40 + k, 70 + k on both entry faces, which face the aisles)
        static = 'false' if level in MOVABLE_LEVELS else 'true'
        out.append(f'    <include><uri>model://pallet_aruco_{RACK_FIRST_ID + k}</uri><name>cargo_{block}{row}{module}{"WE"[side > 0]}_L{level}'
                   f'</name><static>{static}</static><pose>{gw.vec((x, y, z))} 0 0 {gw.num(gw.YAW90)}</pose></include>')
    return out


def v2_items():
    out = gw.shell() + [road_paint(), zone_paint()] + rack_items()
    out += marker_pallets()
    out += [gw.include(gw.STATION_MODEL, f'charging_station_{n}', STATION_X, y) for n, y in CHARGERS.items()]
    columns = [(x, y) for x in (-13.15, 13.15) for y in (-13.5, 0.0, 13.5)]
    out += [gw.include('warehouse_column', f'column_{i}', x, y) for i, (x, y) in enumerate(columns, 1)]
    out += [gw.include('loading_dock', 'dock_door_inbound', gw.HALF_X, 6.0),
            gw.include('loading_dock', 'dock_door_outbound', gw.HALF_X, -7.5)]
    # barriers between the walkway and the south road, open at the zebra crossing
    out += [gw.include('safety_barrier', f'barrier_{i}', x, -11.85)
            for i, x in enumerate((-8.0, -4.7, -0.5, 1.9, 4.3, 6.7), 1)]
    out.append(gw.inline('control_room', gw.solid('office', (5.5, 14.0, 1.25), (7.0, 1.6, 2.5), gw.GREY)
                         + [gw.visual('window', (5.5, 13.19, 1.5), (6.0, 0.02, 0.9), gw.BLUE)]))
    out += [gw.include('Packing_Station', f'packing_station_{i}', x, 13.6, 0, -gw.YAW90)
            for i, x in enumerate((-7.6, -5.0, -2.4), 1)]
    out += [gw.include('pallet_stack', 'pallet_stack_1', -16.5, 13.4), gw.include('pallet_stack', 'pallet_stack_2', 16.5, 13.4),
            gw.include('Pallet_Jack', 'pallet_jack_1', 14.5, 13.2, 0, gw.YAW90),
            gw.include('Hand_Cart', 'hand_cart_1', -12.0, 14.0)]
    # roof slab on top of the walls (thickness 0.1 m ESTIMATED)
    out.append(gw.inline('warehouse_roof', gw.solid(
        'roof', (0, 0, gw.WALL_H + 0.05),
        (2 * gw.HALF_X + 2 * gw.WALL_T, 2 * gw.HALF_Y + 2 * gw.WALL_T, 0.1), gw.GREY)))
    return out


def shift_to_home(text):
    """Move every light, included model and inline model so that HOME becomes (0, 0)."""
    dx, dy = -HOME[0], -HOME[1]

    def moved(m):
        x, y = float(m.group(2)) + dx, float(m.group(3)) + dy
        return f'{m.group(1)}{gw.num(round(x, 4))} {gw.num(round(y, 4))} '

    # only the poses of lights and includes; poses inside inline models are relative to their model
    text = re.sub(r'(<(?:light|include)\b[^\n]*?<pose>)(\S+) (\S+) ', moved, text)
    return re.sub(r'(\n    <model name="[^"]+">\n)',
                  lambda m: f'{m.group(1)}      <pose>{gw.num(dx)} {gw.num(dy)} 0 0 0 0</pose>\n', text)


def main():
    gw.WALL_H = 6.0   # v2 only: building height ESTIMATED, TBD vs real site (other worlds keep 3 m)
    lamps = [gw.light('point', f'lamp_{i}', f'{x} {y} 5.5', '1.0 1.0 0.92',
                      '<intensity>1.5</intensity><attenuation><range>18</range><constant>0.6</constant><linear>0.05</linear>'
                      '<quadratic>0.01</quadratic></attenuation>')
             for i, (x, y) in enumerate(((-13, 7), (0, 7), (13, 7), (-13, -7), (0, -7), (13, -7)), 1)]
    text = gw.world('LOLO warehouse v2: smart warehouse 40 x 30 m (stage W1 plus marker pallets).', v2_items(), lamps)
    text = text.replace('tools/generate_warehouse.py', 'tools/generate_warehouse_v2.py').replace(
        'x=-9.75 y=-6.75', 'x=0 y=0')
    # dark interior: dim ambient, sun and fill (shadows are off, so the sun would light through the roof)
    text = (text.replace('<ambient>0.50 0.50 0.50 1</ambient>', '<ambient>0.30 0.30 0.36 1</ambient>')
                .replace('<background>0.70 0.72 0.75 1</background>', '<background>0.02 0.02 0.03 1</background>')
                .replace('<diffuse>0.70 0.70 0.67 1</diffuse>', '<diffuse>0.09 0.09 0.09 1</diffuse>')
                .replace('<diffuse>0.30 0.30 0.33 1</diffuse>', '<diffuse>0.06 0.06 0.06 1</diffuse>'))
    text = shift_to_home(text)
    path = gw.PKG / 'worlds' / 'lolo_warehouse_v2.sdf'
    path.write_text(text)
    print(f'Wrote {path}')


if __name__ == '__main__':
    main()
