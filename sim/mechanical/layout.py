"""GPL-3.0-only. Preliminary mechanical layout calculations for the PDR (26 Nov 2026).

Everything here is CALCULATED from stated dimensions. Nothing is measured.
Each input is tagged:
  vendor   - seller/manufacturer listing or datasheet (see SOURCES)
  kicad    - read from the current KiCad file
  design   - a choice made in this layout (can be changed)
  assumed  - an allowance with no source; replace with a measurement

Coordinate frame (plan view, looking down from the top, mm):
  origin on the can axis; +y towards MAIN, -y towards the Pi and the radio
  antenna, -x towards POWER, +x towards the battery leads and XT30.
  z is up from the outside of the bottom bulkhead (z = 0).

Run:  python sim/mechanical/layout.py   (prints tables, writes results JSON)
"""
from __future__ import annotations

import json
import math
from pathlib import Path

G = 9.81

# ---------------------------------------------------------------- limits
LIMIT_DIAMETER = 66.0   # rule 1, 2026-27 guidelines
LIMIT_HEIGHT = 115.0    # rule 1
PARACHUTE_LOAD_N = 50.0  # rule 9
LAUNCH_G = 20.0         # rule 11

# ---------------------------------------------------------------- envelope (design)
SHELL_OD = 64.0          # design: 1 mm radial allowance for print tolerance and gauge
SLEEVE_WALL = 1.0        # design: two 0.5 mm extrusion lines; not primary structure
SLEEVE_ID = SHELL_OD - 2 * SLEEVE_WALL
R_IN = SLEEVE_ID / 2

# ---------------------------------------------------------------- component dimensions
PARTS = {
    'battery': dict(x=37.5, y=19.5, z=67.8, tag='vendor',
                    note='KeepPower 2S1P NCR18650GA, max 19.5 x 37.5 x 67.8 mm (flight_computer_bom.md)'),
    'pi': dict(x=30.0, z=65.0, board=1.4, parts=3.5, tag='vendor',
               note='Pi Zero 2 W 65 x 30 mm; part height above board assumed 3.5 mm (no headers fitted)'),
    'main': dict(x=40.0, z=60.0, board=1.6, parts=4.5, tag='kicad',
                 note='pcb/cansat_main Edge.Cuts 40 x 60 mm; all parts on F.Cu; tallest part buzzer 4.5 mm'),
    'camera_board': dict(x=38.0, y=38.0, tag='vendor', note='Raspberry Pi Global Shutter Camera board 38 x 38 mm'),
    'gnss_patch': dict(x=25.1, y=25.1, z=7.4, tag='vendor', note='Taoglas AGGP.25F.07.0060A 25.1 x 25.1 x 7.4 mm'),
    'rf_board': dict(d=58.0, t=1.6, tag='design', note='RF outline not drawn yet; this layout allocates a 58 mm disc'),
    'power_board': dict(y=18.0, z=60.0, board=1.6, parts=3.0, tag='design',
                        note='POWER outline not drawn yet; this layout allocates 18 x 60 mm, parts <= 3 mm'),
    'lora_fpc': dict(w=20.0, z=69.3, t=0.2, tag='vendor', note='Taoglas FXP895.07.0200C 69.3 x 20 x 0.2 mm'),
}

# ---------------------------------------------------------------- layout choices
FOAM = 0.5               # design: closed-cell pad each face of the battery
BOX_WALL = 1.5           # design: battery box wall
STANDOFF_MAIN = 2.0      # design: MAIN has no back-side parts (kicad), so a low standoff is enough
STANDOFF_PI = 2.5        # design: Pi back has test pads/solder only
STANDOFF_POWER = 2.0     # design
ROD_XY = (23.5, 12.5)    # design: four M3 tie rods at (+-23.5, +-12.5)
ROD_D = 3.0
BOSS_OD = 5.0            # design: integral tube around each rod
DUCT_HALF_W = 4.0        # design: temperature duct clear width 8 mm at +y
DUCT_INNER_R = 25.8      # design: inner face of the duct's inner wall
FPC_CARRIER_R = 28.5     # design: inner face of the 1 mm antenna carrier at -y

# Height stack, bottom to top. (name, thickness mm, tag, note)
STACK = [
    ('Bottom bulkhead (window in 1.5 mm counterbore, 1.0 mm recess)', 2.5, 'design', ''),
    ('Air gap, window to lens front', 0.5, 'design', ''),
    ('Optical stack: lens front to back of camera board and its parts', 30.0, 'assumed',
     'Camera body listed 19.8 mm deep; 2.5 mm M12 lens 18 mm long; adapter depth not published. MEASURE.'),
    ('Cradle floor (carries battery)', 2.0, 'design', 'sized by landing case, see LOADS'),
    ('Foam pad', FOAM, 'design', ''),
    ('Battery pack', PARTS['battery']['z'], 'vendor', ''),
    ('Foam pad', FOAM, 'design', ''),
    ('RF board (all parts on the top face)', PARTS['rf_board']['t'], 'design', ''),
    ('GNSS patch', PARTS['gnss_patch']['z'], 'vendor', ''),
    ('Top bulkhead skin over the patch', 0.6, 'design', 'three 0.2 mm layers; RF-transparent'),
]


def height_stack():
    z = 0.0
    rows = []
    for name, t, tag, note in STACK:
        rows.append(dict(item=name, z_bottom=round(z, 2), thickness=t, z_top=round(z + t, 2), tag=tag, note=note))
        z += t
    return rows, z


def _r(x, y):
    return math.hypot(x, y)


def clearances():
    """Plan-view clearances in the battery bay and camera bay (mm). Positive = clear."""
    b = PARTS['battery']
    box_x = b['x'] / 2 + FOAM + BOX_WALL          # outer face of battery box end walls
    box_y = b['y'] / 2 + FOAM + BOX_WALL          # outer face of box long walls
    rod_r = _r(*ROD_XY)
    boss_out = rod_r + BOSS_OD / 2
    boss_x_in = ROD_XY[0] - BOSS_OD / 2
    boss_y_in = ROD_XY[1] - BOSS_OD / 2

    m = PARTS['main']
    main_back = box_y + STANDOFF_MAIN
    main_front = main_back + m['board']
    main_top = main_front + m['parts']

    p = PARTS['pi']
    pi_back = box_y + STANDOFF_PI
    pi_top = pi_back + p['board'] + p['parts']

    pw = PARTS['power_board']
    pw_back = box_x + STANDOFF_POWER
    pw_top = pw_back + pw['board'] + pw['parts']

    cam = PARTS['camera_board']
    fpc_outer = FPC_CARRIER_R + 1.0 + PARTS['lora_fpc']['t']

    rows = [
        ('MAIN part corner to sleeve', R_IN - _r(m['x'] / 2, main_top)),
        ('MAIN board edge to rod boss (x)', boss_x_in - m['x'] / 2),
        ('Pi part corner to sleeve', R_IN - _r(p['x'] / 2, pi_top)),
        ('Pi board edge to rod boss (x)', boss_x_in - p['x'] / 2),
        ('POWER part corner to sleeve', R_IN - _r(pw_top, pw['y'] / 2)),
        ('POWER board edge to rod boss (y)', boss_y_in - pw['y'] / 2),
        ('Rod boss to sleeve', R_IN - boss_out),
        ('Battery box corner to rod boss', _r(ROD_XY[0] - box_x, ROD_XY[1] - box_y) - BOSS_OD / 2),
        ('Temperature duct inner wall to MAIN parts', DUCT_INNER_R - main_top),
        ('Radio antenna carrier to Pi parts', FPC_CARRIER_R - pi_top),
        ('Radio antenna face to sleeve', R_IN - fpc_outer),
        ('Camera board corner to sleeve', R_IN - _r(cam['x'] / 2, cam['y'] / 2)),
        ('Camera board edge to post (x)', boss_x_in - cam['x'] / 2),
        ('GNSS patch corner to RF board edge', PARTS['rf_board']['d'] / 2 - _r(12.55, 12.55)),
    ]
    geometry = dict(box_x=box_x, box_y=box_y, rod_r=rod_r, boss_out=boss_out, main_back=main_back,
                    main_front=main_front, main_top=main_top, pi_back=pi_back, pi_top=pi_top,
                    power_back=pw_back, power_top=pw_top, fpc_outer=fpc_outer)
    return [dict(item=k, clearance=round(v, 2)) for k, v in rows], geometry


# ---------------------------------------------------------------- printed structure mass
RHO_PETG = 1.27   # g/cm3, vendor typical; printed parts with solid walls assumed
RHO_NYLON = 1.14
RHO_PC = 1.20


def _annulus(od, id_):
    return math.pi / 4 * (od ** 2 - id_ ** 2)


def structure_mass(total_height):
    v = {}  # mm3
    sleeve_len = total_height - 2.5 - 2.0   # between bottom flange and top flange
    v['Sleeve (incl. temperature duct walls)'] = (_annulus(SHELL_OD, SLEEVE_ID) * sleeve_len
                                                  + (2 * DUCT_HALF_W + 2) * 1.0 * sleeve_len
                                                  + 2 * 1.0 * (R_IN - DUCT_INNER_R) * sleeve_len)
    bottom = (math.pi / 4 * SHELL_OD ** 2 * 2.5 - math.pi / 4 * 26 ** 2 * 2.5
              - _annulus(30.4, 26) * 1.5) * 0.85        # 15 % internal lightening pockets
    posts = 4 * _annulus(BOSS_OD, 3.2) * 30.5
    v['Bottom bulkhead + 4 camera-bay posts'] = bottom + posts
    b = PARTS['battery']
    in_x, in_y = b['x'] + 2 * FOAM, b['y'] + 2 * FOAM
    wall_h = b['z'] + 2 * FOAM
    floor = (in_x + 2 * BOX_WALL + 6) * (in_y + 2 * BOX_WALL + 4) * 2.0 * 0.85
    walls = (2 * (in_x + 2 * BOX_WALL) + 2 * in_y) * BOX_WALL * wall_h * 0.5   # 50 % lightening windows
    bosses = 4 * _annulus(BOSS_OD, 3.2) * wall_h
    standoffs = 14 * math.pi / 4 * 5 ** 2 * 2.2
    v['Battery cradle (floor, box, rod bosses, standoffs)'] = floor + walls + bosses + standoffs
    v['Radio antenna carrier'] = 22 * 70 * 1.0 + 300
    top = (math.pi / 4 * SLEEVE_ID ** 2 * 2.0 + _annulus(SHELL_OD, SLEEVE_ID) * 2.0
           - 25.6 ** 2 * 1.4 + 4 * (math.pi / 4 * (7 ** 2 - 3.2 ** 2)) * 6.0 + 300)
    v['Top bulkhead (patch pocket, rod bosses, bridle ribs)'] = top
    printed = {k: round(val / 1000 * RHO_PETG, 1) for k, val in v.items()}

    rod_len = total_height - 0.5
    other = {
        '4 x M3 nylon tie rods + 8 nuts': round(4 * 5.03 * rod_len / 1000 * RHO_NYLON + 8 * 0.08, 1),
        '14 x M2/M2.5 nylon screws and nuts (boards, camera)': round(14 * 0.15, 1),
        'Polycarbonate window, 30 mm x 1.5 mm': round(math.pi / 4 * 30 ** 2 * 1.5 / 1000 * RHO_PC, 1),
        'Foam pads and vent filters': 0.6,
        'Dyneema bridle loop (excl. swivel and canopy)': 0.4,
    }
    allocated_printed = 32.1 + 18.0 + 15.1   # mass_power_budget.md typical: shell + frame + caps
    allocated_other = 8.0 + 1.9               # fasteners; window (foam and tape kept in their own line)
    return printed, other, allocated_printed, allocated_other


# ---------------------------------------------------------------- loads
PETG_FLAT_MPA = 40.0      # assumed design strength, in-plane, printed flat (vendor ~45-50 MPa)
NYLON_M3_N = 250.0        # assumed break load of a wet nylon-66 M3 rod (5.03 mm2 x ~50 MPa)
MASS_ALL_UP = 0.335       # kg, mass_power_budget.md expected value
MASS_BATTERY = 0.100
MASS_CAMERA = 0.054       # camera 34 + lens 12 + adapter 8 g (budget typical)


def _floor_stress(load_n, t=2.0):
    """Battery on the cradle floor: strip 37.5 mm wide, fixed-fixed span 20.5 mm, uniform load."""
    span, width = PARTS['battery']['y'] + 2 * FOAM, PARTS['battery']['x']
    moment = load_n * span / 12
    z = width * t ** 2 / 6
    return moment / z


def loads():
    rows = []
    f = MASS_ALL_UP * LAUNCH_G * G
    rows.append(dict(case='Launch 20 g: whole can on rocket floor', load_n=round(f, 1),
                     member='Bottom bulkhead rim (bearing)', stress_mpa=round(f / _annulus(64, 32), 3), sf=None))
    fb = MASS_BATTERY * LAUNCH_G * G
    s = _floor_stress(fb)
    rows.append(dict(case='Launch 20 g: battery on cradle floor', load_n=round(fb, 1),
                     member='2.0 mm PETG floor, 20.5 mm span', stress_mpa=round(s, 2), sf=round(PETG_FLAT_MPA / s, 1)))
    fc = MASS_CAMERA * LAUNCH_G * G
    rows.append(dict(case='Launch 20 g: camera hanging from floor', load_n=round(fc, 1),
                     member='4 x M2.5 nylon screws in tension', stress_mpa=None,
                     sf=round(4 * 3.39 * 50 / fc, 0)))
    s_b = 3 * PARACHUTE_LOAD_N * 3.5 / (2 * 8 * 2.0 ** 2)  # one bridge takes all: M = FL/4, Z = w t^2/6
    rows.append(dict(case='Rule 9, 50 N on one bridle point', load_n=PARACHUTE_LOAD_N,
                     member='Top-bulkhead bridge 3.5 x 8 x 2 mm', stress_mpa=round(s_b, 1),
                     sf=round(PETG_FLAT_MPA / s_b, 1)))
    rows.append(dict(case='Rule 9, 50 N shared by two rods (worst)', load_n=PARACHUTE_LOAD_N,
                     member='M3 nylon tie rod', stress_mpa=round(25 / 5.03, 1), sf=round(NYLON_M3_N / 25, 0)))
    landing = []
    for stop_mm in (50, 25, 10):
        a_g = 11.0 ** 2 / (2 * stop_mm / 1000) / G
        fl = MASS_BATTERY * a_g * G
        s = _floor_stress(fl)
        landing.append(dict(stop_mm=stop_mm, decel_g=round(a_g), battery_load_n=round(fl),
                            floor_stress_mpa=round(s, 1), floor_sf=round(PETG_FLAT_MPA / s, 2),
                            floor_sf_if_1p5mm=round(PETG_FLAT_MPA / _floor_stress(fl, 1.5), 2)))
    return rows, landing


def main():
    out = {}
    stack, total = height_stack()
    clear, geom = clearances()
    printed, other, alloc_p, alloc_o = structure_mass(total)
    load_rows, landing = loads()
    out.update(height_stack=stack, total_height=round(total, 2), height_margin=round(LIMIT_HEIGHT - total, 2),
               diameter=SHELL_OD, diameter_margin_radial=(LIMIT_DIAMETER - SHELL_OD) / 2,
               clearances=clear, geometry={k: round(v, 2) for k, v in geom.items()},
               printed_mass_g=printed, printed_total_g=round(sum(printed.values()), 1),
               printed_allocated_g=alloc_p, other_mass_g=other, other_total_g=round(sum(other.values()), 1),
               other_allocated_g=alloc_o, loads=load_rows, landing=landing, parts=PARTS)

    print(f'Height stack: total {total:.1f} mm, margin {LIMIT_HEIGHT - total:.1f} mm to 115 mm')
    for r in stack:
        print(f"  {r['z_bottom']:6.1f}-{r['z_top']:6.1f}  {r['thickness']:5.1f}  {r['item']} [{r['tag']}]")
    print(f'Shell OD {SHELL_OD} mm, sleeve ID {SLEEVE_ID} mm')
    print('Clearances (mm):')
    for r in clear:
        print(f"  {r['clearance']:6.2f}  {r['item']}")
    print('Geometry:', out['geometry'])
    print('Printed mass (g):', printed, '=', out['printed_total_g'], 'vs allocated', alloc_p)
    print('Other mech (g):', other, '=', out['other_total_g'], 'vs allocated', alloc_o)
    print('Loads:')
    for r in load_rows:
        print('  ', r)
    print('Landing (11 m/s):')
    for r in landing:
        print('  ', r)

    res = Path(__file__).resolve().parent / 'results' / '2026-11-26-layout'
    res.mkdir(parents=True, exist_ok=True)
    (res / 'layout.json').write_text(json.dumps(out, indent=2), encoding='utf-8')
    return out


if __name__ == '__main__':
    main()
