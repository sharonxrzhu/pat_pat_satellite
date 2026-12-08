"""Pat Pat v2: a 1U CubeSat shape scaled 1.5x (150 mm cube, wheel included), redesigned from the v1 lessons (2026-12-07).

Run:  uv run --with build123d==0.14.0 --with trimesh python cad/v2/sat_v2.py [outdir]
      -> <outdir>/<part>.step, .stl (print orientation) and studio/<part>.stl (assembly coordinates)

Everything here is in Studio's assembly coordinates: x right, y up, z towards the front (the face). The stand, axle,
bearings, GY-271 carrier and its magnet keep v1's heights (base top at y 67), so those parts are reused unchanged.

What changed from v1, and why (see V2_REPORT.md for the full list):
  * 150 mm cube so two 400-point half breadboards sit side by side in the top drawer, with 45-50 mm above them for
    jumper wires; the power drawer has 45 mm of height (v1: about 30).
  * The top (deck + wheel + motor + encoder) lifts off as one module after 4 screws from the top corners. The top drawer
    stays in, and its breadboards are open from above.
  * Frame and skins: the base, the two side frames (corner rails and cross bars) and the lift-off top carry the load. The
    side, front and bottom panels are 2-3.5 mm skins on M2 countersunk self-tapping screws, for looks and to close the
    body; any of them comes off without touching the frame.
  * Every printed part prints flat, with no supports.
  * Drawers have 0.5 mm clearance per side (v1 0.15-0.2, too tight) and lead-in chamfers. Printed rods/pins have
    0.3 mm diametral clearance.
  * Captive nut slots are 6.0 x 3.0 mm (M3 nut 5.5 x 2.4) with a chamfered mouth, all opening towards the inside of
    the body where a finger reaches, and all print without supports (open upward or a 3 mm bridge).
  * No front "ear" sun sensors (their seat slot weakened the v1 front legs). Two BH1750s per wing, flush in a strip at the tip,
    and the rear one on the top drawer, every BH1750 held by M2 screws through its own two 3 mm holes.
  * The buck converter is centred in the power drawer with ~20 mm free at both terminal ends for its wires.
"""
import math
import sys
from pathlib import Path

from build123d import (Align, Axis, Box, Cone, Cylinder, Plane, Polygon, Pos, Rot, Vector, chamfer, export_step, export_stl,
                       extrude, fillet, mirror)

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

# ---------------------------------------------------------------- overall sizes (mm)
E = 75.0                      # outer faces: x, z in [-75, 75]
Y0, Y1 = 61.0, 211.0          # body bottom and top (150)
BASE_TOP = 67.0               # base ring y 61-67, same top as v1, so the bearing stack is unchanged
SIDE_TOP = 180.0              # side walls y 67-180
DECK_TOP = 185.0              # deck y 180-185, its hub 185-189 (motor seat), walls to 211
HUB_TOP = 189.0
COL = 12.5                    # corner rails: 8.5 mm on the 1U datasheet x 1.5
COL_IN = E - COL              # 62.5
COL_C = E - COL / 2           # 68.75, the corner screws' axis
WALL_T = 4.0                  # side walls x 71-75
WALL_IN = E - WALL_T
REC = 1.5                     # front panel, drawer plates and top walls are 1.5 mm back from the rails
EDGE_R = 2.0

M3, M3_HEAD, M3_CSK = 1.7, 3.3, 3.2    # clearance radius, socket head counterbore radius, countersink radius
NUT_W, NUT_T, NUT_MOUTH = 6.0, 3.0, 0.6
M2_PILOT, M2_CLEAR = 0.8, 1.15
FIT_SLIDE = 0.5               # drawers, each side
FIT_PANEL = 0.3               # front panel between the rails
WIN_IN = COL_IN - 4.0         # side frame windows stop 16.5 mm in from each edge
WIN_R = 12.0                  # and have big rounded corners, as on a real 1U side frame
# Frame and skins (Nina, 2026-12-07): the structure is a frame (base, corner rails, cross bars, lift-off top); the side,
# front and bottom panels are skins that screw onto it and carry no load
SKIN_T = 2.0                  # side and bottom skins
FRAME_OUT = E - SKIN_T        # 73: the side frames' whole outer face (rails, bars, braces), under the skin. One plane, so
                              # the frame prints flat on it with nothing bridging
RAIL_LINE = E - 6.0           # a shallow line on each side skin where a 1U rail edge would be (clear of the screw heads)
SKIN_SCREWS = [(100.0, 65.0), (140.0, 65.0), (71.5, 40.0), (172.0, 40.0)]   # (y, |z|): rails x2, bottom and top bar
PANEL_SCREWS = [(100.0, 59.5), (150.0, 59.5)]                               # (y, |x|): front panel into bosses on the front rails
BOT_HOLE_R = 38.0             # bottom skin clears the bearing cartridge and its gussets
BASE_SIDE_SCREWS = ((COL_IN + 10.5 / 2), 30.0)  # (|x|, |z|): M3 x 12 up through the base into each side frame's bottom bar
BASE_SIDE_NUT_Y = 71.0
BOT_SCREWS = [(50.0, 0.0), (-50.0, 0.0), (12.0, 50.0), (-12.0, -50.0)]     # (x, z): on the base's arms, clear of the wire groove

# drawer grooves on the side walls (each drawer floor is 3 mm thick)
FLOOR_T = 3.0
POWER_FLOOR = 70.0            # power drawer floor y 70-73
TOP_FLOOR = 118.0             # top drawer floor y 118-121
RIB_IN = 58.0                 # ribs reach in to |x| 58; the floor edge runs in the groove to |x| 62
FLOOR_HALF = COL_IN - FIT_SLIDE   # 62.0: floors and rear plates pass between the rear rails
DRAWER_FRONT = 40.0           # floors end here; the front bay (z 40-70) carries wires, OLED and switch
DRAWER_REAR = -E + REC        # rear plates' outer face, z -73.5
PLATE_T = 3.5
SPLIT_Y = 117.9               # the two rear plates meet here
TAB_W = 10.0
TAB_OUT = COL_IN + 7.0      # drawer tab's outer end: the countersunk M3 head (6.4 mm) sits wholly on the tab
TAB_SCREW_X = COL_IN + 3.0
TAB_WEDGE = TAB_OUT - FLOOR_HALF   # keep the wedge under the longer tab at 45 deg
POWER_TAB_Y, TOP_TAB_Y = 104.0, 152.0   # power tab's wedge stays above the lower corner screw (bore ends y 90)

# front panel
PANEL_Z0, PANEL_Z1 = E - REC - 3.5, E - REC      # z 70-73.5
PANEL_X = COL_IN - 0.2                            # between the front rails, which stay whole and stand 1.5 mm proud of it
PANEL_TOP = SIDE_TOP - 0.3                        # stops just under the deck

# wheel stack (v1 heights + 34): motor seat 189, flywheel 187-201, AS5600 PCB top 183.2
DY_WHEEL = 34.0
ENC_HOLE = 8.03
ENC_GAP = 1.8
RECESS_R = 18.0
# AS5600 carrier (Nina, 2026-12-07): the top encoder lives on its own printed carrier that two M3 screws hold up under
# the hub, so it comes out and goes back in without touching the board's own screws
ENC_PCB_BOT = HUB_TOP - 4.0 - ENC_GAP - 1.6   # 181.6: board top 183.2 stays 1.8 mm under the recess ceiling, as before
EAR_Y0 = SIDE_TOP - 5.0                       # carrier plate and its two screw ears: 5 mm thick (y 175-180), flat on the bed
MOUNT_Y0 = EAR_Y0
SPIGOT_TOP = SIDE_TOP + 0.8                   # a 0.8 mm spigot up into the recess centres the chip on the axle
MOUNT_SCREW_Z = 24.0                          # the two M3 x 10 at z +/-24, outside the recess, into nuts in the deck
ENC_WIN_X, ENC_WIN_Z = 5.8, 9.6               # window for the two header rows and their dupont plugs

# solar array drive
SERVO_Y = 172.0               # shaft axis: above the breadboards' wires (servo case y 166-178)
SERVO_Z0, SERVO_Z1 = -17.1, 6.3
SERVO_TAB_X = E - 8.54
SERVO_TAB_Z = (8.71, -19.57)
WIRE_HOLE = (SERVO_Y - 12.5, -2.0, 4.0)
DX_WING, DY_WING = 15.0, SERVO_Y - 126.5          # v1 wing moved out to the new wall and up to the new axis

# BH1750 (GY-302) from the Studio model: header at +z 8.1, two 3 mm holes at x +/-4.5, z -6.78; PCB underside 8.8 above
# the pin tips (the part origin)
BH_HOLES = ((-4.5, -6.78), (4.5, -6.78))
BH_PCB = 8.8
BH_W, BH_L = 14.1, 18.8
HEAD_TILT, HEAD_CANT = 20.0, 15.0                 # wing sun sensors: up/down about the hinge, and outward (firmware config.h too)


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def rod(a, b, r):
    a, b = Vector(*a), Vector(*b)
    d = b - a
    return Plane(origin=a, z_dir=d.normalized()) * Cylinder(r, d.length, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cyl_y(x, z, y0, y1, r):
    return rod((x, y0, z), (x, y1, z), r)


def cone(a, b, r0, r1):
    a, b = Vector(*a), Vector(*b)
    d = b - a
    return Plane(origin=a, z_dir=d.normalized()) * Cone(r0, r1, d.length, align=(Align.CENTER, Align.CENTER, Align.MIN))


def csk(p, inward, length):
    """Countersunk M3 from point p on an outer face, going along `inward` for `length`."""
    p, n = Vector(*p), Vector(*inward).normalized()
    return rod(p - n, p + n * length, M3) + cone(p - n * 0.01, p + n * M3_CSK, M3_CSK, 0.01)


def csk2(p, inward, length):
    """Countersunk M2 clearance from point p on an outer face, going along `inward` for `length`."""
    p, n = Vector(*p), Vector(*inward).normalized()
    return rod(p - n, p + n * length, M2_CLEAR) + cone(p - n * 0.01, p + n * 1.9, 1.95, 0.01)


def nut_slot(c, axis, entry, length):
    """M3 captive nut slot centred on c (the screw axis passes through c along `axis`), open towards `entry` for `length`
    (from c to the face it opens on). The far end stops 3 mm past the axis, so a pushed-in nut ends up centred."""
    c, ax, en = Vector(*c), Vector(*axis).normalized(), Vector(*entry).normalized()
    pl = Plane(origin=c, x_dir=en, z_dir=ax)
    s = pl * Pos((length - 3.0) / 2, 0, 0) * Box(length + 3.0, NUT_W, NUT_T)
    mouth = pl * Pos(length, 0, 0) * Rot(0, 0, 45) * Box(NUT_W * 0.75, NUT_W * 0.75, NUT_T)   # chamfered mouth
    return s + (mouth & (pl * Pos(length - 0.01 + NUT_MOUTH / 2, 0, 0) * Box(NUT_MOUTH * 2, NUT_W + 2 * NUT_MOUTH, NUT_T)))


def signs():
    return (-1, 1)


def corners():
    return [(sx, sz) for sx in signs() for sz in signs()]


def outline():
    """The 150 mm cube with every edge rounded r 2, which the outer parts are trimmed to."""
    return fillet(box(-E, E, Y0, Y1, -E, E).edges(), EDGE_R)


def rounded_slot(cx, cy, z0, z1, w, h, r):
    """A rounded rectangle through z (centre cx, cy)."""
    b = box(cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2, z0, z1)
    return fillet(b.edges().filter_by(Axis.Z), min(r, w / 2 - 0.01, h / 2 - 0.01))


def from_v1(shape):
    """v1 CAD (z up, from satellite.py/frame.py) into Studio coordinates."""
    return Rot(-90, 0, 0) * shape


# ---------------------------------------------------------------- base
HUB_R, GUSSET_R, GUSSET_H = 17.0, 36.0, 14.0
BEAR_D, LOW_TOP, UP_BOT = 22.25, 43.0, 53.0      # 608 seats (v1 22.15 printed tight), lower bearing top, upper bearing bottom
CAR_X, CAR_Z, CAR_R, CAR_Y0, CAR_EAR_X, CAR_EAR_Z, CAR_SCREW_X = 11.4, 11.6, 3.8, 60.0, 16.7, 3.0, 14.1
ENC2_X, ENC2_Z, ENC2_PCB = 11.65, 11.85, 64.1
GROOVE = (4.5, 65.4, 11.0, 66.0)                 # GY-271 wires: half width, floor, z start, z end (into the front bay)


def rrect_y(hx, hz, r, y0, y1):
    b = box(-hx, hx, y0, y1, -hz, hz)
    return fillet(b.edges().filter_by(Axis.Y), r)


def base():
    """Bottom ring: a 6 mm plate the side walls stand on, with v1's bearing cartridge underneath (two 608s on the fixed axle,
    the GY-271 carrier well above the upper one) and four windows to save weight. Four M3 x 25 countersunk from below go up
    into the corner rails, and four M3 x 12 into the side frames' bottom bars. Print upside down? No: print it as it sits, the cartridge and gussets hang below the plate, so
    print it FLIPPED (top face on the bed): the cartridge and gussets then stand up, and only the countersinks face up."""
    b = box(-E, E, Y0, BASE_TOP, -E, E)
    for sx, sz in corners():                                          # windows between the arms of the cross and the rim
        b -= Pos(sx * 42.0, 0, sz * 42.0) * fillet(box(-17, 17, Y0 - 1, BASE_TOP + 1, -17, 17).edges().filter_by(Axis.Y), 6.0)
    b += cyl_y(0, 0, 34.0, Y0 + 0.01, HUB_R)
    for t in signs():
        for axis in "xz":
            pts = [(t * (HUB_R - 1), Y0 + 0.01), (t * GUSSET_R, Y0 + 0.01), (t * (HUB_R - 1), Y0 - GUSSET_H)]
            web = Pos(0, 0, -2.0) * extrude(Plane.XY * Polygon(*pts, align=None), 4.0)
            b += web if axis == "x" else Rot(0, -90, 0) * web
    b -= cyl_y(0, 0, 33.0, LOW_TOP, BEAR_D / 2)
    b -= cyl_y(0, 0, LOW_TOP - 0.1, UP_BOT + 0.1, 6.5)
    b -= cyl_y(0, 0, UP_BOT, BASE_TOP + 1, BEAR_D / 2)
    b -= rrect_y(ENC2_X, ENC2_Z, 2.5, ENC2_PCB, BASE_TOP + 1)
    b -= rrect_y(CAR_X + 0.2, CAR_Z + 0.2, CAR_R + 0.2, CAR_Y0, ENC2_PCB + 0.1)
    for t in signs():
        b -= box(t * CAR_X, t * (CAR_EAR_X + 0.2), CAR_Y0, BASE_TOP + 1, -CAR_EAR_Z - 0.2, CAR_EAR_Z + 0.2)
        b -= cyl_y(t * CAR_SCREW_X, 0, CAR_Y0 - 5.0, CAR_Y0 + 0.1, M2_PILOT)
    w, floor, z0, z1 = GROOVE
    b -= box(-w, w, floor, BASE_TOP + 1, z0, z1)
    for sx, sz in corners():
        b -= csk((sx * COL_C, Y0, sz * COL_C), (0, 1, 0), 8.0)
        mx, mz = sx * BASE_SIDE_SCREWS[0], sz * BASE_SIDE_SCREWS[1]            # under the bottom skin, heads 0.7 mm below it
        b -= csk((mx, Y0 + SKIN_T + 0.7, mz), (0, 1, 0), 8.0) + cyl_y(mx, mz, Y0 + SKIN_T - 0.1, Y0 + SKIN_T + 0.71, M3_CSK)
    b -= bottom_skin_shape(0.0)                                           # rebate for the bottom skin
    for x, z in BOT_SCREWS:
        b -= cyl_y(x, z, Y0, BASE_TOP + 1, M2_PILOT)
    # round the cube's edges on the plate only: the bearing cartridge hangs below the cube and must not be trimmed off
    return (b & outline()) + (b & box(-E, E, 0, Y0 + 0.01, -E, E))


def bottom_skin_shape(fit):
    """The bottom skin's outline: the underside between the corner pads, round the bearing cartridge."""
    k = box(-E - 1, E + 1, Y0 - 1, Y0 + SKIN_T, -E - 1, E + 1)
    for sx, sz in corners():
        k -= box(sx * (COL_IN + fit), sx * (E + 2), Y0 - 2, Y0 + SKIN_T + 1, sz * (COL_IN + fit), sz * (E + 2))
    return k - cyl_y(0, 0, Y0 - 2, Y0 + SKIN_T + 1, BOT_HOLE_R - fit)   # fit < 0 (the skin): a bigger hole


def bottom_skin():
    """Bottom skin: 2 mm, in a rebate under the base between its four corner pads, round the bearing cartridge. Four
    M2 x 6 countersunk self-tapping screws up into the base's arms. Cosmetic: the base ring carries the load. Print outer
    face down."""
    k = bottom_skin_shape(-0.3) & box(-E, E, Y0, Y0 + SKIN_T - 0.01, -E, E)
    for x, z in BOT_SCREWS:
        k -= csk2((x, Y0, z), (0, 1, 0), SKIN_T + 1)
    return k & outline()


# ---------------------------------------------------------------- side walls
def groove(floor_y):
    """Lower rib, back filler and upper rib for one drawer floor: the floor (3 mm) runs in a 4 mm groove, 0.5 mm free above,
    below and at its edge. Ribs run from the rear face to the front rail, with a 45-degree lead-in at the rear."""
    lo, hi = floor_y - FIT_SLIDE, floor_y + FLOOR_T + FIT_SLIDE
    z0, z1 = DRAWER_REAR + PLATE_T + 0.3, COL_IN + 0.01          # ribs stop at the rear plates' inner face
    g = box(RIB_IN, FRAME_OUT, max(lo - 3.0, BASE_TOP), lo, z0, z1) + box(RIB_IN, FRAME_OUT, hi, hi + 3.0, z0, z1)
    g += box(COL_IN, FRAME_OUT, lo - 0.01, hi + 0.01, -COL_IN, z1)
    lead = Pos(RIB_IN, (lo + hi) / 2, z0) * Rot(0, 45, 0) * Box(3.0, hi - lo + 6.02, 3.0)
    g -= lead
    g += box(RIB_IN, COL_IN, lo - 0.01, hi + 0.01, DRAWER_FRONT + 0.4, DRAWER_FRONT + 3.0)   # front stop
    return g


def side_right():
    """Right side frame: a 10.5 mm deep frame over the whole side, solid except for two windows with 12 mm rounded
    corners, 16.5 mm in from the front and back edges, between the power drawer's groove, the top drawer's groove and the
    servo bar. The corner rails, front ones whole, stand out of it. It carries the load; the side skin only covers it. Its whole outer face is one plane (x 73), so it prints
    flat on that face with nothing bridging; the nut slots open upward or as a 3 mm bridge, no supports.

    Screws into it: 2 from the base (M3 x 25, nuts at y 84), 2 from the top module (M3 x 20, nuts at y 169), one drawer
    screw per drawer into the right rear rail (M3 x 10), the side skin (8 x M2 x 6) and the front panel (2 x M2 x 8)."""
    w = box(COL_IN, FRAME_OUT, BASE_TOP, SIDE_TOP, -E, -COL_IN) + box(COL_IN, FRAME_OUT, BASE_TOP, SIDE_TOP, COL_IN, E)
    bars = [(BASE_TOP, POWER_FLOOR + FLOOR_T + FIT_SLIDE + 3.0), (TOP_FLOOR - FIT_SLIDE - 3.0, TOP_FLOOR + FLOOR_T + FIT_SLIDE + 3.0),
            (154.0, SIDE_TOP)]
    for y0, y1 in bars:
        w += box(COL_IN, FRAME_OUT, y0, y1, -COL_IN - 0.01, COL_IN + 0.01)
    w += groove(POWER_FLOOR) + groove(TOP_FLOOR)
    # the rest of the side is solid frame round two windows with big rounded corners (no braces, no gussets: the corners
    # are full-depth material)
    w += box(COL_IN, FRAME_OUT, BASE_TOP, SIDE_TOP, -COL_IN - 0.01, COL_IN + 0.01)
    for (ya, yb) in ((bars[0][1], bars[1][0]), (bars[1][1], bars[2][0])):
        win = box(COL_IN - 1, FRAME_OUT + 1, ya, yb, -WIN_IN, WIN_IN)
        w -= fillet(win.edges().filter_by(Axis.X), WIN_R)
    # front panel: a boss on each front rail's inner face at each panel screw
    for y, x in PANEL_SCREWS:
        w += box(x - 3.5, COL_IN + 0.01, y - 5.0, y + 5.0, COL_IN - 2.5, PANEL_Z0 - 0.05)
        w -= rod((x, y, PANEL_Z0 + 0.01), (x, y, PANEL_Z0 - 6.5), M2_PILOT)
    # corner screws: from below and from above. The lower nuts slide in from the rail's inner (z) face, through the
    # gusset; the upper ones, inside the servo bar, from the rail's inner (x) face
    for sz in signs():
        w -= nut_slot((COL_C, 84.0, sz * COL_C), (0, 1, 0), (0, 0, -sz), COL / 2 + 6.5)
        w -= nut_slot((COL_C, 169.0, sz * COL_C), (0, 1, 0), (-1, 0, 0), COL_C - COL_IN)
        w -= cyl_y(COL_C, sz * COL_C, BASE_TOP - 1, 90.0, M3)
        w -= cyl_y(COL_C, sz * COL_C, 163.0, SIDE_TOP + 1, M3)
    # drawer plate tabs: a rebate in the rear rail, the screw along z, nut from the rail's inner (x) face
    for y in (POWER_TAB_Y, TOP_TAB_Y):
        w -= box(COL_IN - 0.01, TAB_OUT + 0.3, y - TAB_W / 2 - TAB_WEDGE - 0.3, y + TAB_W / 2 + 0.3, -E - 1, DRAWER_REAR + PLATE_T + 0.3)
        w -= rod((TAB_SCREW_X, y, -E - 1), (TAB_SCREW_X, y, -COL_IN + 0.5), M3)
        w -= nut_slot((TAB_SCREW_X, y, -66.0), (0, 0, 1), (-1, 0, 0), TAB_SCREW_X - COL_IN)
    # wing servo in the servo bar: case through the bar (its top flush with the skin's outer face), tabs on the bar's
    # inner face, room inside the tabs for the rest of the case
    hw = 6.1 + 0.3
    w -= box(SERVO_TAB_X - 0.01, E + 1, SERVO_Y - hw, SERVO_Y + hw, SERVO_Z0 - 0.3, SERVO_Z1 + 0.3)
    w -= box(COL_IN - 1, SERVO_TAB_X, SERVO_Y - hw, SERVO_Y + hw, SERVO_TAB_Z[1] - 4.0, SERVO_TAB_Z[0] + 4.0)
    for z in SERVO_TAB_Z:
        w -= rod((SERVO_TAB_X - 1, SERVO_Y, z), (FRAME_OUT - 1.0, SERVO_Y, z), M2_PILOT)
    wy, wz, wr = WIRE_HOLE
    w -= rod((COL_IN - 1, wy, wz), (E + 1, wy, wz), wr)
    # base screws along the bottom bar: M3 x 12 from below, nuts slide in from the outer face (the side skin hides them)
    for sz in signs():
        x, z = BASE_SIDE_SCREWS[0], sz * BASE_SIDE_SCREWS[1]
        w -= cyl_y(x, z, BASE_TOP - 1, 76.0, M3)
        w -= nut_slot((x, BASE_SIDE_NUT_Y, z), (0, 1, 0), (1, 0, 0), FRAME_OUT - x + 0.5)
    # top ring screws into the servo bar: M3 x 12, nuts slide in from the bar's inner face
    for sz in signs():
        x, z = RING_SIDE_SCREWS[0], sz * RING_SIDE_SCREWS[1]
        w -= cyl_y(x, z, 168.0, SIDE_TOP + 1, M3)
        w -= nut_slot((x, 174.0, z), (0, 1, 0), (-1, 0, 0), x - COL_IN)
    # skin screws
    for y, z in SKIN_SCREWS:
        for sz in signs():
            w -= rod((FRAME_OUT + 0.01, y, sz * z), (FRAME_OUT - 7.0, y, sz * z), M2_PILOT)
    return w & outline()


def side_skin_right():
    """Right side skin: 2 mm over the whole side, between the base and the deck, on 8 x M2 x 6 countersunk self-tapping
    screws into the frame. A shallow line where a 1U's rails would show, windows for the wing servo's case and its wire.
    Cosmetic: the frame carries the load. Print outer face down."""
    k = box(FRAME_OUT, E, BASE_TOP + 0.2, SIDE_TOP - 0.2, -E, E)
    for sz in signs():
        k -= box(E - 0.5, E + 1, BASE_TOP - 1, SIDE_TOP + 1, sz * RAIL_LINE - 0.5, sz * RAIL_LINE + 0.5)
    hw = 6.1 + 0.3
    k -= box(FRAME_OUT - 1, E + 1, SERVO_Y - hw, SERVO_Y + hw, SERVO_Z0 - 0.3, SERVO_Z1 + 0.3)
    wy, wz, wr = WIRE_HOLE
    k -= rod((FRAME_OUT - 1, wy, wz), (E + 1, wy, wz), wr)
    for y, z in SKIN_SCREWS:
        for sz in signs():
            k -= csk2((E, y, sz * z), (-1, 0, 0), SKIN_T + 1)
    return k & outline()


def side_skin_left():
    return mirror(side_skin_right(), about=Plane.YZ)


def side_left():
    return mirror(side_right(), about=Plane.YZ)


# ---------------------------------------------------------------- top module
SPOKE_W = 14.0                # motor cross: X spokes from the hub out to the top ring's corners
HUB_PLATE_R = 31.0            # solid hub: motor seat, encoder recess, the carrier's ears and nuts
SPOKE_TOP = HUB_TOP           # the cross is 9 mm deep (y 180-189); its spoke ends sit on the ring (y 185)
RING_W = COL                  # top ring: 12.5 mm border on the rails and the side frames' tops, y 180-185
RING_GUSSET = 25.0            # its corner gussets (legs), which also carry the cross's ends
RING_SIDE_SCREWS = (66.0, 30.0)   # (|x|, |z|): 4 more M3 x 12 down into each servo bar, nuts from its inner face
CROSS_SCREW = 58.0            # cross screws at (+/-58, +/-58): M3 x 8 into nuts in the ring's corner gussets
CAP_SCREW = 45.0              # cap screws at (+/-45, +/-45): M3 x 20 into nuts in the cross's spokes
CAP_TOP_R = 50.0              # the cap's top is open over the wheel (radius 47)
CAP_LID_T = 2.5
CAP_HEAD_Y = Y1 - 10.0        # cap screw heads in counterbores, so M3 x 20 reach the nuts in the spokes
FIT_CROSS = 0.3


def ring_shape(grow):
    """The top ring's outline (y 180-185), grown by `grow` all round: border plus corner gussets."""
    r = box(-E - grow, E + grow, SIDE_TOP - grow, DECK_TOP + grow, -E - grow, E + grow)
    inner = box(-COL_IN + grow, COL_IN - grow, SIDE_TOP - 5, DECK_TOP + 5, -COL_IN + grow, COL_IN - grow)
    for sx, sz in corners():                                            # cut the corner gussets back out of the opening
        d = RING_GUSSET * 1.414 + 2 * grow                              # a square turned 45 deg on the corner: legs RING_GUSSET
        inner -= Pos(sx * COL_IN, DECK_TOP, sz * COL_IN) * Rot(0, 45, 0) * Box(d, 20, d)
    return r - inner


def top_ring():
    """Top ring: the frame's permanent top. A 12.5 mm square ring on the four rails and the side frames' tops, with 25 mm
    gussets in its corners, held by 4 M3 x 20 into the rails' top nuts and 4 M3 x 12 into the servo bars. It ties the two
    side frames together for good, so the frame stays square and stiff with the motor cross off; the opening over the top
    drawer is then 125 mm square. Print flat."""
    t = ring_shape(0.0)
    for sx, sz in corners():
        t -= cyl_y(sx * COL_C, sz * COL_C, SIDE_TOP - 1, DECK_TOP + 1, M3)                    # into the rails
        t -= cyl_y(sx * COL_C, sz * COL_C, DECK_TOP - 2.5, DECK_TOP + 1, M3_HEAD)            # heads half sunk
        x, z = sx * CROSS_SCREW, sz * CROSS_SCREW                                             # the cross's screws
        t -= cyl_y(x, z, SIDE_TOP - 1, DECK_TOP + 1, M3)
        t -= nut_slot((x, SIDE_TOP + 2.5, z), (0, 1, 0), (-sx, 0, -sz), 11.0)
        xs, zs = sx * RING_SIDE_SCREWS[0], sz * RING_SIDE_SCREWS[1]                           # into the servo bars
        t -= cyl_y(xs, zs, SIDE_TOP - 1, DECK_TOP + 1, M3)
        t -= cyl_y(xs, zs, DECK_TOP - 2.5, DECK_TOP + 1, M3_HEAD)
    t -= box(-PANEL_X - FIT_PANEL, PANEL_X + FIT_PANEL, SIDE_TOP - 1, SIDE_TOP + 0.01, PANEL_Z0 - FIT_PANEL, PANEL_Z1 + FIT_PANEL)
    return t & outline()


def top_module():
    """Motor cross: the part that lifts off. A solid hub with the motor seat and the AS5600 carrier's recess, and X spokes
    out to the top ring's corner gussets, where 4 M3 x 8 hold it (reach them through the holes in the cap's top). Take
    those out and the cross lifts off with the cap, wheel, motor and encoder (give their leads 250 mm of slack or unplug
    them); the ring stays, so the frame stays square, and the top drawer is open from above. Print it upside down (top on
    the bed): the hub's recess and counterbores open upward and the nut slots are 6 mm bridges. No supports."""
    t = cyl_y(0, 0, SIDE_TOP, SPOKE_TOP, HUB_PLATE_R)
    lim = box(-COL_IN - 4, COL_IN + 4, SIDE_TOP, SPOKE_TOP, -COL_IN - 4, COL_IN + 4)
    for a in (45, -45):
        t += (Pos(0, DECK_TOP, 0) * Rot(0, a, 0) * Box(SPOKE_W, 50, 400)) & lim
    t -= ring_shape(FIT_CROSS)                                         # the spoke ends step up onto the ring's gussets
    for sx, sz in corners():
        t = t & box(-E, E, SIDE_TOP, SPOKE_TOP, -E, E)
        t -= cyl_y(sx * CROSS_SCREW, sz * CROSS_SCREW, SIDE_TOP - 1, SPOKE_TOP + 1, M3)
        x, z = sx * CAP_SCREW, sz * CAP_SCREW                          # cap screws: nuts slide in from beside the spoke
        t -= cyl_y(x, z, SIDE_TOP - 1, SPOKE_TOP + 1, M3)
        t -= nut_slot((x, SIDE_TOP + 3.0, z), (0, 1, 0), (sx, 0, -sz), SPOKE_W / 2 + 0.5)
    t -= cyl_y(0, 0, SIDE_TOP - 1, HUB_TOP - 4.0, RECESS_R)
    t -= cyl_y(0, 0, SIDE_TOP - 1, HUB_TOP + 1, 3.6)                       # the encoder sees the magnet through this
    for x, z in ((6, 0), (-6, 0), (0, 6), (0, -6)):                          # motor M2 x 5, heads up in counterbores
        t -= cyl_y(x, z, SIDE_TOP - 1, HUB_TOP + 1, M2_CLEAR)
        t -= cyl_y(x, z, SIDE_TOP - 1, HUB_TOP - 2.3, 2.05)
    for sx, sz in corners():                                                # clear the AS5600's screw heads
        t -= cyl_y(sx * ENC_HOLE, sz * ENC_HOLE, HUB_TOP - 4.1, HUB_TOP - 2.0, 2.6)
    for s in signs():                                                       # encoder carrier: M3 nuts slide in from the recess
        t -= cyl_y(0, s * MOUNT_SCREW_Z, SIDE_TOP - 1, DECK_TOP + 0.01, M3)
        t -= nut_slot((0, SIDE_TOP + 2.5, s * MOUNT_SCREW_Z), (0, 1, 0), (0, 0, -s), MOUNT_SCREW_Z - RECESS_R + 0.01)
    t -= box(-27.0, -19.5, SIDE_TOP - 1, HUB_TOP + 1, -3.5, 3.5)             # motor leads down into the top drawer
    return t


def top_cap():
    """Cap over the wheel, like v1's: corner posts that carry on the rails' line, walls 1.5 mm in from them with vent slots
    so you can see the wheel spin, and a top that is open over the wheel. Four M3 x 20 socket screws, in counterbores in its
    top, go down through bosses into nuts in the cross's spokes. Four more holes in its top reach the cross's own screws,
    so the cross comes off with the cap still on. Print top down, no supports."""
    y0 = DECK_TOP + 0.2
    c = box(-E, E, Y1 - CAP_LID_T, Y1, -E, E) - cyl_y(0, 0, Y1 - CAP_LID_T - 1, Y1 + 1, CAP_TOP_R)
    for sx, sz in corners():
        c += box(sx * COL_IN, sx * E, y0, Y1, sz * COL_IN, sz * E)
    for s in signs():
        c += box(s * (E - REC - WALL_T), s * (E - REC), y0, Y1, -COL_IN - 0.01, COL_IN + 0.01)
        c += box(-COL_IN - 0.01, COL_IN + 0.01, y0, Y1, s * (E - REC - WALL_T), s * (E - REC))
    for k in range(-5, 6):                                          # vents: 5 mm vertical slots, as before
        u = k * 10.0
        for s in signs():
            c -= box(s * (E - REC - WALL_T - 1), s * (E - REC + 1), 192.0, 205.0, u - 2.5, u + 2.5)
            c -= box(u - 2.5, u + 2.5, 192.0, 205.0, s * (E - REC - WALL_T - 1), s * (E - REC + 1))
    for sx, sz in corners():
        x, z = sx * CAP_SCREW, sz * CAP_SCREW
        c += cyl_y(x, z, SPOKE_TOP + 0.2, Y1, 5.0)                    # boss on the spoke
        c -= cyl_y(x, z, SPOKE_TOP, Y1 + 1, M3)
        c -= cyl_y(x, z, CAP_HEAD_Y, Y1 + 1, M3_HEAD)
        c -= cyl_y(sx * CROSS_SCREW, sz * CROSS_SCREW, Y1 - CAP_LID_T - 1, Y1 + 1, 3.5)   # screwdriver to the cross's screws
    for a in (45, -45):                                             # the corner posts straddle the spoke ends
        c -= (Pos(0, DECK_TOP, 0) * Rot(0, a, 0) * Box(SPOKE_W + 0.6, 2 * (SPOKE_TOP + 0.2 - DECK_TOP), 400))
    return c & outline()


def enc_mount():
    """Carrier for the top AS5600. The board screws down onto its four posts once, on the bench (4 x M2 x 6 self-tapping);
    after that the carrier is what comes and goes: two M3 x 10 socket screws up through its ears into nuts that slide into
    the deck from the recess. The spigot centres the chip under the magnet and the posts hold the board top 1.8 mm under
    the recess ceiling, as before. The header rows and plugs hang down through the window. Its round plate stops short
    of the motor-lead slot. Print plate down, no supports."""
    m = cyl_y(0, 0, MOUNT_Y0, SIDE_TOP, 19.0)
    m += fillet(box(-5.0, 5.0, EAR_Y0, SIDE_TOP, -MOUNT_SCREW_Z - 5.0, MOUNT_SCREW_Z + 5.0).edges().filter_by(Axis.Y), 4.9)
    m += cyl_y(0, 0, SIDE_TOP - 0.01, SPIGOT_TOP, RECESS_R - 0.3)
    for sx, sz in corners():
        m += cyl_y(sx * ENC_HOLE, sz * ENC_HOLE, SPIGOT_TOP - 0.01, ENC_PCB_BOT, 2.2)
        m -= cyl_y(sx * ENC_HOLE, sz * ENC_HOLE, MOUNT_Y0 + 0.4, ENC_PCB_BOT + 1, M2_PILOT)
    m -= fillet(box(-ENC_WIN_X, ENC_WIN_X, EAR_Y0 - 1, SPIGOT_TOP + 1, -ENC_WIN_Z, ENC_WIN_Z).edges().filter_by(Axis.Y), 1.5)
    for s in signs():
        m -= cyl_y(0, s * MOUNT_SCREW_Z, EAR_Y0 - 1, SIDE_TOP + 1, M3)
    return m


# ---------------------------------------------------------------- front panel
OLED_W, OLED_H = 27.5, 27.75
GLASS_W, GLASS_H, GLASS_T, GLASS_TOP, LIT_H = 27.0, 19.21, 1.4, 3.37, 15.1
DISP_Y = 144.0               # lowered 6 mm for the portrait eyes: the mask stays clear of the switch nut
SWITCH_Y = 170.0
TOUCH_Y = 108.0
MASK_W, MASK_H, MASK_T = 63.0, 37.0, 0.8
RIM_T, RIM_D, RIM_ROOT = 2.4, 4.5, 1.5   # eye rims: wall, depth behind the panel, a stepped root where they meet it
EYE_X = 18.0                  # two OLEDs, one eye each: left at 0x3C, right at 0x3D (address resistor moved), both on I2C0
# Both OLEDs stand portrait (Nina, 2026-12-07): each turned a quarter turn so its header points in, toward the other eye.
# Module frame: `a` runs from the lit centre toward the header, `c` across it (up the face).
OLED_A_TOP = LIT_H / 2 + GLASS_TOP   # header edge of the module from the lit centre: 10.92
OLED_A_BOT = OLED_A_TOP - OLED_H     # far edge: -16.83


def eye_box(ex, a0, a1, c0, c1, z0, z1):
    """A box in an eye's module frame: `a` toward its header (toward x = 0), `c` up the face."""
    s = 1 if ex > 0 else -1
    x0, x1 = sorted((ex - s * a0, ex - s * a1))
    return box(x0, x1, DISP_Y + c0, DISP_Y + c1, z0, z1)


def front_panel():
    """Front face, a skin like the sides: it sits between the two front rails, 1.5 mm behind their faces, under the deck,
    on 4 x M2 x 8 countersunk self-tapping screws into bosses on the rails. Two OLEDs, one per eye, stood
    portrait (headers in), each drops into its own rim on the back (glass in a pocket, lit area through a window, a dot of hot glue on the rim); the
    toggle switch on top is the pet's antenna (its nut clamps the panel); Xinrong's TTP223 touch pad sits in a pocket 1.2 mm
    under the tummy ring. Print face down (the eye-mask pocket is a 37 mm bridge, fine on the P1P)."""
    p = box(-PANEL_X, PANEL_X, BASE_TOP + 0.2, PANEL_TOP, PANEL_Z0, PANEL_Z1)
    at, ab, hw = OLED_A_TOP, OLED_A_BOT, OLED_W / 2
    for ex in (-EYE_X, EYE_X):
        t, d = RIM_T, RIM_D
        rim = eye_box(ex, ab - t, at + t, -hw - t, hw + t, PANEL_Z0 - d, PANEL_Z0 + 0.01)
        rim += eye_box(ex, ab - t - RIM_ROOT, at + t + RIM_ROOT, -hw - t - RIM_ROOT, hw + t + RIM_ROOT, PANEL_Z0 - RIM_ROOT, PANEL_Z0 + 0.01)
        p += rim - eye_box(ex, ab - 0.2, at + 0.2, -hw - 0.2, hw + 0.2, PANEL_Z0 - d - 1, PANEL_Z0 + 0.02)
    for ex in (-EYE_X, EYE_X):
        p -= eye_box(ex, LIT_H / 2 - GLASS_H - 0.2, LIT_H / 2 + 0.2, -GLASS_W / 2 - 0.2, GLASS_W / 2 + 0.2,
                     PANEL_Z0 - 0.01, PANEL_Z0 + GLASS_T + 0.2)                                       # glass pocket
        p -= rounded_slot(ex, DISP_Y, PANEL_Z0, PANEL_Z1 + 1, LIT_H, GLASS_W, 0.6)                    # tall lit window
    p -= rounded_slot(0, DISP_Y, PANEL_Z1 - MASK_T, PANEL_Z1 + 1, MASK_W + 0.3, MASK_H + 0.3, 4.0)
    p -= rod((0, SWITCH_Y, PANEL_Z0 - 1), (0, SWITCH_Y, PANEL_Z1 + 1), 3.15)
    p -= box(-8.5, 8.5, TOUCH_Y - 6.5, TOUCH_Y + 6.5, PANEL_Z0 - 1, PANEL_Z1 - 1.2)
    ring = rod((0, TOUCH_Y, PANEL_Z1 - 0.4), (0, TOUCH_Y, PANEL_Z1 + 1), 6.0) - rod((0, TOUCH_Y, PANEL_Z1 - 1), (0, TOUCH_Y, PANEL_Z1 + 2), 5.2)
    p -= ring
    for y, x in PANEL_SCREWS:
        for sx in signs():
            p -= csk2((sx * x, y, PANEL_Z1), (0, 0, -1), PANEL_Z1 - PANEL_Z0 + 1)
    return p & outline()


def eye_mask():
    """Matte black inlay round both eyes, glued into its pocket. Print in black, 0.12 mm layers, ironed."""
    m = rounded_slot(0, DISP_Y, PANEL_Z1 - MASK_T, PANEL_Z1, MASK_W, MASK_H, 3.9)
    for ex in (-EYE_X, EYE_X):
        m -= rounded_slot(ex, DISP_Y, PANEL_Z1 - MASK_T - 1, PANEL_Z1 + 1, LIT_H, GLASS_W, 0.6)
    return m


# ---------------------------------------------------------------- drawers
def drawer(floor_y, plate_y0, plate_y1, tab_y):
    """A floor that runs in the side walls' grooves and a rear plate that is the drawer's part of the rear face, 1.5 mm in
    from the rails. Tabs on its sides lie in rebates in the rear rails, one M3 x 10 countersunk each into a captive nut.
    A finger grip is cut in the plate. Print floor down: the plate stands up, no supports."""
    d = box(-FLOOR_HALF, FLOOR_HALF, floor_y, floor_y + FLOOR_T, DRAWER_REAR + PLATE_T - 0.01, DRAWER_FRONT)
    for s in signs():                                                       # chamfer the front corners of the floor: lead-in
        d -= Pos(s * FLOOR_HALF, floor_y + FLOOR_T / 2, DRAWER_FRONT) * Rot(0, 45, 0) * Box(4.0, FLOOR_T + 1, 4.0)
    d += box(-FLOOR_HALF, FLOOR_HALF, plate_y0, plate_y1, DRAWER_REAR, DRAWER_REAR + PLATE_T)
    for s in signs():
        d += box(s * FLOOR_HALF - s * 0.01, s * TAB_OUT, tab_y - TAB_W / 2, tab_y + TAB_W / 2, DRAWER_REAR, DRAWER_REAR + PLATE_T)
        y0 = tab_y - TAB_W / 2                                              # 45 deg wedge under the tab: prints without support
        pts = [(s * (FLOOR_HALF - 0.01), y0 + 0.01), (s * TAB_OUT, y0 + 0.01), (s * (FLOOR_HALF - 0.01), y0 - TAB_WEDGE)]
        d += Pos(0, 0, DRAWER_REAR) * extrude(Plane.XY * Polygon(*pts, align=None), PLATE_T, dir=(0, 0, 1))
        d -= csk((s * TAB_SCREW_X, tab_y, DRAWER_REAR), (0, 0, 1), PLATE_T + 1)
    gy = plate_y0 + 0.5 * (plate_y1 - plate_y0) if plate_y1 - plate_y0 < 55 else plate_y0 + 22.0
    d -= rounded_slot(0, gy, DRAWER_REAR - 1, DRAWER_REAR + 1.8, 40.0, 9.0, 4.4)   # finger grip, 1.8 deep
    for s in signs():                                                       # gussets: plate to floor
        g = 7.0                                                             # short enough to clear the pack's rear stop
        d += box(s * 30.0 - 1.2, s * 30.0 + 1.2, floor_y + FLOOR_T - 0.01, floor_y + FLOOR_T + g, DRAWER_REAR + PLATE_T - 0.01, DRAWER_REAR + PLATE_T + g) \
            - Pos(s * 30.0, floor_y + FLOOR_T + g, DRAWER_REAR + PLATE_T + g) * Rot(45, 0, 0) * Box(4, g * 1.415, g * 1.415)
    return d


# power drawer contents (assembly positions)
PACK = (35.0, 20.3, 85.0)
PACK_X = (-56.5, -21.3)
PACK_Z = (-62.0, 23.0)                 # cell body; leads run forward to z 35
BUCK = (44.0, 30.7, 70.0)
BUCK_C = (3.5, -15.0)                  # centred, 20 mm free at each terminal end (IN front, OUT rear)
FUSE_C, XT_C = (42.0, -24.0), (42.0, 22.0)


def tray_power():
    """Power drawer. The 3S LiPo lies in the left lane between two low walls (hook-and-loop on the floor); the buck converter
    is centred in a 1.5 mm locating rim that only holds its corners, so both terminal blocks have ~20 mm free for their
    wires; the fuse holder and XT60 sit in the right lane in zip-tie loops. 43 mm free above the floor."""
    f = POWER_FLOOR + FLOOR_T
    d = drawer(POWER_FLOOR, BASE_TOP + 0.3, SPLIT_Y - 0.2, POWER_TAB_Y)
    # thicken the floor down to the rear plate's bottom between the ribs: one flat bed face (no supports under the floor)
    # and a stiffer floor under the pack; it rides 0.3 mm over the flat base ring
    d += box(-RIB_IN + 0.5, RIB_IN - 0.5, BASE_TOP + 0.3, POWER_FLOOR + 0.01, DRAWER_REAR + 0.01, DRAWER_FRONT - 1.0)
    d += box(PACK_X[0] - 1.4, PACK_X[0] - 0.2, f - 0.01, f + 6.0, PACK_Z[0] + 5, PACK_Z[1] - 5)       # outer wall
    d += box(PACK_X[1] + 0.2, PACK_X[1] + 1.4, f - 0.01, f + 6.0, -35.0, 5.0)                         # inner wall, clear of the buck's corner seats
    d += box(PACK_X[0] - 1.4, PACK_X[1] + 1.4, f - 0.01, f + 4.0, PACK_Z[0] - 1.4, PACK_Z[0] - 0.2)     # rear stop
    bx, bz = BUCK_C
    hx, hz = BUCK[0] / 2 + 0.4, BUCK[2] / 2 + 0.4
    for sx, sz in corners():
        c = box(bx + sx * hx, bx + sx * (hx + 1.4), f - 0.01, f + 3.0, bz + sz * (hz - 8), bz + sz * (hz + 1.4))
        c += box(bx + sx * (hx - 8), bx + sx * (hx + 1.4), f - 0.01, f + 3.0, bz + sz * hz, bz + sz * (hz + 1.4))
        d += c
    for x, z in (FUSE_C, XT_C):                                             # zip-tie slots either side of each
        for s in signs():
            d -= box(x + s * 13.0 - 1.5, x + s * 13.0 + 1.5, BASE_TOP - 1, f + 1, z - 2.5, z + 2.5)
    return d


BB_Z = (-69.0, 14.0)                   # the two half breadboards, side by side, against the rear plate
BB_X = (-54.9, 55.6)
MODULE_POSTS = {"foc": [(40.0 + dx, 27.0 + dz) for dx in (-11.3, 11.3) for dz in (-8.8, 8.8)],     # SimpleFOC Mini, board 2 side
                "imu": [(-34.7, 27.0 + dz) for dz in (-7.55, 7.55)]}                             # MPU-6050 (holes ASSUMED on the edge away from its header), board 1 side
REAR_SENSOR_Y = 163.0


def tray_electronics():
    """Top drawer: two 400-point half breadboards side by side (stick them down with their own tape inside a 1.5 mm rim),
    board 1 (Pico and its signal parts) on the left, board 2 (power and noisy parts) on the right, and along the front the
    SimpleFOC Mini (board 2 side) and MPU-6050 (board 1 side) on 4 mm posts with M2 x 6 self-tappers through their own holes.
    The rear sun sensor looks out through a window in the rear plate, on two bosses through its own holes. 45-59 mm free
    above the boards. The drawer can stay in for good: lift the top off to reach the boards."""
    f = TOP_FLOOR + FLOOR_T
    d = drawer(TOP_FLOOR, SPLIT_Y + 0.2, SIDE_TOP - 0.3, TOP_TAB_Y)
    x0, x1 = BB_X
    z0, z1 = BB_Z
    rim = box(x0 - 1.6, x1 + 1.6, f - 0.01, f + 1.5, z0 - 0.4, z1 + 1.6) - box(x0 - 0.4, x1 + 0.4, f - 1, f + 2, z0 - 1, z1 + 0.4)
    d += rim
    for k, posts in MODULE_POSTS.items():
        for x, z in posts:
            d += cyl_y(x, z, f - 0.01, f + 4.0, 2.4)
            d -= cyl_y(x, z, f - 2.0, f + 4.1, M2_PILOT)
    # rear sun sensor, chip out through a window: two bosses at its holes, board face 1.6 mm off the plate
    d -= rounded_slot(0, REAR_SENSOR_Y, DRAWER_REAR - 1, DRAWER_REAR + PLATE_T + 1, 9.0, 8.0, 2.0)
    for hx, hz in BH_HOLES:                                                 # board long axis vertical, header down
        y = REAR_SENSOR_Y - hz - 1.3                                         # sensor chip about 1.3 mm off the board centre
        d += rod((hx, y, DRAWER_REAR + PLATE_T - 0.01), (hx, y, DRAWER_REAR + PLATE_T + 1.6), 2.6)
        d -= rod((hx, y, DRAWER_REAR + 1.0), (hx, y, DRAWER_REAR + PLATE_T + 1.7), M2_PILOT)
    for x in (-20.0, 20.0):                                                 # zip-tie anchors for the off-board leads
        d -= box(x - 1.5, x + 1.5, TOP_FLOOR - 1, f + 1, 31.0, 36.0)
        d -= box(x + 5.5, x + 8.5, TOP_FLOOR - 1, f + 1, 31.0, 36.0)
    return d


# ---------------------------------------------------------------- wings and sensor strips
TIP0 = 155.7                         # outer edge of the cell grid (v1's wing tip, moved out by DX_WING)
STRIP_W = 22.0                       # sensor strip at the wing tip: x TIP0 .. TIP0 + 22
TIP1 = TIP0 + STRIP_W
TIP_Z0, TIP_Z1 = 1.6, 5.1            # the wing's frame: back and face (the face is flush across cells and strip)
STRIP_BACK = -9.5                    # the strip is thicker behind, where nobody looks
SENSOR_X = TIP0 + 11.5               # both sensors on one line, 0.5 mm outboard so the canted pockets leave 2.4 mm walls both sides
SENSOR_Y = 13.5                      # at the axis +/- 13.5
SKIN = 6.3                           # board-plane depth under the face at each window's centre (keeps >= 1 mm skin at every corner)
CHIP_GAP = 1.3                       # PCB top under its seat plane: room for the chip, the seat touches the board at two bosses
ROOT_END = 82.9                      # end of v1's root block (horn pocket), where the cell grid starts
CELL_L, CELL_W, CELL_FIT = 50.0, 33.0, 0.4                  # AM-5412 (Nina measured 50 x 33) and slack in its pocket
LIP, BORDER, POCKET_GAP, FACE_T, WINDOW_R = 1.5, 4.0, 2.0, 1.2, 2.0
CELL_X = (ROOT_END, ROOT_END + CELL_W + CELL_FIT + POCKET_GAP)  # inner edge of each column's pockets, root side first
CELL_Y = (POCKET_GAP / 2, POCKET_GAP / 2 + CELL_L + CELL_FIT)   # each row's pocket, above the axis (the lower row mirrors it)
WING_H = CELL_Y[1] + BORDER          # half the wing's height: 55.4


def cell_centres():
    """Centres of the four cells (right wing, assembly coordinates), inner-upper first."""
    cy = (CELL_Y[0] + CELL_Y[1]) / 2
    return [(x0 + (CELL_W + CELL_FIT) / 2, SERVO_Y + t * cy) for x0 in CELL_X for t in (1, -1)]


def sensor_frame(upper):
    """One sensor in the right wing's strip: origin on the seat plane over the board's centre, z = the sensor's normal (tilted
    HEAD_TILT up or down about the hinge axis and HEAD_CANT outward, away from the body, so the two wings compare like a
    two-head cosine sun sensor whatever the servos' angles), y = along the board towards the header end, which points at the strip's middle
    so both leads meet there."""
    a, b = math.radians(HEAD_CANT), math.radians(HEAD_TILT)
    sy = 1 if upper else -1
    n = Vector(math.sin(a), sy * math.cos(a) * math.sin(b), math.cos(a) * math.cos(b))
    c = Vector(SENSOR_X, SERVO_Y + sy * SENSOR_Y, TIP_Z1 - SKIN)
    toward_mid = Vector(0, -sy, 0)
    ydir = (toward_mid - n * toward_mid.dot(n)).normalized()
    xdir = ydir.cross(n).normalized()
    return Plane(origin=c, x_dir=xdir, z_dir=n), n


SENSORS = [True, False]              # upper, lower


def wing():
    """A 2 x 2 solar array like a small satellite's deployable panel: four AM-5412 cells (wired 2S2P), each in its own pocket,
    dropping in from the back face first against a 1.5 mm lip round its window, held by a few dots of glue. v1's root
    (horn pocket glued and screwed to the servo horn) is kept; the grid reaches as far out as v1's two cells did, so the
    wing only grew in height (111 mm, the hinge in the middle). The tip ends in a sensor strip: two BH1750s behind flush
    round apertures, tilted +/-20 deg about the hinge and 15 deg outward, so the face stays one flat plane and nothing sticks out. Each
    board drops into its angled pocket from the back (header removed, leads soldered on), chip to its aperture, held by
    two M2 x 5 self-tappers through its own 3 mm holes into bosses on the seat. Leads meet in a channel down the strip's
    middle and run along the wing's open back to the hole under the servo. Prints face down: every pocket opens upward."""
    import frame as F                                                       # noqa: v1 shapes
    v1 = Pos(DX_WING, DY_WING, 0) * from_v1(F.wing())
    w = v1 & box(0, ROOT_END + 0.01, SERVO_Y - 40, SERVO_Y + 40, -10, 10)   # v1's root: horn pocket and screw holes
    plate = box(ROOT_END - 0.5, TIP1, SERVO_Y - WING_H, SERVO_Y + WING_H, TIP_Z0, TIP_Z1)
    plate = fillet(plate.edges().filter_by(Axis.Z), 4.0)
    plate = fillet(plate.edges().group_by(Axis.Z)[-1], 1.0)                 # soften the face's edge
    w += plate
    back = box(TIP0 - 1.0, TIP1, SERVO_Y - 29.0, SERVO_Y + 29.0, STRIP_BACK, TIP_Z0 + 0.01)
    w += fillet(back.edges().filter_by(Axis.Z), 2.0)
    for x0 in CELL_X:
        x1 = x0 + CELL_W + CELL_FIT
        for t in (1, -1):
            lo, hi = sorted((SERVO_Y + t * CELL_Y[0], SERVO_Y + t * CELL_Y[1]))
            w -= box(x0, x1, lo, hi, TIP_Z0 - 1, TIP_Z1 - FACE_T)                                   # pocket, open at the back
            w -= rounded_slot((x0 + x1) / 2, (lo + hi) / 2, TIP_Z1 - FACE_T - 0.01, TIP_Z1 + 1,
                              x1 - x0 - 2 * LIP, hi - lo - 2 * LIP, WINDOW_R)                        # face window
    for upper in SENSORS:
        pl, n = sensor_frame(upper)
        pocket = pl * Box(BH_W + 0.8, BH_L + 0.8, 30, align=(Align.CENTER, Align.CENTER, Align.MAX))
        for hx, hz in BH_HOLES:                                             # two bosses the board's holes land on
            pocket -= pl * Pos(hx, hz, -CHIP_GAP) * Cylinder(2.4, CHIP_GAP + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))
        w -= pocket
        for hx, hz in BH_HOLES:
            w -= pl * Pos(hx, hz, -CHIP_GAP - 0.5) * Cylinder(M2_PILOT, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        w -= pl * Pos(0, 0, -0.01) * Cone(2.4, 2.4 + SKIN * 0.9, SKIN + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))   # aperture, widening outward
    w -= box(TIP0 + 2.0, TIP1 - 2.0, SERVO_Y - 3.5, SERVO_Y + 3.5, STRIP_BACK - 1, TIP_Z1 - 2.5)    # lead channel along the middle
    w -= box(TIP0 - 2.0, TIP0 + 6.0, SERVO_Y - 3.5, SERVO_Y + 3.5, STRIP_BACK - 1, TIP_Z0 - 0.5)   # and out to the wing's back
    return w


# ---------------------------------------------------------------- stand and axle
def axle():
    """v1's printed axle with the GY-271 magnet bore, 0.3 mm thinner (7.7 mm) for an easy slide fit in the 608s and stand."""
    import frame as F
    r, flat = 3.85, 0.5
    a = cyl_y(0, 0, 6.0, 59.0, r)
    a = chamfer(a.edges(), 0.5)
    for t in signs():
        a -= box(t * (r - flat), t * (r + 1), 5, 60, -r - 1, r + 1)
    return a - cyl_y(0, 0, F.GY_MAG_Y0, 60.0, F.GY_BORE_R)


def stand():
    """v1's stand with a wider foot for the heavier v2 body and an 8.4 mm socket (v1's 8.1 printed tight)."""
    s = cyl_y(0, 0, 0, 6, 62) + cyl_y(0, 0, 6, 30, 10) + cyl_y(0, 0, 30, 36, 6)
    return s - cyl_y(0, 0, 6, 37, 4.2)


# ---------------------------------------------------------------- export
# name: (maker, rotation to the print orientation as (rx, ry, rz) degrees)
# each part with the direction (assembly coordinates: x right, y up, z front) that faces the bed when printed
PARTS = dict(
    base=(base, (0, 1, 0)),                     # top face down: the bearing seat and nut slots open upward
    side_right=(side_right, (1, 0, 0)),         # outer face down: rails and bars flat, grooves up
    side_left=(side_left, (-1, 0, 0)),
    side_skin_right=(side_skin_right, (1, 0, 0)),   # outer face down
    side_skin_left=(side_skin_left, (-1, 0, 0)),
    bottom_skin=(bottom_skin, (0, -1, 0)),
    top_ring=(top_ring, (0, -1, 0)),            # flat
    top=(top_module, (0, 1, 0)),                # the motor cross, upside down: its top on the bed
    top_cap=(top_cap, (0, 1, 0)),               # top down, posts and walls up
    front_panel=(front_panel, (0, 0, 1)),       # face down: the eye, switch and touch features open upward
    eye_mask=(eye_mask, (0, 0, 1)),
    tray_power=(tray_power, (0, -1, 0)),        # floor down
    tray_electronics=(tray_electronics, (0, -1, 0)),
    wing=(wing, (0, 0, 1)),                     # face down: cell and sensor pockets open upward
    enc_mount=(enc_mount, (0, -1, 0)),          # plate down: spigot and posts up
    axle=(axle, (-1, 0, 0)),                    # lying on one of its flats
    stand=(stand, (0, -1, 0)),                  # foot down
)


def on_bed(s, down):
    """Turn a part so `down` faces the bed, then centre it on the bed with its lowest point at z 0."""
    d = Vector(*down)
    u = Vector(1, 0, 0) if abs(d.X) < 0.9 else Vector(0, 0, 1)
    pl = Plane(origin=(0, 0, 0), x_dir=u, z_dir=-d)
    p = pl.location.inverse() * s
    pb = p.bounding_box()
    return Pos(-pb.center().X, -pb.center().Y, -pb.min.Z) * p


def build(out, only=None):
    out = Path(out); (out / "studio").mkdir(parents=True, exist_ok=True)
    shapes = {}
    for name, (make, rot) in PARTS.items():
        if only and name not in only:
            continue
        s = make()
        bb = s.bounding_box()
        print(f"{name:17} {s.volume / 1000:7.1f} cm3 solids={len(s.solids())} valid={s.is_valid} "
              f"x {bb.min.X:.1f}..{bb.max.X:.1f} y {bb.min.Y:.1f}..{bb.max.Y:.1f} z {bb.min.Z:.1f}..{bb.max.Z:.1f}", flush=True)
        export_stl(s, str(out / "studio" / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.15)
        p = on_bed(s, rot)
        export_step(p, str(out / f"{name}.step"))
        export_stl(p, str(out / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.15)
        shapes[name] = s
    return shapes


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else str(HERE / "build")
    build(out, set(sys.argv[2:]) or None)
