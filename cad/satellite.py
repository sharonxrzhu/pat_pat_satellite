"""Sun-pointing reaction-wheel satellite: the EnduroSat 1U structure's shapes (top element, bottom element, four L-section legs
with flared ends, tabs and corner blocks), scaled 1.14 in plan so the drawers pass the rear opening, with two trays inside.
The legs set the height, as they do on the real one. The motor bolts to the top element and the wheel stays outside the structure.

Run: python satellite.py [outdir]  -> one STEP and STL per printed part.
Unless a note says otherwise each part is modelled in one shared frame, in mm: origin on the spin axis at the table, y up
(CAD z), front (sun) face +z (CAD -y). Trays pull out of the rear (-z).
"""
import math
import sys
from pathlib import Path
from build123d import Box, Cone, Cylinder, Kind, Part, Plane, Polygon, Pos, RectangleRounded, RegularPolygon, Rot, export_step, export_stl, extrude, mirror, offset

SCALE = 1.14                                                   # the datasheet's 74.2 mm opening becomes 84.6, wider than a tray
EDGE = 50.0 * SCALE                                            # outer faces, 114 mm square
LEG_T, TAB_T = 2.0, 2.0                                        # thicker than the 1.6 mm aluminium, for printing
PLATE_EDGE = EDGE - LEG_T                                      # the plates and tabs sit inside the legs
BLOCK = 8.5 * SCALE                                            # the corner blocks
BLOCK_H = 7.5 * SCALE
LEG_NARROW, LEG_WIDE = 12.9 * SCALE, 24.6 * SCALE              # leg flange at mid-height, and at the flared ends
HOLE_A, HOLE_B = 11.9 * SCALE, 19.5 * SCALE                    # M3 pairs from the edge: the datasheet's 76.2 and 61 pitches
TAB_DROP, TAB_ROW = 8.5, 4.2                                   # tabs hang this far off the plate; the hole row is this far off it
HALF = 50.0                                                    # the old frame size: the trays and boards still use it
GAP = HALF - 8.0                                               # the trays run between the rails here
BASE, BASE_TOP, DECK, DECK_TOP = 64.0, 67.0, 143.0, 147.0      # bottom element, top element
LEG_FLARE, LEG_ARC = 8.0, 14.0                                 # flare height at each leg end, and the arc that blends it in
TOP_BLOCK, BOTTOM_BLOCK = DECK_TOP + BLOCK_H, BASE - BLOCK_H
RIB_DEPTH = 5.0                                                # ribs under the top element's cross
GRID_PITCH, GRID_EDGE = 49.4 * SCALE / 2, EDGE - 4.2 * SCALE   # eight M3 on each element
TOP_CORNERS = ((-40.0, 42.9), (40.0, 42.9), (-36.2, -42.9), (37.5, -42.9))   # the top element's other four M3, unscaled
CORNER_IN, CORNER_OUT = 98.6, 102.1                            # sun sensor seats: a 45 degree wall between |x| + z = these
NICHE0, NICHE1 = 111.0, 134.0                                  # the height of those seats
TRAY1_Y, TRAY2_Y = 69.5, 105.0                                 # rail centre heights
RAIL_LOW_X = PLATE_EDGE - TAB_T - 0.2                          # the low rail stops inside the tabs
TRAY_T = 2.0
TRAY_FRONT = 31.0                                              # trays stop here, short of the backplane connectors
PLATE_T = 3.0
TRAY_PLATE_X = EDGE - LEG_NARROW - 0.2                         # tray rear plates pass through the opening
PANEL_T = 3.0
SIDE_PANEL_Z = EDGE - BLOCK - 0.3                              # side panels stop at the rails, as on the 1U
SEAT_W, SEAT_L, SEAT_T, SEAT_LEDGE = 31.0, 54.0, 2.5, 2.5       # pocket for the 30 x 53 x 2.5 mm cell (size assumed) on a ledge round a window
REAR_HOLE = 46.0                                               # the single M3 left where the lower rear corners are trimmed
BEAR_D, LOW_TOP, UP_BOT = 22.15, 43.0, 57.0                    # 608 seats; 22 nominal plus print clearance
ROTOR_TOP = DECK_TOP + 13.0
RIM_IN, RIM_OUT, BOLT_R, BOLTS = 34.5, 47.0, 40.75, 10         # M5 x 10 bolts sunk in the flat rim, evenly round it
HEAD_DROP = 5.6                                                # counterbore: two washers and the bolt head, flush with the top
HEX_R = 8.0 / math.sqrt(3)
BOARD_X, BOARD_Y, BOARD_Z = 23.25, 105.5, 42.8                  # 50 x 70 perfboard: mounting holes, centre height, plane
REAR_Y = TRAY2_Y + 8.5                                         # rear sun sensor
POD_R = 60.0 + (CORNER_OUT - 90.1) / math.sqrt(2)              # sun sensor boards sit this far out along the diagonals


def at(x, y, z):
    return Pos(x, -z, y)


def block(x0, x1, y0, y1, z0, z1):
    return at((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(z1 - z0), abs(y1 - y0))


def cyl(x, z, y0, y1, r):
    return at(x, (y0 + y1) / 2, z) * Cylinder(r, y1 - y0)


def strut(a, b, r0, r1=None):
    pa, pb = at(*a).position, at(*b).position
    d = pb - pa
    mid = pa + d * 0.5
    plane = Plane(origin=(mid.X, mid.Y, mid.Z), z_dir=(d.X, d.Y, d.Z))
    return plane * (Cone(r0, r1, d.length) if r1 else Cylinder(r0, d.length))


def rounded_plate(x0, x1, y0, y1, z_front, depth, r):
    p = Plane(origin=((x0 + x1) / 2, -z_front, (y0 + y1) / 2), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    return extrude(p * RectangleRounded(x1 - x0, y1 - y0, r), depth)


def corners():
    for sx in (-1, 1):
        for sz in (-1, 1):
            yield sx, sz


def signs():
    for s in (-1, 1):
        yield s


def bottom_window(sx, sz):
    return [(sx * x, sz * z) for x, z in ((7, 19), (7, 41), (41, 41), (41, 7), (19, 7))]


def tab(sx, sz, side, top) -> Part:
    """One tab of a corner: it hangs off the plate on face `side` ('x' or 'z') with an M3 pair, and has rounded lower corners."""
    outer = PLATE_EDGE
    y0, y1 = (DECK - TAB_DROP, DECK + 0.01) if top else (BASE_TOP - 0.01, BASE_TOP + TAB_DROP)
    row = DECK - TAB_ROW if top else BASE_TOP + TAB_ROW
    far, near = EDGE - HOLE_B - 5.0, EDGE - HOLE_A + 5.0
    holes = (EDGE - HOLE_A, EDGE - HOLE_B)
    if side == "z" and sz < 0 and not top:                         # trimmed so the power tray can slide out
        far, holes = EDGE - LEG_NARROW + 0.1, (REAR_HOLE,)
    if side == "x":
        t = block(*sorted((sx * (outer - TAB_T), sx * outer)), y0, y1, *sorted((sz * far, sz * near)))
    else:
        t = block(*sorted((sx * far, sx * near)), y0, y1, *sorted((sz * (outer - TAB_T), sz * outer)))
    for u in holes:
        if side == "x":
            t -= strut((sx * (outer - TAB_T - 1), row, sz * u), (sx * (outer + 1), row, sz * u), 1.3)
        else:
            t -= strut((sx * u, row, sz * (outer - TAB_T - 1)), (sx * u, row, sz * (outer + 1)), 1.3)
    return t


def element(y0, y1, top) -> Part:
    """What the top and bottom elements share: the plate, corner blocks, tabs and the eight-M3 grid."""
    p = block(-PLATE_EDGE, PLATE_EDGE, y0, y1, -PLATE_EDGE, PLATE_EDGE)
    for sx, sz in corners():
        lo, hi = (y0, TOP_BLOCK) if top else (BOTTOM_BLOCK, y1)
        p += block(*sorted((sx * (EDGE - BLOCK), sx * EDGE)), lo, hi, *sorted((sz * (EDGE - BLOCK), sz * EDGE)))
        p += tab(sx, sz, "x", top) + tab(sx, sz, "z", top)
    for sx in signs():
        for sz in signs():
            for x, z in ((GRID_PITCH, GRID_EDGE), (GRID_EDGE, GRID_PITCH)):
                p -= cyl(sx * x, sz * z, y0 - 1, y1 + 1, 1.7)
    return p


def base() -> Part:
    """Bottom element, with the cross and the bearing cartridge inside it."""
    b = element(BASE, BASE_TOP, False) + cyl(0, 0, 34, BASE, 15)
    for sx, sz in corners():
        b -= rounded_cutout(bottom_window(sx, sz), 5.0, BASE - 1, BASE_TOP + 1)
        c = EDGE - BLOCK / 2
        b -= cyl(sx * c, sz * c, BOTTOM_BLOCK - 1, BASE_TOP + 1, 1.7)  # the hole in each bottom block
    b -= cyl(0, 0, 33, LOW_TOP, BEAR_D / 2)                        # lower bearing, pressed in from below
    b -= cyl(0, 0, LOW_TOP - 0.1, UP_BOT + 0.1, 6.5)               # the rib the satellite's weight rests through
    b -= cyl(0, 0, UP_BOT, BASE_TOP + 1, BEAR_D / 2)               # upper bearing, pressed in from above
    for sx in signs():
        b -= cyl(sx * BOARD_X, BOARD_Z + 3.8, BASE - 1, BASE_TOP + 1, 1.7)   # backplane pillars
        for z in (-30.0, 30.0):
            b -= cyl(sx * 46.5, z, BASE - 1, BASE_TOP + 1, 1.7)    # low rails
    return b


def frame_top() -> Part:
    """Top element. The motor bolts to the hub of a ribbed cross, and the wheel sits outside the structure above it."""
    f = element(DECK, DECK_TOP, True)
    for sx, sz in corners():
        f -= rounded_cutout(bottom_window(sx, sz), 5.0, DECK - 1, DECK_TOP + 1)
    for x, z in TOP_CORNERS:
        f -= cyl(x * SCALE, z * SCALE, DECK - 1, DECK_TOP + 1, 1.7)
    for s in signs():                                              # ribs along the cross, clear of the encoder board
        f += block(*sorted((s * 13.0, s * 44.0)), DECK - RIB_DEPTH, DECK + 0.01, -2.0, 2.0)
        f += block(-2.0, 2.0, DECK - RIB_DEPTH, DECK + 0.01, *sorted((s * 13.0, s * (34.0 if s > 0 else 44.0))))   # stops short of the backplane
    f -= cyl(0, 0, DECK - 1, DECK_TOP + 1, 7.5)                    # the encoder looks up through this
    for x, z in ((6, 0), (-6, 0), (0, 6), (0, -6)):
        f -= cyl(x, z, DECK - 1, DECK_TOP + 1, 1.15)               # M2 into the stator; motor turned 45 degrees
    for sx, sz in corners():
        f += cyl(sx * 8.03, sz * 8.03, 142.2, DECK + 0.1, 2.6)     # AS5600 spacers
        f -= cyl(sx * 8.03, sz * 8.03, 141.2, DECK + 1.5, 1.1)
    for sx in signs():
        f -= cyl(sx * BOARD_X, BOARD_Z + 3.8, DECK - 1, DECK_TOP + 1, 1.7)   # backplane pillars
    return f


def leg_outline():
    """(distance from the corner, height) round one leg flange: narrow in the middle, flaring in an arc to each end."""
    def wide(v):
        t = min(1.0, max(0.0, (LEG_FLARE + LEG_ARC - v) / LEG_ARC))
        return LEG_NARROW + (LEG_WIDE - LEG_NARROW) * (1 - math.sqrt(1 - t * t))
    arc = [LEG_FLARE + LEG_ARC * k / 12 for k in range(13)]
    up = [(wide(v), BASE_TOP + v) for v in arc]
    down = [(wide(v), DECK - v) for v in reversed(arc)]
    return [(0.0, BASE_TOP), (LEG_WIDE, BASE_TOP)] + up + down + [(LEG_WIDE, DECK), (0.0, DECK)]


def flange(sx, sz, side):
    if side == "x":
        plane = Plane(origin=(EDGE - LEG_T if sx > 0 else -EDGE, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
        points = [(-sz * (EDGE - u), y) for u, y in leg_outline()]
    else:
        plane = Plane(origin=(0, -(EDGE - LEG_T if sz > 0 else -EDGE), 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
        points = [(sx * (EDGE - u), y) for u, y in leg_outline()]
    return extrude(plane * Polygon(*points, align=None), LEG_T, dir=(1, 0, 0) if side == "x" else (0, -1, 0))


def leg(sx, sz) -> Part:
    """An L-section leg at corner (sx, sz), with an M3 pair at each flared end on both faces."""
    p = flange(sx, sz, "x") + flange(sx, sz, "z")
    low, high = BASE_TOP + TAB_ROW, DECK - TAB_ROW
    for y in (low, high):
        for u in (EDGE - HOLE_A, EDGE - HOLE_B):
            p -= strut((sx * (EDGE - LEG_T - 1), y, sz * u), (sx * (EDGE + 1), y, sz * u), 1.7)
            if not (sz < 0 and y == low):
                p -= strut((sx * u, y, sz * (EDGE - LEG_T - 1)), (sx * u, y, sz * (EDGE + 1)), 1.7)
    if sz < 0:                                                     # the lower flare on the rear face is trimmed for the power tray
        cut = EDGE - LEG_NARROW
        p -= block(*sorted((0.0, sx * cut)), BASE_TOP - 1, BASE_TOP + LEG_FLARE + LEG_ARC, -EDGE - 1, -EDGE + LEG_T + 1)
        p -= strut((sx * REAR_HOLE, low, sz * (EDGE - LEG_T - 1)), (sx * REAR_HOLE, low, sz * (EDGE + 1)), 1.7)
    z = EDGE - LEG_NARROW / 2                                      # the one addition: the upper rail bolts on here
    p -= strut((sx * (EDGE - LEG_T - 1), TRAY2_Y, sz * z), (sx * (EDGE + 1), TRAY2_Y, sz * z), 1.7)
    return p


def post() -> Part:
    """Rear right leg."""
    return leg(1, -1)


def post_left() -> Part:
    """Rear left leg."""
    return leg(-1, -1)


def rail() -> Part:
    """Right-hand upper tray rail, centred at y=0: it spans leg to leg, with a groove the tray rides in."""
    end = EDGE - LEG_T - 0.05
    r = block(GAP - 2, end, -2.5, 2.5, -end, end)
    r -= block(GAP - 3, GAP + 0.15, -TRAY_T / 2 - 0.15, TRAY_T / 2 + 0.15, -end - 1, end + 1)
    for z0, z1 in ((-end - 1, -HALF + 0.1), (HALF - 0.1, end + 1)):
        r -= block(GAP - 3, TRAY_PLATE_X + 0.2, -3, 3, z0, z1)    # lets the tray's rear plate through
    for s in signs():
        r -= strut((end - 6, 0, s * (EDGE - LEG_NARROW / 2)), (end + 1, 0, s * (EDGE - LEG_NARROW / 2)), 1.3)
    return r


def rail_low() -> Part:
    """Right-hand lower tray rail, centred at y=0: it stands on the bottom element, inside the tabs."""
    end = EDGE - LEG_T - TAB_T - 0.2
    r = block(GAP - 2, RAIL_LOW_X, -2.5, 2.5, -end, end)
    r -= block(GAP - 3, GAP + 0.15, -TRAY_T / 2 - 0.15, TRAY_T / 2 + 0.15, -end - 1, end + 1)
    for z0, z1 in ((-end - 1, -HALF + 0.1), (HALF - 0.1, end + 1)):
        r -= block(GAP - 3, TRAY_PLATE_X + 0.2, -3, 3, z0, z1)    # lets the tray's rear plate through
    for z in (-30.0, 30.0):
        r -= cyl(46.5, z, -3, 1.5, 1.3)
    return r


def cradle(cx, cz, w, d, rest, floor):
    lip = 1.4
    outer = block(cx - w / 2 - lip, cx + w / 2 + lip, floor, floor + rest + 2.0, cz - d / 2 - lip, cz + d / 2 + lip)
    pocket = block(cx - w / 2, cx + w / 2, floor + rest, floor + rest + 3.0, cz - d / 2, cz + d / 2)
    clear = block(cx - w / 2 + 1.5, cx + w / 2 - 1.5, floor - 0.01, floor + rest + 1, cz - d / 2 + 1.5, cz + d / 2 - 1.5)
    return outer - pocket - clear


def tray(rail_y, bottom, top):
    """A plate that rides in the rails, with a rear plate that passes through the rear opening between the legs."""
    y0, y1 = rail_y - TRAY_T / 2, rail_y + TRAY_T / 2
    t = block(-GAP + 0.4, GAP - 0.4, y0, y1, -HALF, TRAY_FRONT)                     # 0.4 mm each side so it slides
    t += block(-TRAY_PLATE_X, TRAY_PLATE_X, bottom, top, -HALF - PLATE_T, -HALF)
    t += block(-GAP + 2.2, GAP - 2.2, y1, y1 + 4, -HALF, -HALF + 2.5)                  # stiffens the corner
    # lightening slots, also the paths for wiring under the tray
    for x in (-24, 0, 24):
        t -= block(x - 7, x + 7, y0 - 1, y1 + 1, 2, 26)
    return t


# (x, z, width, depth, height the board rests at). Anything low on a tray must stay inside |x| < 39.9, or it hits the
# rails and rear posts on the way out.
TRAY2_CRADLES = [
    (-27.5, -24, 21.4, 51.4, 1.0), (25, -30, 26.4, 21.4, 3.0), (26.5, -6, 23.2, 23.2, 1.5), (26.5, 19, 22.8, 26.0, 1.0),
    (-26.5, 18, 22.8, 26.0, 1.0), (0, 16, 17.4, 28.5, 1.5), (0, -22, 16.0, 20.6, 3.0),
]


def tray1() -> Part:
    """Power tray: battery, XT30, fuse. Its rear plate carries the switch."""
    y1 = TRAY1_Y + TRAY_T / 2
    t = tray(TRAY1_Y, BASE_TOP + 0.2, 103.2)
    t -= strut((30, 84, -HALF - 4), (30, 84, -HALF + 1), 3.15)
    for z in (-26, 12):                                            # hook-and-loop strap slots round the battery
        for x in (-38, -2):
            t -= block(x - 1.5, x + 1.5, y1 - 3, y1 + 1, z - 8, z + 8)
    return t


def tray2() -> Part:
    """Electronics tray: Pico, motor driver, 5 V regulator, sensors. The rear sun sensor and Pico USB are on its plate."""
    y1 = TRAY2_Y + TRAY_T / 2
    t = tray(TRAY2_Y, 103.4, DECK - TAB_DROP - 0.3)
    for sx in (-1, 1):                                             # clears the flared legs on the way out
        t -= block(*sorted((sx * 29, sx * 43)), 122, DECK, -HALF - PLATE_T - 1, -HALF + 0.01)
    for c in TRAY2_CRADLES:
        t += cradle(*c, y1)
    t -= block(-34.5, -20.5, TRAY2_Y - 1.1, TRAY2_Y + 7.9, -HALF - 4, -HALF + 1)   # Pico USB
    t -= strut((-2.6, REAR_Y, -HALF - PLATE_T - 1), (-2.6, REAR_Y, -HALF + 1.2), 8.0, 4.0)   # rear sun sensor window
    for s in (-1, 1):
        t += block(-11, 11, REAR_Y + s * 7.8, REAR_Y + s * 7.0, -HALF, -HALF + 1.5)    # ribs its board sits on
    return t


def beyond(sx, plane, y0, y1):
    """The front corner on side sx: everything where sx * x + z >= plane, from y0 to y1."""
    depth = 60.0
    dist = plane / math.sqrt(2) + depth / 2
    return at(0, (y0 + y1) / 2, 0) * Rot(0, 0, sx * 45) * Pos(0, -dist, 0) * Box(140, depth, y1 - y0)


def post_front() -> Part:
    """Front-right leg with the seat for a sun sensor, the one change to the leg's shape: between NICHE0 and NICHE1 the corner
    gives way to a 45 degree wall with a window, and the BH1750 sits in guides behind it. The wall ties the two flanges
    together, so the leg stays stiff. The front-left leg is the same part turned 90 degrees about y."""
    frame = Plane(origin=(POD_R * math.sqrt(0.5), -POD_R * math.sqrt(0.5), NICHE0), x_dir=(1, 1, 0), z_dir=(0, 0, 1))

    def b(x0, x1, y0, y1, z0, z1):
        return frame * Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    p = leg(1, 1) - beyond(1, CORNER_IN, NICHE0, NICHE1)
    cube = block(-EDGE, EDGE, NICHE0 - 3, NICHE1 + 3, -EDGE, EDGE)
    p += (beyond(1, CORNER_IN, NICHE0 - 3, NICHE1 + 3) - beyond(1, CORNER_OUT, NICHE0 - 4, NICHE1 + 4)) & cube
    p -= block(PLATE_EDGE - TAB_T - 0.1, EDGE - LEG_T, DECK - TAB_DROP - 0.1, DECK, 0, EDGE)     # clears the top tabs
    p -= block(0, EDGE, DECK - TAB_DROP - 0.1, DECK, PLATE_EDGE - TAB_T - 0.1, EDGE - LEG_T)
    for s in (-1, 1):
        lo, hi = sorted((s * 7.3, s * 9.5))
        p += b(lo, hi, -2, 5, 0, 23)
        lo, hi = sorted((s * 6.4, s * 7.4))
        p += b(lo, hi, 2, 5, 0, 23)
    return p - frame * Pos(0, -3, 13.6) * Rot(90, 0, 0) * Cone(6.0, 4.5, 8)


def rounded_cutout(points, r, y0, y1):
    """A cut-out from a polygon of (x, z) points with its corners rounded by r."""
    face = Polygon(*[(x, -z) for x, z in points], align=None)
    face = offset(offset(face, -r, kind=Kind.ARC), r, kind=Kind.ARC)
    return at(0, y0, 0) * extrude(face, y1 - y0, dir=(0, 0, 1))


def flywheel() -> Part:
    """A flat rim with counterbored weight bolts, and a three-arm spider whose arms each fork round a slot."""
    y0 = ROTOR_TOP
    bottom, top = y0 - 7, y0 + 7
    web0, web1 = y0, y0 + 4
    w = cyl(0, 0, bottom, top, RIM_OUT) - cyl(0, 0, bottom - 1, top + 1, RIM_IN)
    w += cyl(0, 0, web0, web1, RIM_IN + 0.5)
    w -= cyl(0, 0, web0 - 1, web1 + 1, 4.6)                        # clears the hollow shaft
    for x, z in ((6, 0), (-6, 0), (0, 6), (0, -6)):
        w -= cyl(x, z, web0 - 1, web1 + 1, 1.15)                   # M2 into the bell
    polar = lambda r, deg: (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))
    for k in range(3):
        arm = 90 + 120 * k
        mid = arm + 60
        # the big window between two arms: an arc along the rim, narrowing to a point at the hub
        window = [polar(14.5, mid)] + [polar(RIM_IN - 0.3, mid + d) for d in range(-47, 48, 6)]
        w -= rounded_cutout(window, 2.0, web0 - 1, web1 + 1)
        # the slot that splits each arm into a fork
        sx, sy = math.cos(math.radians(arm)), math.sin(math.radians(arm))
        nx, ny = -sy, sx
        slot = [(sx * r + nx * h, sy * r + ny * h) for r, h in ((13.5, 1.8), (31.0, 4.0), (31.0, -4.0), (13.5, -1.8))]
        w -= rounded_cutout(slot, 1.2, web0 - 1, web1 + 1)
    for x, z, deg in stations():
        w -= cyl(x, z, bottom - 1, top + 1, 2.7)
        w -= cyl(x, z, top - HEAD_DROP, top + 1, 5.3)              # counterbore
        w -= hex_prism(x, z, bottom - 0.1, bottom + 4.9, HEX_R + 0.15, deg)
    return w


def stations():
    for k in range(BOLTS):
        t = math.radians(k * 360 / BOLTS)
        yield BOLT_R * math.cos(t), BOLT_R * math.sin(t), k * 360 / BOLTS


def hex_prism(x, z, y0, y1, r, deg):
    return at(x, y0, z) * Rot(0, 0, -deg) * extrude(RegularPolygon(r, 6), y1 - y0)


def weights() -> Part:
    """In each hole: a nut sunk in the rim's underside, and an M5 x 10 bolt from above through two washers, head flush."""
    y0 = ROTOR_TOP
    bottom, top = y0 - 7, y0 + 7
    seat = top - HEAD_DROP
    parts = []
    for x, z, deg in stations():
        parts.append(hex_prism(x, z, bottom, bottom + 4.7, HEX_R, deg) - cyl(x, z, bottom - 1, bottom + 6, 2.5))
        parts.append(cyl(x, z, seat + 2 + 0.1 - 10, seat + 2, 2.5))
        parts.append(cyl(x, z, seat, seat + 2, 5) - cyl(x, z, seat - 1, seat + 3, 2.65))
        parts.append(hex_prism(x, z, seat + 2, seat + 5.5, HEX_R, deg))
    p = parts[0]
    for q in parts[1:]:
        p = p + q
    return p


def magnet() -> Part:
    return cyl(0, 0, DECK_TOP - 1.5, DECK_TOP + 1, 3)


def face_side() -> Part:
    """Right side panel. It sits on the legs between the rails and the corner blocks, held by the eight M3 at the legs' hole
    pairs, which run on into the tabs. The cell sits flush in a pocket, and its pad wires leave through the window."""
    y0, y1 = BASE_TOP + 0.2, DECK - 0.2
    mid = (y0 + y1) / 2
    plane = Plane(origin=(EDGE, 0, mid), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    f = extrude(plane * RectangleRounded(2 * SIDE_PANEL_Z, y1 - y0, 3.0), PANEL_T, dir=(1, 0, 0))
    out = EDGE + PANEL_T
    f -= block(out - SEAT_T, out + 1, mid - SEAT_L / 2, mid + SEAT_L / 2, -SEAT_W / 2, SEAT_W / 2)
    f -= block(EDGE - 1, out + 1, mid - SEAT_L / 2 + SEAT_LEDGE, mid + SEAT_L / 2 - SEAT_LEDGE, -SEAT_W / 2 + SEAT_LEDGE, SEAT_W / 2 - SEAT_LEDGE)
    for y in (BASE_TOP + TAB_ROW, DECK - TAB_ROW):
        for u in (EDGE - HOLE_A, EDGE - HOLE_B):
            for s in signs():
                f -= strut((EDGE - 1, y, s * u), (out + 1, y, s * u), 1.7)
                f -= strut((out + 0.01, y, s * u), (out - 1.7, y, s * u), 3.3, 1.6)    # countersink
    return f - beyond(1, CORNER_OUT, NICHE0 - 3, NICHE1 + 3)        # keeps the sun sensor's view clear


def face_side_left() -> Part:
    return mirror(face_side(), about=Plane.YZ)


def backplane_post() -> Part:
    """One of two pillars the perfboard screws to, standing between the base plate and the deck, centred on x=0 here."""
    p = block(-3, 3, BASE_TOP, DECK, BOARD_Z + 0.8, BOARD_Z + 6.8)
    for y in (BOARD_Y - 33.3, BOARD_Y + 33.3):
        p -= strut((0, y, BOARD_Z), (0, y, BOARD_Z + 6), 0.9)      # M2 from behind the board
    p -= cyl(0, BOARD_Z + 3.8, BASE_TOP - 1, BASE_TOP + 10, 1.3)
    p -= cyl(0, BOARD_Z + 3.8, DECK - 10, DECK + 1, 1.3)
    return p


def stand() -> Part:
    s = cyl(0, 0, 0, 6, 50) + cyl(0, 0, 6, 30, 10) + cyl(0, 0, 30, 36, 6)
    return s - cyl(0, 0, 6, 37, 4.05)


def rod() -> Part:
    return cyl(0, 0, 6, 63, 4)


PARTS = dict(base=base, frame_top=frame_top, post=post, post_left=post_left, post_front=post_front, rail=rail, rail_low=rail_low, tray1=tray1, tray2=tray2,
             face_side=face_side, face_side_left=face_side_left, backplane_post=backplane_post, flywheel=flywheel, weights=weights, magnet=magnet, stand=stand, rod=rod)


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "build"); out.mkdir(parents=True, exist_ok=True)
    for f in out.glob("*"):
        f.unlink()
    for name, make in PARTS.items():
        s = make()
        bb = s.bounding_box()
        print(f"{name:10} {s.volume / 1000:7.1f} cm3 solids={len(s.solids())} valid={s.is_valid} {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
        export_step(s, out / f"{name}.step"); export_stl(s, str(out / f"{name}.stl"))
