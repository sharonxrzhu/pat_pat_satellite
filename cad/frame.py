"""The finished structure for the Studio assembly ece/frame-structure: frame, drawers, panels and lid.
It reuses satellite.py's shapes, so the parts Final project uses stay as they are until these are approved.

Run: python frame.py [outdir]  -> one STEP and STL per printed part, in the same shared frame as satellite.py.

The frame is held together by 30 M3 screws countersunk into the legs, which stay in when anything else comes off. Panels, drawers
and the hat lid have their own screws, into captive nuts in printed slots, so each comes off with a screwdriver alone.
There is no perfboard and no connector: plain wires run from the drawers to the frame, with slack so the drawers can slide.
"""
import sys
from pathlib import Path
from build123d import Axis, Box, chamfer, Face, Plane, Polygon, Pos, RectangleRounded, Rot, export_step, export_stl, extrude, fillet, import_step, mirror, offset
import satellite as s
from satellite import at, block, cyl, signs, strut

CLEAR, NUT_R, PILOT = 1.7, 3.6, 1.25                           # M3 clearance hole, nut and washer recess, and a pilot to thread into
s.DECK, s.DECK_TOP = 151.0, 155.0                              # with the lid on, the whole body is a 120 mm cube, y 61 to 181
s.ROTOR_TOP = s.DECK_TOP + 13.0
s.TOP_BLOCK = s.DECK_TOP + s.BLOCK_H
s.HOLE_A, s.HOLE_B = 15.3, 24.0                                # hole pairs from the edge, moved in so a panel surrounds both holes
s.TAB_T, s.TAB_ROW, s.TAB_DROP = 3.0, 5.2, 9.5                 # thicker tabs; the hole row moves down to clear the fillet
s.RAIL_LOW_X = s.PLATE_EDGE - s.TAB_T - 0.2
s.LEG_FLARE = s.TAB_DROP                                        # the leg stays full width for the whole height of the tab
CAP_TOP = s.NICHE1                                             # top of the upper seat cap
SLOT_Y0, SLOT_Y1 = 118.4, 130.8                                # a wide slot in the seat wall gives the sun sensor its side view
SENSOR_W, SENSOR_H = 17.0, 12.4                                # the rear sensor's window matches it
FILLET = 1.5                                                   # the root of each tab
HUB_R, GUSSET_R, GUSSET_H = 17.0, 36.0, 14.0                   # bearing cartridge: 6 mm wall, and four gussets under the cross
LOW_WALL_TOP, LOW_WALL_X = s.BASE_TOP + s.TAB_DROP - s.TRAY1_Y, 44.0                           # lower rail's raised wall, which the side bolts pass through
PANEL_T = 3.0
OUT = s.EDGE + PANEL_T                                         # the frame's outer faces: panels are flush inlays, 120 mm square
RAIL_OUT = 47.05                                               # the outer rails start here
FIT = 0.2                                                      # panel gaps: easy to print, a fine shadow line
PANEL_Z = RAIL_OUT - FIT                                       # panels fit between the rails
PANEL_Y0, PANEL_Y1 = s.BASE_TOP + FIT, s.DECK - FIT            # and between the top and bottom plates
SEAT_W, SEAT_L, SEAT_T, SEAT_LEDGE = 31.0, 54.0, 2.5, 2.5       # pocket for the 30 x 53 x 2.5 mm cell (size assumed), on a ledge round a window
SEAT_BACK = s.EDGE - 3.0                                       # the side cell seat runs back to here
PANEL_U, FRONT_EDGE_X, FRONT_EDGE_Y = 14.0, 43.5, 88.0         # each panel's own M3, separate from the screws holding the frame
PEG_UP, PEG_IN = 3.0, 6.0
NUT_W, NUT_T, BOSS_T = 5.6, 2.8, 5.5                           # captive nut slots: across flats, thickness, and the boss they sit in
HEAD_POCKET, HEAD_DEPTH = 3.5, 1.0                             # pockets in a panel's back, over the frame's countersunk screw heads
ENC_GAP = 1.8                                                  # AS5600 board top to the top element's underside
MOTOR_HEAD_D = 1.7                                             # counterbore for the motor's M2 x 5 pan heads under the plate (heads 1.6 tall)
s.UP_BOT = 53.0                                                # upper 608 at y 53-60, 4 mm lower, to make room for the bottom AS5600 above it (2026-12-06)
AXLE_R, AXLE_FLAT, AXLE_Y0, AXLE_Y1 = 3.95, 0.5, 6.0, 59.0     # printed axle in place of the 8 mm steel rod (53 mm): ends 1 mm inside the upper bearing, so the magnet on it sits lower
ENC2_PCB, ENC2_X, ENC2_Z = 64.1, 11.65, 11.85                  # bottom AS5600, chip down over the axle's magnet: PCB underside, pocket half sizes (board 22.86 x 23.3, corners r 3)
ENC2_GROOVE = (4.5, 65.4, 11.0, 50.0)                          # its soldered wires run forward to the front bay: half width, floor, z start, z end
# Bottom AS5600 carrier (2026-12-06): the board's 3.5 mm holes (8.03, 8.03) sit right over the bearing bore, so the board screws to a
# printed carrier that drops into a keyed well above the upper bearing. It rests on the bearing's outer race and holds it in.
CAR_X, CAR_Z, CAR_R = 11.4, 11.6, 3.8                          # carrier half sizes and corner radius; its well is 0.2 bigger all round
CAR_Y0, CAR_EAR_T = 60.0, 2.0                                  # carrier underside (the upper bearing's top), and its ears' thickness, so their screws bite 3.5 mm into the hub
CAR_HOLE, CAR_EAR_X, CAR_EAR_Z, CAR_SCREW_X = 8.03, 16.7, 3.0, 14.1   # all six are M2 x 6 self-tappers with washers: four hold the board, one in each ear goes into the hub
# GY-271 in place of the lost bottom AS5600 (2026-12-07). It is a compass chip (QMC5883L on the HW-246 board), which tops out at 8 G,
# so the magnet cannot sit under it like the AS5600's: Nina's 4.26 x 2.11 mm diametric magnet is glued 19.5 mm below the chip, in a bore
# down the axle's top, where it gives about 4-5 G. The board lies components up in a pocket in a carrier with the old one's outline,
# so it drops into the same well and the bottom element is unchanged. The board is set off so the chip is on the axis.
GY_W, GY_L, GY_PCB = 14.5, 13.6, 1.6                           # board (Nina measured 2026-12-07): 14.5 along the pin edge (x), 13.6 across (z); thickness assumed
GY_X, GY_Z = -1.5, 1.68                                        # board centre: pins face +z (front, to the wire groove); from her photo the chip is 1.68 mm
                                                               # away from the pins and 1.5 mm towards the end without the tantalum cap, so this puts it on the axis
GY_FLOOR, GY_TOP = 62.1, ENC2_PCB + 1.5                        # pocket floor and carrier top (the old board top, so the drawer clearance stays)
GY_PIN_IN, GY_PITCH = 1.4, 2.54                                # header holes from the pin edge, and their pitch
GY_MAG_D, GY_MAG_T, GY_DIST = 4.26, 2.11, 19.5                 # magnet, and the chip-to-magnet-centre distance
GY_CHIP_Y = GY_FLOOR + GY_PCB + 0.45                           # chip centre (3 x 3 x 0.9 LGA)
GY_MAG_Y0 = GY_CHIP_Y - GY_DIST - GY_MAG_T / 2                 # bottom of the magnet's bore in the axle (above the lower bearing at 43)
GY_BORE_R = 2.35                                               # 4.7 mm bore: it prints lying down, so it shrinks a little
SEAT_COL_U, SEAT_COL_D = 7.4, 10.0                            # solid columns behind the seat wall, right up to the board's edge (no clip since 2026-12-06)
BOARD_FRONT, CLIP_Y, CLIP_T, CLIP_W, CLIP_H, CLIP_Z, CLIP_HOLE = 0.85, 2.3, 2.0, 19.0, 12.0, 13.0, 8.4   # sun sensor seat, from the seat wall
CORNER_HEAD = 3.8                                              # clearance for the corner screw heads under a panel
FRONT_CELL_Y, SIDE_CELL_Y = 85.5, 113.0                        # side cells lie horizontal, with their pads above the upper rail wall
EYES_Y = 123.65                                                # OLED board centre, with its window level with the sun sensors
MASK_W, MASK_H, MASK_T = 66.0, 25.0, 0.8                       # dark inlay round the eyes
HAT_TOP, HAT_WALL = 181.0, 2.6                                 # the lid completes the cube
HAT_SCREW_Y = s.DECK_TOP + 7.0
DRAWER_SPLIT = 103.3                                           # where the two drawer faces meet
DRAWER_SCREW_X, DRAWER_Y = 42.0, (88.0, 128.0)                 # each drawer's rear plate bolts to an ear on the rear legs
POWER_SCREW_Y = 98.0                                           # since 2026-12-06 the power drawer has one, on the left, above the battery
BOTTOM_NUT_Y = 68.3
BB_W, BB_L, BB_Z0 = 54.5, 82.5, -51.0                           # the 400-point mini breadboard, lying front to back in the top drawer
BB_X = 10.8                                                    # as far right as the upper rail allows
POST_R, POST_H = 2.0, 3.0                                      # screw posts under the modules' own mounting holes
MODULE_POSTS = ((-37.917, -24.632), (-20.267, -24.632), (-37.787, -47.242), (-20.397, -47.242),   # SimpleFOC Mini
                (-23.27, 4.595), (-23.27, -18.045),                                               # ADS1115
                (-23.9, 26.812), (-23.88, 11.742))                                                # MPU-6050
MODULE_RESTS = ((-34.0, -32.0, -10.0, -3.0), (-33.0, -31.0, 15.5, 23.5))                         # under the edge with no holes: x0, x1, z0, z1
MODULE_WINDOWS = ((-35.0, -23.0, -44.0, -28.0), (-30.5, -26.0, -15.0, 2.0), (-30.0, -26.5, 13.0, 25.5))   # x0, x1, z0, z1
s.REAR_Y = s.TRAY2_Y + 27.5                                    # rear sun sensor, raised 9 mm on 2026-12-06 to clear the perfboard: its upper rib passes 0.65 mm under the top element's rear skirt (y 141.5)
SWITCH_Y = 144.0                                               # the power switch, top centre of the face: its lever is the antenna
# Front mount (2026-12-06): the OLED and switch are held by a bracket on the frame, not by the front panel, so the panel comes off alone.
FM_Z0, FM_Z1, FM_X, FM_Y0, FM_Y1 = 51.5, 54.4, 27.0, 106.0, 141.2   # plate behind the OLED, under the top element's front skirt
# OLED from Nina's measurements (2026-12-06, see oled_part.py): board 27.5 x 27.75 (1.1 thick, assumed), its face against the
# panel's back; glass 27 x 19.21 x 1.4 from 3.37 below the board's top, lit area the glass's full width and 15.1 tall from the same
# line; the ribbon wraps round the glass's foot to 4.10 above the board's bottom; header pin tips 2.13 off the face, the header
# 10.04 x 2.48 x 2.44 on the back with pins 5 mm past it, in a row 1.63 below the top (assumed).
DISP_Y = EYES_Y + 0.95                                         # centre of the lit area, level with the sun sensors as before
OLED_W, OLED_H, OLED_T = 27.5, 27.75, 1.1
GLASS_W, GLASS_H, GLASS_T, GLASS_TOP, LIT_H = 27.0, 19.21, 1.4, 3.37, 15.1
OLED_TOP = DISP_Y + LIT_H / 2 + GLASS_TOP                      # board top edge, y 135.52
OLED_BOT = OLED_TOP - OLED_H
OLED_ROW = OLED_TOP - 1.63                                     # header row
OLED_FRONT = s.EDGE                                            # board face on the panel's back; back at 55.9
OLED_BACK = OLED_FRONT - OLED_T
RIBBON_BOT, RIBBON_HW = OLED_BOT + 4.10, 7.0
PIN_FRONT, HEADER_HW = 2.13, 5.02
CRADLE_FIT, CRADLE_WALL, CRADLE_PAD = 0.2, 1.2, 3.0            # the board drops into a rim on the mount and rests on four corner pads
SW_Z0, SW_Z1 = 53.0, 55.9                                      # switch seat: the body's shoulder against its back, the switch nut on its front
SW_HX, SW_Y0, SW_Y1 = 3.95, 137.3, 150.5                       # switch body (7.9 x 13.2, long side upright), back to z 42.7
SW_FIT, SW_WALL, SW_SLEEVE = 0.2, 1.4, 46.0                    # walls either side of it keep it square and upright, back to SW_SLEEVE
HANG_X0, HANG_X1, HANG_Z0, HANG_Z1, HANG_Y1 = 19.5, 27.0, 44.0, 49.4, 150.5   # hangers behind the skirt bosses, one each side
HANG_SCREW_X = 23.0                                            # an M3 x 13 countersunk from the front through the skirt into a nut in each hanger
REAR_CELL_Y = 85.5
BOTTOM_NUT_HOLES = ((-12.0, 49.0), (12.0, 49.0))               # bottom panel, front: nuts in bosses
BOTTOM_RAIL_HOLES = tuple((sx * s.GRID_EDGE, sz * s.GRID_PITCH) for sx in (-1, 1) for sz in (-1, 1)) + ((-47.0, -48.0), (47.0, -48.0))
UP_WALL = 4.5                                                  # upper rail's raised wall, up and down from its centre

# Solar array drive (2026-12-04): an MG90S in each side panel turns a wing that holds two AM-5412 cells.
# The servo lies between the rails with its shaft along x, its case top flush with the panel's outer face, so only the horn
# sticks out. Its long side runs front to back with the shaft end forward. The tabs screw to two bosses on the panel's back,
# so panel and servo come off as one. Heights keep it clear of the fuse blade below and the upper rail above.
SERVO_Y, SERVO_TOP = 126.5, 60.0                               # shaft axis height, above the top drawer's parts; case top (x), flush with the panel face
SERVO_HALF_W = 6.3                                             # case 12.2 wide (y), with clearance
SERVO_Z0, SERVO_Z1 = -17.1, 6.3                                # case ends front to back (shaft at z 0)
SERVO_TAB_X, SERVO_TAB_Z = SERVO_TOP - 8.54, (8.71, -19.57)    # tab face the bosses meet, and the tab screw holes
M2_CLEAR, M2_NUT_W, M2_NUT_T, M2_PILOT = 1.1, 4.1, 1.7, 0.8
WIRE_HOLE = (SERVO_Y - 12.5, -2.0, 3.5)                        # cell wires into the body, just under the servo's head: y, z, radius
HEAD_R, HEAD_BUMP_R, HEAD_BUMP_Z, HEAD_FIT = 6.0, 2.75, -5.75, 0.3   # the black head on the case top: round boss on the shaft, small bump beside it
MOUNT_Z0, MOUNT_Z1, MOUNT_TOP = -25.0, 14.0, SERVO_Y + 9.0      # the servo mount plate on the upper rail, under the top element's skirt
HORN_STEP = Path(__file__).parent / "parts" / "mg90s-horn-medium-12.step"   # Nina's horn, which glues into the wing root
HORN_LIFT = 0.6                                                # horn hub above the case top
CELL_L, CELL_W, CELL_FIT = 50.0, 33.0, 0.4                     # AM-5412 cell (Nina measured 50 x 33), and slack in its slot
LIP, BORDER, POCKET_GAP = 1.5, 4.0, 2.0                       # lip over the cell's face edge, outer frame, wall between the cells
FACE_T = 1.2                                                   # the face plate the lips are cut from; the cell drops in behind it
ROOT_X0 = SERVO_TOP + HORN_LIFT + 2.3                          # root's inner face, level with the horn arm's inner face
ROOT_X1 = ROOT_X0 + 5.0                                        # 2.5 mm horn pocket and 2.5 mm behind it
ROOT_Z = 5.1
HORN_SCREW_Y, HORN_PILOT = (7.66, 11.59), 0.8                # horn arm holes (3rd and 5th from the hub, drilled out to 2 mm) and M2 self-tapper pilots
WING_Z0, WING_Z1 = ROOT_Z - 3.5, ROOT_Z                        # wing frame, back to face (+z is the face when level): flush with the root's face, so it prints flat
WINDOW_R = 2.0                                                 # face windows' corners, like the body's cut-outs
POCKET_X = (ROOT_X1, ROOT_X1 + CELL_W + CELL_FIT + POCKET_GAP)  # inner edge of each cell's pocket, root side first
TIP_X = POCKET_X[1] + CELL_W + CELL_FIT + BORDER               # the wing's outer end


def prism_x(points, z0, z1):
    """A section in (x, y) run along z."""
    return extrude(Plane(origin=(0, -z0, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * Polygon(*points, align=None), z1 - z0, dir=(0, -1, 0))


def prism_z(points, x0, x1):
    """A section in (z, y) run along x."""
    flat = [(-z, y) for z, y in points]
    return extrude(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*flat, align=None), x1 - x0, dir=(1, 0, 0))


def tab(sx, sz, side, top):
    """Thicker tab directly behind the leg's flared end: the same width and height, running into the corner, so the two line up
    exactly. It has clearance holes for bolts and a filleted root. The lower rear tabs stay trimmed for the power tray."""
    outer, inner = s.PLATE_EDGE, s.PLATE_EDGE - s.TAB_T
    y0, y1 = (s.DECK - s.TAB_DROP, s.DECK + 0.01) if top else (s.BASE_TOP - 0.01, s.BASE_TOP + s.TAB_DROP)
    row = s.DECK - s.TAB_ROW if top else s.BASE_TOP + s.TAB_ROW
    root, away = (s.DECK, -1) if top else (s.BASE_TOP, 1)
    far, near = s.EDGE - s.LEG_WIDE, outer
    holes = (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B)
    if side == "z" and sz < 0 and not top:
        far, holes = s.EDGE - s.LEG_NARROW, (s.REAR_HOLE,)
    if side == "x":
        z0, z1 = sorted((sz * far, sz * near))
        t = block(*sorted((sx * inner, sx * outer)), y0, y1, z0, z1)
        t += prism_x([(sx * inner, root), (sx * (inner - FILLET), root), (sx * inner, root + away * FILLET)], z0, z1)
    else:
        x0, x1 = sorted((sx * far, sx * near))
        t = block(x0, x1, y0, y1, *sorted((sz * inner, sz * outer)))
        t += prism_z([(sz * inner, root), (sz * (inner - FILLET), root), (sz * inner, root + away * FILLET)], x0, x1)
    for u in holes:
        if side == "x":
            t -= strut((sx * (inner - 1), row, sz * u), (sx * (outer + 1), row, sz * u), CLEAR)
        else:
            t -= strut((sx * u, row, sz * (inner - 1)), (sx * u, row, sz * (outer + 1)), CLEAR)
    return t


s.tab = tab
plate_inset = s.element


def element(y0, y1, top):
    """The datasheet's element, grown to the outer faces, with a skirt between the legs behind the panels. The plate and corner
    blocks are flush with the panels and the outer rails, so a closed side has no step in it."""
    p = plate_inset(y0, y1, top)
    if top:
        p -= block(-OUT - 1, OUT + 1, y1, s.TOP_BLOCK + 1, -OUT - 1, OUT + 1)      # the datasheet's pegs, replaced below
    else:
        p -= block(-OUT - 1, OUT + 1, s.BOTTOM_BLOCK - 1, y0, -OUT - 1, OUT + 1)   # no bottom pegs: the underside is flat
    p += block(-OUT, OUT, y0, y1, -OUT, OUT)
    for sx, sz in s.corners():
        if top:                                                    # the top pegs sit in from the outer faces, and locate the hat lid
            far = OUT - PEG_IN
            peg = block(*sorted((sx * (far - s.BLOCK), sx * far)), y1 - 0.01, s.TOP_BLOCK + PEG_UP, *sorted((sz * (far - s.BLOCK), sz * far)))
            c = far - s.BLOCK / 2
            peg -= block(*sorted((sx * 48.8, sx * (48.8 + NUT_T))), HAT_SCREW_Y - 3.1, s.TOP_BLOCK + PEG_UP + 1, sz * c - NUT_W / 2, sz * c + NUT_W / 2)
            peg -= strut((sx * (far - s.BLOCK - 1), HAT_SCREW_Y, sz * c), (sx * (far + 1), HAT_SCREW_Y, sz * c), CLEAR)
            p += peg
    u = s.EDGE - s.LEG_WIDE - 0.05                                 # a skirt in line with the legs fills each face between their flares
    lo, hi = (s.DECK - s.TAB_DROP, s.DECK + 0.01) if top else (s.BASE_TOP - 0.01, s.BASE_TOP + s.TAB_DROP)
    for t in signs():
        p += block(*sorted((t * (s.EDGE - s.LEG_T), t * s.EDGE)), lo, hi, -u, u)
        if t > 0 or top:                                           # the power tray leaves through the bottom of the rear face
            p += block(-u, u, lo, hi, *sorted((t * (s.EDGE - s.LEG_T), t * s.EDGE)))
    if not top:                                                    # a rim round the bottom panel, flush with it
        p += block(-OUT, OUT, s.BASE - PANEL_T, y0 + 0.01, -OUT, OUT) - block(-s.EDGE, s.EDGE, s.BASE - PANEL_T - 1, y0, -s.EDGE, s.EDGE)
    for sx in signs():
        for sz in signs():
            for x, z in ((s.GRID_PITCH, s.GRID_EDGE), (s.GRID_EDGE, s.GRID_PITCH)):
                p -= cyl(sx * x, sz * z, y0 - 1, y1 + 1, CLEAR)
    return p


s.element = element


def bottom():
    """Bottom element with a heavier bearing cartridge, a 6 mm wall and four gussets under the cross, and the lower rails built in."""
    b = s.element(s.BASE, s.BASE_TOP, False) + cyl(0, 0, 34, s.BASE, HUB_R)
    for sx, sz in s.corners():
        b -= s.rounded_cutout(s.bottom_window(sx, sz), 5.0, s.BASE - 1, s.BASE_TOP + 1)
    for t in signs():
        web = [(t * (HUB_R - 1), s.BASE + 0.01), (t * GUSSET_R, s.BASE + 0.01), (t * (HUB_R - 1), s.BASE - GUSSET_H)]
        b += prism_x(web, -2.0, 2.0) + prism_z(web, -2.0, 2.0)
    b -= cyl(0, 0, 33, s.LOW_TOP, s.BEAR_D / 2)
    b -= cyl(0, 0, s.LOW_TOP - 0.1, s.UP_BOT + 0.1, 6.5)
    b -= cyl(0, 0, s.UP_BOT, s.BASE_TOP + 1, s.BEAR_D / 2)
    b += rail_lower() + mirror(rail_lower(), about=Plane.YZ)
    for x, z in BOTTOM_RAIL_HOLES:                                 # bottom panel screws end in nuts pushed in from the tray groove
        b -= cyl(x, z, s.BASE - 1, 73.0, CLEAR)
        t = 1 if x > 0 else -1
        b -= block(*sorted((t * 41.95, t * (abs(x) + NUT_W / 2))), BOTTOM_NUT_Y, BOTTOM_NUT_Y + NUT_T, z - NUT_W / 2, z + NUT_W / 2)
    row = s.BASE_TOP + s.TAB_ROW
    for sx in signs():
        for z in (-PANEL_U, PANEL_U):                              # side panel screws end in nuts dropped in from above
            b -= strut((sx * 47.0, row, z), (sx * (s.EDGE + 1), row, z), CLEAR)
            b -= block(*sorted((sx * 50.2, sx * (50.2 + NUT_T))), row - 3.1, s.BASE_TOP + s.TAB_DROP + 1, z - NUT_W / 2, z + NUT_W / 2)
    for x, z in BOTTOM_NUT_HOLES:
        b += block(x - 5.0, x + 5.0, s.BASE_TOP - 0.01, BOTTOM_NUT_Y + NUT_T + 2.5, z - 5.0, z + 5.0)
        b -= block(x - NUT_W / 2, x + NUT_W / 2, BOTTOM_NUT_Y, BOTTOM_NUT_Y + NUT_T, z - 6.0, z + NUT_W / 2)
        b -= cyl(x, z, s.BASE - 1, 73.0, CLEAR)
    b -= rrect(ENC2_X, ENC2_Z, 2.5, ENC2_PCB, s.BASE_TOP + 1)      # bottom AS5600 lies chip down in a pocket over the bearing bore
    b -= rrect(CAR_X + 0.2, CAR_Z + 0.2, CAR_R + 0.2, CAR_Y0, ENC2_PCB + 0.1)   # keyed well for its carrier, on the bearing's top
    for t in signs():
        b -= block(*sorted((t * CAR_X, t * (CAR_EAR_X + 0.2))), CAR_Y0, s.BASE_TOP + 1, -CAR_EAR_Z - 0.2, CAR_EAR_Z + 0.2)   # ear slots, open above for the screw
        b -= cyl(t * CAR_SCREW_X, 0, CAR_Y0 - 5.0, CAR_Y0 + 0.1, M2_PILOT)                    # its screw threads into the hub
    w, floor, z0, z1 = ENC2_GROOVE
    b -= block(-w, w, floor, s.BASE_TOP + 1, z0, z1)               # and its wires run flat along the front arm of the cross, under the power drawer
    return b                                                       # the front cell seat is gone: the cells are on the wings


def top():
    """Top element: the motor bolts to the hub of a ribbed cross, the hat lid sits round the pegs, and nuts behind the skirts take
    the side and front panel screws."""
    f = s.element(s.DECK, s.DECK_TOP, True)
    for sx, sz in s.corners():
        f -= s.rounded_cutout(s.bottom_window(sx, sz), 5.0, s.DECK - 1, s.DECK_TOP + 1)
    for t in signs():                                              # ribs along the cross, clear of the encoder board
        f += block(*sorted((t * 13.0, t * 44.0)), s.DECK - s.RIB_DEPTH, s.DECK + 0.01, -2.0, 2.0)
        f += block(-2.0, 2.0, s.DECK - s.RIB_DEPTH, s.DECK + 0.01, *sorted((t * 13.0, t * (41.0 if t > 0 else 44.0))))
    f -= cyl(0, 0, s.DECK - 1, s.DECK_TOP + 1, 3.6)                # the encoder sees the 6 mm magnet through this, 1.2 mm inside the motor's M2 screws
    for x, z in ((6, 0), (-6, 0), (0, 6), (0, -6)):
        f -= cyl(x, z, s.DECK - 1, s.DECK_TOP + 1, 1.15)           # M2 into the stator; motor turned 45 degrees
        f -= cyl(x, z, s.DECK - 1, s.DECK + MOTOR_HEAD_D, 2.05)     # their pan heads sink in, clear of the parts on the AS5600 board below
    for sx, sz in s.corners():
        f += cyl(sx * 8.03, sz * 8.03, s.DECK - ENC_GAP, s.DECK + 0.1, 2.6)            # AS5600 spacers, which keep its parts off the plate
        f -= cyl(sx * 8.03, sz * 8.03, s.DECK - ENC_GAP - 1, s.DECK + 2.5, M2_PILOT)   # blind pilots: M2 x 6 self-tappers come up through the board
    row = s.DECK - s.TAB_ROW
    lo, hi = s.DECK - s.TAB_DROP, s.DECK + 0.01
    inner = s.EDGE - s.LEG_T
    for u in (-PANEL_U, PANEL_U):                                  # bosses behind the skirts hold a nut each, pushed up from below
        for sx in signs():
            f += block(*sorted((sx * (inner - BOSS_T), sx * inner)), lo, hi, u - 5.5, u + 5.5)
            f -= block(*sorted((sx * 52.0, sx * (52.0 + NUT_T))), lo - 1, row + 3.1, u - NUT_W / 2, u + NUT_W / 2)
            f -= strut((sx * (inner - BOSS_T - 1), row, u), (sx * (s.EDGE + 1), row, u), CLEAR)
        f += block(u - 5.5, u + 5.5, lo, hi, inner - BOSS_T, inner)
        f -= block(u - NUT_W / 2, u + NUT_W / 2, lo - 1, row + 3.1, 52.0, 52.0 + NUT_T)
        f -= strut((u, row, inner - BOSS_T - 1), (u, row, s.EDGE + 1), CLEAR)
    for sx in signs():                                             # the front mount's two screws, flush in the skirt behind the front panel
        f -= csk((sx * HANG_SCREW_X, row, s.EDGE), (sx * HANG_SCREW_X, row, HANG_Z1 - 1))
    return f - block(-7.5, 7.5, lo - 1, s.DECK - 0.2, inner - 1, s.EDGE + 1)   # room for the switch body


def outer_rail(sx, sz):
    """The rail on the outer corner of a leg, standing as proud as the panels so they sit flush between the rails."""
    y0, y1 = s.BASE_TOP, s.DECK
    a = block(*sorted((sx * (s.EDGE - 0.01), sx * OUT)), y0, y1, *sorted((sz * RAIL_OUT, sz * OUT)))
    return a + block(*sorted((sx * RAIL_OUT, sx * OUT)), y0, y1, *sorted((sz * (s.EDGE - 0.01), sz * OUT)))


def leg_front():
    """Front leg. Solid caps close the triangle above and below each sensor seat, tying the wall to the corner."""
    p = s.post_front()
    p += outer_rail(1, 1) - s.beyond(1, s.CORNER_IN, s.NICHE0, s.NICHE1)
    corner = block(0, OUT, 100, 140, 0, OUT)
    p -= s.beyond(1, s.CORNER_IN - 0.2, SLOT_Y0, SLOT_Y1)          # the sensor sees out through this
    p += s.beyond(1, s.CORNER_IN, s.NICHE0 - 2.0, s.NICHE0 + 0.01) & corner
    p -= block(0, s.PLATE_EDGE - 0.01, CAP_TOP, s.DECK + 1, 0, s.PLATE_EDGE - 0.01)     # nothing inside the leg up at the tabs
    p += s.beyond(1, s.CORNER_IN, CAP_TOP - 1.5, CAP_TOP) & corner
    p -= block(0, RAIL_OUT, 100, 140, s.EDGE, OUT + 1)             # the caps stop at the panels
    p -= block(s.EDGE, OUT + 1, 100, 140, 0, RAIL_OUT)
    top_end = block(0, s.EDGE, CAP_TOP, s.DECK, 0, s.EDGE)
    p += (s.flange(1, 1, "x") + s.flange(1, 1, "z")) & top_end     # the seat's clearance cuts must not reach the leg's own flanges
    y = s.DECK - s.TAB_ROW                                         # the seat wall reaches the top row, so clear it again
    for u in (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B):
        p -= strut((s.EDGE - s.LEG_T - 1, y, u), (s.EDGE + 1, y, u), CLEAR)
        p -= strut((u, y, s.EDGE - s.LEG_T - 1), (u, y, s.EDGE + 1), CLEAR)
    p = max(p.solids(), key=lambda q: q.volume)                    # the clearance for the top tabs leaves one loose sliver
    return sensor_seat(p)


def seat_point(x, y, z):
    """A point in the right sensor seat: x across the board, y inward from the seat wall, z up from the bottom of the seat."""
    c, k = s.POD_R * 0.70711, 0.70711
    return (c + (x - y) * k, s.NICHE0 + z, c + (-x - y) * k)


def seat_block(x0, x1, y0, y1, z0, z1):
    frame = Plane(origin=(s.POD_R * 0.70711, -s.POD_R * 0.70711, s.NICHE0), x_dir=(1, 1, 0), z_dir=(0, 0, 1))
    return frame * Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def sensor_seat(p):
    """The BH1750 pushes in from inside the frame, between two guides, until it meets four small pads, and is hot-glued there
    (no clip or screws since 2026-12-06)."""
    for t in signs():
        lo, hi = sorted((t * 6.3, t * 7.29))
        p -= seat_block(lo, hi, 1.9, 5.1, -1.0, 24.0)              # the old stops, which kept the board out
        lo, hi = sorted((t * 6.3, t * 7.4))
        p += seat_block(lo, hi, -1.0, BOARD_FRONT, 3.0, 6.0) + seat_block(lo, hi, -1.0, BOARD_FRONT, 15.0, 19.0)
    inside = block(0, s.EDGE - 0.01, s.NICHE0 - 0.01, s.NICHE1 + 0.01, 0, s.EDGE - 0.01)
    for t in signs():                                              # the window slot left the leg two thin slivers, which snapped:
        lo, hi = sorted((t * SEAT_COL_U, t * 30.0))                # a solid column on each flange, beside the board, carries it past the slot
        p += seat_block(lo, hi, -1.3, SEAT_COL_D, -0.01, s.NICHE1 - s.NICHE0 + 0.01) & inside
    return p


def clip():
    """Holds a sun sensor's board in its seat. Two short M2 screws fix it. Three are needed: print in black."""
    c = block(-CLIP_W / 2, CLIP_W / 2, -CLIP_H / 2, CLIP_H / 2, 0.0, CLIP_T)
    for t in signs():
        c -= strut((t * CLIP_HOLE, 0, -1), (t * CLIP_HOLE, 0, CLIP_T + 1), 1.1)
    return c


def rrect(hx, hz, r, y0, y1):
    """A rounded rectangle, centred on the axis."""
    return s.rounded_cutout([(-hx, -hz), (hx, -hz), (hx, hz), (-hx, hz)], r, y0, y1)


def enc_carrier():
    """Carrier for the bottom AS5600. The board lies chip down on it, held by four M2 x 6 self-tappers with washers; two ears take
    two more down into the bottom element's hub, and the rounded-square shape keys it so it cannot turn. The magnet on the
    fixed axle shows through the middle, and a cross-shaped well leaves room for the parts under the board. The underside rests
    on the upper 608's outer race (which turns with the body) and stands clear of the inner race."""
    y1 = ENC2_PCB
    c = rrect(CAR_X, CAR_Z, CAR_R, CAR_Y0, y1)
    for t in signs():
        c += block(*sorted((t * (CAR_X - 1), t * CAR_EAR_X)), CAR_Y0, CAR_Y0 + CAR_EAR_T, -CAR_EAR_Z, CAR_EAR_Z)
        c -= cyl(t * CAR_SCREW_X, 0, CAR_Y0 - 1, y1 + 1, M2_CLEAR)
    c -= cyl(0, 0, CAR_Y0 - 1, y1 + 1, 3.6)                          # the magnet, which does not turn
    c -= cyl(0, 0, CAR_Y0 - 1, CAR_Y0 + 0.4, 7.5)                    # clear of the inner race and its seal
    c -= block(-8.9, 8.9, y1 - 2.0, y1 + 1, -5.2, 5.2)               # room for the chip and the parts beside it
    c -= block(-5.4, 5.4, y1 - 2.0, y1 + 1, -7.7, 7.7)
    for sx, sz in s.corners():
        c -= cyl(sx * CAR_HOLE, sz * CAR_HOLE, CAR_Y0 - 1, y1 + 1, M2_PILOT)
    return c


def gy_carrier():
    """Carrier for the GY-271 compass that replaces the bottom AS5600. Same outline, ears and ear screws as enc_carrier(), so it
    drops into the same keyed well and screws into the hub. The board lies components up in a pocket, with the chip over the axis,
    and is held by a dab of hot glue (it has no mounting holes). A slot under the header row clears the solder tails, and a notch
    in front of the pins lets the wires drop to the groove that runs forward under the power drawer. The magnet is not here: it is
    glued down a bore in the axle, 19.5 mm below the chip."""
    c = rrect(CAR_X, CAR_Z, CAR_R, CAR_Y0, GY_TOP)
    for t in signs():
        c += block(*sorted((t * (CAR_X - 1), t * CAR_EAR_X)), CAR_Y0, CAR_Y0 + CAR_EAR_T, -CAR_EAR_Z, CAR_EAR_Z)
        c -= cyl(t * CAR_SCREW_X, 0, CAR_Y0 - 1, GY_TOP + 1, M2_CLEAR)
    c -= cyl(0, 0, CAR_Y0 - 1, CAR_Y0 + 0.4, 7.5)                    # clear of the inner race and its seal
    hx, hz = GY_W / 2 + 0.15, GY_L / 2 + 0.15
    c -= block(GY_X - hx, GY_X + hx, GY_FLOOR, GY_TOP + 1, GY_Z - hz, GY_Z + hz)            # the board
    pin_z = GY_Z + GY_L / 2 - GY_PIN_IN
    c -= block(GY_X - 2 * GY_PITCH - 1.8, GY_X + 2 * GY_PITCH + 1.8, GY_FLOOR - 1.0, GY_FLOOR + 0.1, pin_z - 1.3, pin_z + 1.3)   # solder tails
    c -= block(-ENC2_GROOVE[0], ENC2_GROOVE[0], ENC2_GROOVE[1] - 0.6, GY_TOP + 1, GY_Z, CAR_Z + 1)   # wires out to the groove
    return c


def axle_gy():
    """The axle with a bore down its top for the GY-271's magnet: the magnet drops to the bottom (glue it before the bearings go on)
    and sits 19.5 mm under the compass chip."""
    return axle() - cyl(0, 0, GY_MAG_Y0, AXLE_Y1 + 1, GY_BORE_R)


def gy_magnet():
    """Nina's diametric magnet, for the assembly only."""
    return cyl(0, 0, GY_MAG_Y0, GY_MAG_Y0 + GY_MAG_T, GY_MAG_D / 2)


def front_mount():
    """Holds the OLED and the power switch behind the front panel. A plate hangs from the top element: two hangers rise behind the
    front skirt's nut bosses and take an M3 x 13 each, countersunk from the front through the skirt into a captive nut. The OLED
    drops into a rim the board's own size (0.2 mm all round) and rests on four corner pads, which leave 1.5 mm behind it for
    its parts; the front panel's back then holds it in, so a dot of hot glue on the rim only keeps it in while the panel is off.
    Its header pins go back through a slot in the plate, with room for a 4-way jumper plug. The switch body sits behind a seat
    in the skirt's notch, its long side upright between two walls that keep it square, and its nut clamps the seat from the front.
    Print it standing as installed, with supports only under the two steps behind the hangers."""
    m = block(-FM_X, FM_X, FM_Y0, FM_Y1, FM_Z0, FM_Z1)
    m += block(-12.0, 12.0, 136.8, FM_Y1, FM_Z0, SW_Z1)                                   # switch seat, joined to the plate
    m += block(-7.3, 7.3, FM_Y1 - 0.01, 150.6, SW_Z0, SW_Z1)                               # and up into the skirt's notch
    hx, wy0 = SW_HX + SW_FIT, SW_Y0 - SW_FIT
    for sx in signs():                                                                     # side walls, their feet chamfered at 45 deg so they print standing
        x0, x1 = sorted((sx * hx, sx * (hx + SW_WALL)))
        m += prism_z([(SW_Z0 + 0.01, 136.8), (SW_Z0 + 0.01, SW_Y1 + SW_FIT), (SW_SLEEVE, SW_Y1 + SW_FIT),
                      (SW_SLEEVE, 136.8 + FM_Z0 - SW_SLEEVE), (FM_Z0, 136.8)], x0, x1)
    m -= block(-hx, hx, wy0, SW_Y1 + SW_FIT + 1, SW_SLEEVE - 1, SW_Z0)                    # the switch body
    xo, yo = OLED_W / 2 + CRADLE_FIT, (OLED_BOT - CRADLE_FIT, OLED_TOP + CRADLE_FIT)
    rim = block(-xo - CRADLE_WALL, xo + CRADLE_WALL, min(yo[0] - CRADLE_WALL, FM_Y0), yo[1] + CRADLE_WALL, FM_Z1 - 0.01, OLED_FRONT - 0.2)   # down to the plate's foot, so it prints from the bed
    m += rim - block(-xo, xo, yo[0], yo[1], FM_Z1, OLED_FRONT)
    for sx, sy in s.corners():                                                             # pads under the board's corners, clear of the header
        x0, x1 = sorted((sx * (xo + 0.01), sx * (xo - CRADLE_PAD)))
        y0, y1 = sorted((yo[0] if sy < 0 else yo[1], (yo[0] + CRADLE_PAD) if sy < 0 else (yo[1] - CRADLE_PAD)))
        m += block(x0, x1, y0, y1, FM_Z1 - 0.01, OLED_BACK)
    for sx in signs():
        lo, hi = sorted((sx * HANG_X0, sx * HANG_X1))
        m += block(lo, hi, 134.0, FM_Y1, HANG_Z0, FM_Z1)                                   # step back behind the skirt
        m += block(lo, hi, FM_Y1 - 0.01, HANG_Y1, HANG_Z0, HANG_Z1)                        # hanger
        row = s.DECK - s.TAB_ROW
        m -= strut((sx * HANG_SCREW_X, row, HANG_Z1 + 1), (sx * HANG_SCREW_X, row, HANG_Z0 - 1), CLEAR)
        nx = sorted((sx * (HANG_SCREW_X - NUT_W / 2), sx * (HANG_X1 + 1)))
        m -= block(*nx, row - NUT_W / 2, row + NUT_W / 2, HANG_Z1 - NUT_T - 0.2, HANG_Z1 - 0.2)   # nut slot, pushed in from the side
    m -= block(-6.0, 6.0, OLED_ROW - 1.7, OLED_ROW + 1.7, FM_Z0 - 1, OLED_BACK)             # the header and a jumper plug on it go back through here
    m -= strut((0, SWITCH_Y, SW_Z0 - 1), (0, SWITCH_Y, SW_Z1 + 1), 3.15)                  # its bushing
    return m


def cyl_z(x, y, z0, z1, r):
    """A cylinder along z."""
    return strut((x, y, z0), (x, y, z1), r)


def axle():
    """Printed stand-in for the 8 mm steel rod: it drops into the stand and both 608s turn on it. Two 0.5 mm flats let it print
    lying down, so its layers run its whole length and it does not snap like an upright print; the round sides carry the bearings.
    The ends are chamfered so it starts into the bearings and the stand."""
    a = cyl(0, 0, AXLE_Y0, AXLE_Y1, AXLE_R)
    a = chamfer(a.edges(), 0.5)
    for t in signs():
        a -= block(*sorted((t * (AXLE_R - AXLE_FLAT), t * (AXLE_R + 1))), AXLE_Y0 - 1, AXLE_Y1 + 1, -AXLE_R - 1, AXLE_R + 1)
    return a


def rail_upper():
    """Right-hand upper rail, in place, running from the front leg to the rear leg with a raised wall that stiffens it."""
    end = s.EDGE - s.LEG_T + 0.01
    r = block(s.GAP - 2, end, -2.5, 2.5, -end, end) + block(LOW_WALL_X, end, -UP_WALL, UP_WALL, -end, end)
    r -= block(s.GAP - 3, s.GAP + 0.15, -s.TRAY_T / 2 - 0.15, s.TRAY_T / 2 + 0.15, -end - 1, end + 1)
    seat = s.beyond(1, s.CORNER_IN - 0.4, 2.5, UP_WALL + 1)        # clears the sensor seat at the front
    r -= seat
    for t in signs():
        r -= block(s.GAP - 3, s.TRAY_PLATE_X + 0.2, -3, 3, *sorted((t * (s.HALF - 0.1), t * (end + 1))))
    return s.at(0, s.TRAY2_Y, 0) * r


def cell_seat():
    """Right-hand ring the side solar cell sits on, carried by the upper rail. Its face stands 0.5 mm past the legs, so a cell on
    it ends flush with the panel. The panel's opening fits round the ring, and the pad wires pass through the middle."""
    y, face = SIDE_CELL_Y, s.EDGE + 0.5
    r = block(SEAT_BACK, face, y - SEAT_W / 2 + 0.1, y + SEAT_W / 2 - 0.1, -SEAT_L / 2 + 0.1, SEAT_L / 2 - 0.1)
    return r - block(SEAT_BACK - 1, face + 1, y - SEAT_W / 2 + SEAT_LEDGE, y + SEAT_W / 2 - SEAT_LEDGE, -SEAT_L / 2 + SEAT_LEDGE, SEAT_L / 2 - SEAT_LEDGE)


def front_seat():
    """The ring the front solar cell sits on, standing on the bottom element's front skirt."""
    y, face, back = FRONT_CELL_Y, s.EDGE + 0.5, s.EDGE - 3.0
    r = block(-SEAT_L / 2 + 0.1, SEAT_L / 2 - 0.1, y - SEAT_W / 2 + 0.1, y + SEAT_W / 2 - 0.1, back, face)
    return r - block(-SEAT_L / 2 + SEAT_LEDGE, SEAT_L / 2 - SEAT_LEDGE, y - SEAT_W / 2 + SEAT_LEDGE, y + SEAT_W / 2 - SEAT_LEDGE, back - 1, face + 1)


def drawer_ear(y, half=6.0):
    """On the right rear leg: an ear and boss that hold the nut for a drawer's rear plate screw, beside the drawer's path."""
    x, inner = DRAWER_SCREW_X, s.EDGE - s.LEG_T
    e = block(38.0, s.EDGE - s.LEG_NARROW + 0.1, y - half, y + min(half, 5.0), -s.EDGE, -inner)     # 1.2 mm beside the nut
    e += block(38.0, x + 4.5, y - 5.0, y + min(half - 0.5, 5.5), -inner, -inner + BOSS_T)
    e -= block(x - NUT_W / 2, x + NUT_W / 2, y - 6, y + 3.1, -54.7, -54.7 + NUT_T)
    return e - strut((x, y, -s.EDGE - 1), (x, y, -inner + BOSS_T + 1), CLEAR)
def servo_mount():
    """Right wing servo's mount: a plate standing on the upper rail's wall, behind the side panel. The servo passes out through
    it, only its black head showing through the panel, and its tabs screw to the plate's inner face with the servo's own M2
    self-tapping screws. Two gussets tie it to the rail, clear of the top drawer's parts."""
    y, x0, x1 = SERVO_Y, SERVO_TAB_X, s.EDGE - FIT
    y0 = s.TRAY2_Y + UP_WALL - 0.01
    m = block(x0, x1, y0, MOUNT_TOP, MOUNT_Z0, MOUNT_Z1)
    for z0, z1 in ((MOUNT_Z0, MOUNT_Z0 + 2.8), (MOUNT_Z1 - 2.8, MOUNT_Z1)):
        m += prism_x([(LOW_WALL_X, y0), (x0 + 0.01, y0), (x0 + 0.01, y - 4.0)], z0, z1)
    m -= block(x0 - 1, x1 + 1, y - SERVO_HALF_W, y + SERVO_HALF_W, SERVO_Z0, SERVO_Z1)
    for z in SERVO_TAB_Z:
        m -= strut((x0 - 1, y, z), (x1 + 1, y, z), M2_PILOT)      # the servo's own M2 self-tappers thread in (a nut slot here left 0.4 mm)
    wy, wz, wr = WIRE_HOLE
    return m - strut((x0 - 1, wy, wz), (x1 + 1, wy, wz), wr)


def side_right(power_ear=False):
    """One piece: the front right leg, the rear right leg, the upper rail between them, the seat for the side solar cell, and the
    ears the drawers lock to. Since 2026-12-06 the power drawer's ear is on the left only: the buck converter passes the right
    rear leg where it stood."""
    p = leg_front() + s.leg(1, -1) + outer_rail(1, -1) + rail_upper() + servo_mount() + drawer_ear(DRAWER_Y[1])
    if power_ear:
        p += drawer_ear(POWER_SCREW_Y, half=5.0)                  # kept under the top drawer's plate (y 104)
    z = s.EDGE - s.LEG_NARROW / 2                                  # the old rail bolt holes in the legs are filled in
    for t in signs():
        p += strut((s.EDGE - s.LEG_T - 0.1, s.TRAY2_Y, t * z), (s.EDGE, s.TRAY2_Y, t * z), CLEAR + 0.05)
    inner = s.EDGE - s.LEG_T                                       # a boss on the leg holds the front panel screw's nut
    p += block(FRONT_EDGE_X - 4.5, FRONT_EDGE_X + 4.5, FRONT_EDGE_Y - 5.0, FRONT_EDGE_Y + 5.5, inner - BOSS_T, inner + 0.01)
    p -= block(FRONT_EDGE_X - NUT_W / 2, FRONT_EDGE_X + NUT_W / 2, FRONT_EDGE_Y - 6, FRONT_EDGE_Y + 3.1, 51.0, 51.0 + NUT_T)   # 1.2 mm in front of it
    p -= strut((FRONT_EDGE_X, FRONT_EDGE_Y, inner - BOSS_T - 1), (FRONT_EDGE_X, FRONT_EDGE_Y, s.EDGE + 1), CLEAR)
    pairs = (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B)                 # the frame's screws are countersunk into the legs
    for row in (s.BASE_TOP + s.TAB_ROW, s.DECK - s.TAB_ROW):
        for u in pairs:
            for t in signs():
                p -= strut((s.EDGE + 0.01, row, t * u), (s.EDGE - 1.7, row, t * u), 3.3, 1.6)
            p -= strut((u, row, s.EDGE + 0.01), (u, row, s.EDGE - 1.7), 3.3, 1.6)
            if row > 100:
                p -= strut((u, row, -s.EDGE - 0.01), (u, row, -s.EDGE + 1.7), 3.3, 1.6)
    p -= strut((s.REAR_HOLE, s.BASE_TOP + s.TAB_ROW, -s.EDGE - 0.01), (s.REAR_HOLE, s.BASE_TOP + s.TAB_ROW, -s.EDGE + 1.7), 3.3, 1.6)
    for y in ((POWER_SCREW_Y,) + DRAWER_Y[1:] if power_ear else DRAWER_Y[1:]):   # the drawer screws pass through the leg flange too
        p -= strut((DRAWER_SCREW_X, y, -s.EDGE - 1), (DRAWER_SCREW_X, y, -inner + BOSS_T + 1), CLEAR)
    y = s.BASE_TOP + s.TAB_ROW                                     # head room for the lower rear corner screw in the outer rail
    p -= strut((s.REAR_HOLE, y, -s.EDGE + 0.01), (s.REAR_HOLE, y, -OUT - 1), CORNER_HEAD)
    return p


def side_left():
    return mirror(side_right(power_ear=True), about=Plane.YZ)


def rail_lower():
    """Right-hand lower rail, in place. It is part of the bottom element: it stands on the plate and its solid wall runs into the
    side tab and into the front and rear tabs. All the legs' lower screws pass through the leg and tab and thread into the rail:
    from the side into its wall, and from the front and rear into its ends."""
    tab = s.PLATE_EDGE - s.TAB_T + 0.05
    row = s.BASE_TOP + s.TAB_ROW - s.TRAY1_Y
    r = block(s.GAP - 2, LOW_WALL_X + 0.01, -2.55, 2.5, -tab, tab) + block(LOW_WALL_X, tab, -2.55, LOW_WALL_TOP, -tab, tab)
    r -= block(s.GAP - 3, s.GAP + 0.15, -s.TRAY_T / 2 - 0.15, s.TRAY_T / 2 + 0.15, -tab - 1, tab + 1)
    r -= block(s.GAP - 3, s.TRAY_PLATE_X + 0.2, -3, 3, -tab - 1, -s.HALF + 0.1)        # the power tray's rear plate passes here
    r += block(37.0, LOW_WALL_X + 0.01, -2.55, LOW_WALL_TOP, s.TRAY_FRONT + 13.0, tab)           # solid front end, past the tray
    skirt = s.EDGE - s.LEG_WIDE
    r += block(tab - 0.1, s.EDGE - s.LEG_T + 0.01, -2.55, LOW_WALL_TOP, -skirt, skirt)           # solid out to the skirt, between the tabs
    for t in signs():
        for u in (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B):
            r -= strut((LOW_WALL_X + 1.5, row, t * u), (tab + 1, row, t * u), PILOT)   # blind: the screw threads into the wall
    for x, z in ((s.EDGE - s.HOLE_A, 1), (s.REAR_HOLE, -1)):
        r -= strut((x, row, z * (LOW_WALL_X + 1.5)), (x, row, z * (tab + 1)), PILOT)   # blind: the end screws thread into the rail
    return s.at(0, s.TRAY1_Y, 0) * r


def csk(a, b):
    """A countersunk M3 from point a on a panel's outer face, going in towards b."""
    d = [q - p for p, q in zip(a, b)]
    n = sum(v * v for v in d) ** 0.5
    tip = tuple(p + v / n * 1.7 for p, v in zip(a, d))
    return strut(tuple(a), tip, 3.3, 1.6) + strut(tuple(a), tuple(b), CLEAR)


def panel_side():
    """Right side panel: plain, with a hole the shape of the wing servo's black head, which comes through flush with the face
    (the servo is held by the frame behind it), and a hole just under it that takes the cell wires in. Take the wing off first: its horn screw holds it. Four countersunk screws at
    the outer leg holes, and clearance for the four corner screw heads, which stay in when it comes off."""
    f = block(s.EDGE, OUT, PANEL_Y0, PANEL_Y1, -PANEL_Z, PANEL_Z)
    out = OUT
    y = SERVO_Y
    r, rb = HEAD_R + HEAD_FIT, HEAD_BUMP_R + HEAD_FIT                # only the servo's black head shows, through a hole its own shape
    f -= strut((s.EDGE - 1, y, 0), (out + 1, y, 0), r) + strut((s.EDGE - 1, y, HEAD_BUMP_Z), (out + 1, y, HEAD_BUMP_Z), rb)
    f -= block(s.EDGE - 1, out + 1, y - rb, y + rb, HEAD_BUMP_Z, 0)
    wy, wz, wr = WIRE_HOLE
    f -= strut((s.EDGE - 1, wy, wz), (out + 1, wy, wz), wr)
    for row in (s.BASE_TOP + s.TAB_ROW, s.DECK - s.TAB_ROW):
        for t in signs():
            f -= csk((out, row, t * PANEL_U), (s.EDGE - 1, row, t * PANEL_U))                  # the panel's own screws
            for u in (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B):
                f -= strut((s.EDGE - 0.1, row, t * u), (s.EDGE + HEAD_DEPTH, row, t * u), HEAD_POCKET)     # hides the frame's screws
    return f - s.beyond(1, s.CORNER_OUT, s.NICHE0, s.NICHE1)       # matches the sun sensor seat


def panel_side_left():
    return mirror(panel_side(), about=Plane.YZ)


def panel_front():
    """Front panel: a window for the OLED in a dark rounded surround level with the sun sensors, and a hole for the switch. Both are
    held by the front mount behind it, so the panel comes off on its own. Plain below: the cells are on the wings."""
    f = block(-PANEL_Z, PANEL_Z, PANEL_Y0, PANEL_Y1, s.EDGE, OUT)
    out = OUT
    eye = DISP_Y
    f -= s.rounded_plate(-MASK_W / 2, MASK_W / 2, eye - MASK_H / 2, eye + MASK_H / 2, out + 1, MASK_T + 1, 12)
    f -= lit_window(out + 1, PANEL_T + 2)                                                             # exactly the lit area
    glass = (-GLASS_W / 2 - FIT, GLASS_W / 2 + FIT)
    g1 = OLED_TOP - GLASS_TOP
    f -= block(*glass, g1 - GLASS_H - FIT, g1 + FIT, s.EDGE - 0.1, OLED_FRONT + GLASS_T + 0.15)       # glass
    f -= block(-RIBBON_HW, RIBBON_HW, RIBBON_BOT - 0.3, g1 - GLASS_H, s.EDGE - 0.1, OLED_FRONT + GLASS_T + 0.15)   # ribbon round its foot
    f -= block(-HEADER_HW - 0.4, HEADER_HW + 0.4, OLED_ROW - 1.35, OLED_ROW + 1.35, s.EDGE - 0.1, out - MASK_T + 0.01)   # header pin tips, through to the mask's pocket
    f -= strut((0, SWITCH_Y, s.EDGE - 1), (0, SWITCH_Y, out + 1), 3.4)                                # the switch bushing passes through: the front mount holds it
    f -= strut((0, SWITCH_Y, s.EDGE - 1), (0, SWITCH_Y, s.EDGE + 1.2), 6.9)                           # room for its nut, which clamps the mount
    for sx in signs():
        f -= strut((sx * HANG_SCREW_X, s.DECK - s.TAB_ROW, s.EDGE - 0.1), (sx * HANG_SCREW_X, s.DECK - s.TAB_ROW, s.EDGE + HEAD_DEPTH), HEAD_POCKET)   # over the mount's screws
        for u in (s.EDGE - s.HOLE_A, s.EDGE - s.HOLE_B):
            for row in (s.BASE_TOP + s.TAB_ROW, s.DECK - s.TAB_ROW):
                f -= strut((sx * u, row, s.EDGE - 0.1), (sx * u, row, s.EDGE + HEAD_DEPTH), HEAD_POCKET)   # hides the frame's screws
        f -= csk((sx * PANEL_U, s.DECK - s.TAB_ROW, out), (sx * PANEL_U, s.DECK - s.TAB_ROW, s.EDGE - 1))      # the panel's own screws
        f -= csk((sx * FRONT_EDGE_X, FRONT_EDGE_Y, out), (sx * FRONT_EDGE_X, FRONT_EDGE_Y, s.EDGE - 1))
        f -= s.beyond(sx, s.CORNER_OUT, s.NICHE0, s.NICHE1)
    return f


def eye_mask():
    """Dark inlay round the eyes, flush with the front panel, so the eyes float in a bigger face. Print in matte black."""
    eye, w, h = DISP_Y, MASK_W - FIT, MASK_H - FIT
    m = s.rounded_plate(-w / 2, w / 2, eye - h / 2, eye + h / 2, OUT, MASK_T, 11.9)
    m -= block(-HEADER_HW - 0.4, HEADER_HW + 0.4, OLED_ROW - 1.35, OLED_ROW + 1.35, OUT - MASK_T - 0.1, OUT - MASK_T + 0.35)   # over the header pin tips
    return m - lit_window(OUT + 1, MASK_T + 2)


def lit_window(z_front, depth):
    """The opening for the eyes: the OLED's lit area exactly, 27 x 15.1, with only the corner rounding a nozzle leaves."""
    return s.rounded_plate(-GLASS_W / 2, GLASS_W / 2, DISP_Y - LIT_H / 2, DISP_Y + LIT_H / 2, z_front, depth, 0.4)


def panel_bottom():
    """Flat bottom panel inside the rim, with a hole for the cartridge and slots for its gussets."""
    y0, y1 = s.BASE - PANEL_T, s.BASE
    e = s.EDGE - FIT
    f = block(-e, e, y0, y1, -e, e) - cyl(0, 0, y0 - 1, y1 + 1, HUB_R + 0.5)
    for t in signs():
        f -= block(*sorted((t * HUB_R, t * (GUSSET_R + 0.5))), y0 - 1, y1 + 1, -2.3, 2.3)
        f -= block(-2.3, 2.3, y0 - 1, y1 + 1, *sorted((t * HUB_R, t * (GUSSET_R + 0.5))))
    for x, z in BOTTOM_RAIL_HOLES + BOTTOM_NUT_HOLES:
        f -= csk((x, y0, z), (x, y1 + 1, z))
    return f


def drawer(rail_y, bottom_y, top_y, screw_y, front=s.TRAY_FRONT, screw_sides=(-1, 1)):
    """A plate that rides in the rails, and a rear plate that is that drawer's part of the rear panel: flush between the rails, and
    held by two countersunk screws into nuts on the rear legs. Its back has pockets over the frame's rear screws."""
    y0, y1 = rail_y - s.TRAY_T / 2, rail_y + s.TRAY_T / 2
    t = block(-s.GAP + 0.4, s.GAP - 0.4, y0, y1, -s.EDGE, front)
    t += block(-PANEL_Z, PANEL_Z, bottom_y, top_y, -OUT, -s.EDGE)
    t += block(-s.GAP + 2.2, s.GAP - 2.2, y1, y1 + 4, -s.EDGE, -s.EDGE + 2.5)          # stiffens the corner
    for sx in screw_sides:
        t -= csk((sx * DRAWER_SCREW_X, screw_y, -OUT), (sx * DRAWER_SCREW_X, screw_y, -s.EDGE + 1))
    for sx in signs():
        for x, y in ((s.EDGE - s.HOLE_A, s.DECK - s.TAB_ROW), (s.EDGE - s.HOLE_B, s.DECK - s.TAB_ROW), (s.REAR_HOLE, s.BASE_TOP + s.TAB_ROW)):
            if bottom_y < y < top_y:
                t -= strut((sx * x, y, -s.EDGE + 0.1), (sx * x, y, -s.EDGE - HEAD_DEPTH), HEAD_POCKET)
    return t


PACK = (35.0, 20.0, 85.0)                                      # Ovonic 3S 1300 mAh LiPo, measured, lying flat
BUCK = (44.0, 30.7, 70.0)                                      # Nina's buck converter in its acrylic case (2026-12-06), measured: 44 across, 30.7 tall, 70 long
POCKET_FIT, LOW_WALL, LOW_WALL_H = 0.2, 1.2, 6.0
BUCK_FIT, BUCK_SEAT = 0.1, 0.8                                 # the buck sits in a pocket 0.8 deep in the 2 mm floor
INNER_X = 39.6                                                 # the lower rail's lip (y 70.8 to 72) stands over the plate beyond x 40
TRAY1_FRONT = s.TRAY_FRONT + 12.0                              # the power drawer reaches into the front bay, up to the rail's front stop
PACK_X0 = -39.9                                                # left lane: the LiPo, leads forward, against the left rail's lip (no wall: no room)
PACK_X1 = PACK_X0 + PACK[0] + 2 * POCKET_FIT                   # -4.5
BUCK_X0 = PACK_X1                                              # right lane: the buck, flat on the floor, its right edge 0.4 inside the right rail's lip
STRAPS = ((24.0, 0.5, 37.5), (37.0, 0.5, 37.5))                # zip-tie slot pairs across the front-right corner (fuse, capacitor, XT60): z, x, x


def tray1():
    """Power drawer (2026-12-06): the Ovonic 3S LiPo in the left lane, leads forward, and the 44 x 70 x 30.7 buck converter flat
    in a pocket in the floor in the right lane, at the back. Together they fill the plate between the lower rails' lips, so there are no side
    walls: split front stops and the rear stiffener locate them, hook-and-loop tape holds them. Neither rear leg has an ear in
    their way any more: the drawer's rear plate takes one screw, on the left at y 98, above the battery. The fuse holder runs
    across the front, the servo capacitor and XT60 are strapped down in the front-right corner."""
    t = drawer(s.TRAY1_Y, s.BASE_TOP + FIT, DRAWER_SPLIT - FIT / 2, POWER_SCREW_Y, TRAY1_FRONT, screw_sides=(-1,))
    y1, y2 = s.TRAY1_Y + s.TRAY_T / 2, s.TRAY1_Y + s.TRAY_T / 2 + LOW_WALL_H
    z0 = -s.EDGE + 2.5                                         # the rear stiffener's face
    zp = z0 + PACK[2] + 2 * POCKET_FIT
    zb = z0 + BUCK[2] + 2 * BUCK_FIT
    for x0, x1 in ((PACK_X0 + 0.3, PACK_X0 + 8.0), (PACK_X1 - 8.0, PACK_X1 - 0.2)):
        t += block(x0, x1, y1 - 0.01, y2, zp, zp + LOW_WALL)                                # battery: split front stops, its leads pass between
    t -= block(BUCK_X0, INNER_X + 0.1, y1 - BUCK_SEAT, y1 + 1, z0 - 0.01, zb)                  # buck: its seat, a pocket in the floor,
    t += block(BUCK_X0 + 0.2, INNER_X, y1 - BUCK_SEAT, y2, zb, zb + LOW_WALL)                 # a wall across its front, the stiffener at its back
    for z, xa, xb in STRAPS:
        for x in (xa, xb):
            t -= block(x - 0.7, x + 0.7, y1 - 3, y1 + 1, z - 1.6, z + 1.6)
    return t




PB_W, PB_L, PB_PINS = 80.0, 81.0, 8.0                          # Nina's perfboard (2026-12-06): 80 across, 81 front to back, pins 8 mm below it
PB_Z1 = s.TRAY_FRONT - 2.0                                     # its front edge, leaving room for the cradle walls on the plate
PB_Z0 = PB_Z1 - PB_L                                           # its rear edge, clear of the rear sun sensor's ribs
PB_POST_H = PB_PINS + 1.0                                      # board underside 1 mm above the pin tips
PB_FIT, PB_WALL, PB_LIP, PB_REST, PB_ARM = 0.3, 1.4, 1.5, 4.0, 14.0  # no screws: it drops into a cradle (clearance, side wall, height above the board, corner rest, side wall length)
PB_FRONT_T, PB_SIDE_Y0 = 1.6, 108.2                              # front fence thickness; side walls start above the rails' lips
PB_RAIL_X = 39.4                                               # below y 108 nothing may pass |x| 39.6 (the rails' lips)


def tray2():
    """Electronics tray: the perfboard just drops into a cradle, no screws. A rest under each corner holds it 9 mm up so its 8 mm of
    pins clear the floor; a fence across the front and a solid one across the rear (run into the rear plate), joined by 14 mm side
    walls at each corner, stand 1.5 mm above the board and locate it. Nothing else stands on the floor under it. At its widest the board is 2.3 mm inside the frame's rear legs on each side, all the way out. The rear sun
    sensor sits high on the rear plate, above the board."""
    y1 = s.TRAY2_Y + s.TRAY_T / 2
    t = drawer(s.TRAY2_Y, DRAWER_SPLIT + FIT / 2, s.DECK - FIT, DRAWER_Y[1])
    yb = y1 + PB_POST_H                                            # board underside
    top = yb + 1.6 + PB_LIP                                        # walls stand 1.5 mm above the board
    hx, z0, z1 = PB_W / 2 + PB_FIT, PB_Z0 - PB_FIT, PB_Z1 + PB_FIT   # the cradle's inner faces
    rx = PB_RAIL_X                                                 # below y 108 nothing may pass this (the rails' lips)
    t += block(-rx, rx, y1 - 0.01, top, z1, z1 + PB_FRONT_T)       # front fence across the drawer, floor to lip
    t += block(-rx, rx, y1 - 0.01, top, -s.EDGE + 0.01, z0)        # rear fence, solid back to the rear plate
    for sx in signs():
        xs = sorted((sx * (rx - 0.01), sx * (hx + PB_WALL)))
        t += block(*xs, PB_SIDE_Y0, top, -s.EDGE + 0.01, z0 + PB_ARM)              # rear corners: side wall run into the rear fence
        t += block(*xs, PB_SIDE_Y0, top, z1 - PB_ARM, z1 + PB_FRONT_T)            # front corners: side wall run into the front fence
        t -= block(*sorted((sx * (rx - 0.02), sx * hx)), yb, top + 1, z0, z1)     # the board's edge sits in here, on the wall's foot
        for zc, sz in ((z0, 1), (z1, -1)):
            t += block(*sorted((sx * (hx - PB_REST), sx * rx)), y1 - 0.01, yb, *sorted((zc, zc + sz * PB_REST)))   # rest under each corner
    t -= s.rounded_plate(-SENSOR_W / 2, SENSOR_W / 2, s.REAR_Y - SENSOR_H / 2, s.REAR_Y + SENSOR_H / 2, -s.EDGE + 1, 5.0, 3)    # rear sun sensor window, centred on its chip
    for t_ in signs():
        t += block(-11, 11, s.REAR_Y + t_ * 8.35, s.REAR_Y + t_ * 7.15, -s.EDGE, -54.95)   # ribs its board sits against, 1.2 thick
    return t


def hat():
    """Lid over the wheel, flush with the body, so the whole thing is a 120 mm cube. Sockets in its corners drop round the four
    pegs, which locate it, and four side screws go through it into nuts in the pegs. Lift it off to reach the wheel."""
    y0 = s.DECK_TOP + FIT / 2
    h = block(-OUT, OUT, y0, HAT_TOP, -OUT, OUT)
    inner = OUT - HAT_WALL
    h -= block(-inner, inner, y0 - 1, HAT_TOP - 3.0, -inner, inner)
    peg_out = OUT - PEG_IN
    c = peg_out - s.BLOCK / 2
    for sx, sz in s.corners():
        socket = block(*sorted((sx * 41.5, sx * (inner + 0.1))), y0, HAT_SCREW_Y + 7.0, *sorted((sz * 41.5, sz * (inner + 0.1))))
        socket -= block(*sorted((sx * (peg_out - s.BLOCK - 0.2), sx * (peg_out + 0.2))), y0 - 1, HAT_SCREW_Y + 5.0, *sorted((sz * (peg_out - s.BLOCK - 0.2), sz * (peg_out + 0.2))))
        h += socket
    for sx, sz in s.corners():
        h -= csk((sx * OUT, HAT_SCREW_Y, sz * c), (sx * (peg_out - 1), HAT_SCREW_Y, sz * c))
    return h


def horn():
    """Nina's MG90S medium horn (12 holes) where it sits on the right servo: arms up and down, hub on the spline."""
    o = at(SERVO_TOP + HORN_LIFT, SERVO_Y, 0).position              # CAD axes are z-up: the step's axis (y) goes along x
    return Plane(origin=o, x_dir=(0, 0, 1), z_dir=(0, 1, 0)) * import_step(HORN_STEP)


def wing_height():
    return BORDER + (CELL_L + CELL_FIT) / 2                          # half the wing's height


def wing():
    """Right wing, also printed for the left (the same part, turned 180 degrees about the body's front-to-back axis).
    Two AM-5412 cells stand side by side, long edges together and upright, each in its own pocket. They drop in from
    the back, face first, against a 1.5 mm lip round the face window, and a few dots of glue round the edge hold them.
    The back is fully open, so the leads stay soldered as they are (pads at both short ends, near the edge).
    The root is a block that the servo horn glues into, in a pocket on its inner face. Four M2 self-tapping screws hold it
    too: drill the horn's 3rd and 5th holes on each arm out to 2 mm, screw the horn to the wing, then push it onto the
    spline. A hole through the middle lets the screwdriver reach the horn screw. Print it face down: the face plate is flat on the bed, nothing overhangs."""
    y, h = SERVO_Y, wing_height()
    w = block(ROOT_X0, ROOT_X1, y - h, y + h, -ROOT_Z, ROOT_Z)
    w += block(ROOT_X1 - 0.01, TIP_X, y - h, y + h, WING_Z0, WING_Z1)
    w &= fillet(block(ROOT_X0, TIP_X, y - h, y + h, -ROOT_Z, ROOT_Z).edges(), EDGE_R)              # rounded like the cube
    lo, hi = y - (CELL_L + CELL_FIT) / 2, y + (CELL_L + CELL_FIT) / 2
    for x0 in POCKET_X:
        x1 = x0 + CELL_W + CELL_FIT
        w -= block(x0, x1, lo, hi, WING_Z0 - 1, WING_Z1 - FACE_T)                                  # the pocket, open at the back
        w -= s.rounded_plate(x0 + LIP, x1 - LIP, lo + LIP, hi - LIP, WING_Z1 + 1, FACE_T + 1.01, WINDOW_R)   # face window
    arm = horn() & block(ROOT_X0 + 0.1, ROOT_X0 + 2.0, y - 20, y + 20, -5, 5)
    face = Face(arm.faces().sort_by(Axis.X)[-1].outer_wire())
    face = offset(face, 0.15)
    face = Pos(ROOT_X0 - 0.01 - face.center().X, 0, 0) * face
    w -= extrude(face, 2.51, dir=(1, 0, 0))                                                          # horn pocket, glue it in
    w -= strut((ROOT_X0 - 1, y, 0), (ROOT_X1 + 1, y, 0), 2.9)                                       # reach the horn screw
    for d in HORN_SCREW_Y:                                                                           # screw the horn on as well as gluing it
        for t in signs():
            w -= strut((ROOT_X0 - 1, y + t * d, 0), (ROOT_X1 + 1, y + t * d, 0), HORN_PILOT)
    return w


EDGE_R = 2.0                                                   # every edge and corner of the cube


def cube_outline():
    """The 120 mm cube with all its edges and corners rounded alike, which the outer parts are trimmed to."""
    c = block(-OUT, OUT, s.BASE - PANEL_T, HAT_TOP, -OUT, OUT)
    return fillet(c.edges(), EDGE_R) + block(-45.0, 45.0, 30.0, s.BASE, -45.0, 45.0)   # the cartridge hangs below it


def rounded(make):
    return lambda: make() & cube_outline()


PARTS = dict(bottom=rounded(bottom), top=rounded(top), side_right=rounded(side_right), side_left=rounded(side_left), panel_front=panel_front, panel_side=panel_side,
             panel_side_left=panel_side_left, panel_bottom=panel_bottom, eye_mask=eye_mask, tray1=tray1, tray2=tray2,
             hat=rounded(hat), clip=clip, wing=wing, axle=axle, enc_carrier=enc_carrier, front_mount=front_mount,
             gy_carrier=gy_carrier, axle_gy=axle_gy, gy_magnet=gy_magnet)


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "build_frame"); out.mkdir(parents=True, exist_ok=True)
    only = set(sys.argv[2:])
    for name, make in PARTS.items():
        if only and name not in only:
            continue
        p = make()
        bb = p.bounding_box()
        print(f"{name:15} {p.volume / 1000:6.1f} cm3 solids={len(p.solids())} valid={p.is_valid} {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
        export_step(p, out / f"{name}.step"); export_stl(p, str(out / f"{name}.stl"))
