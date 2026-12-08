"""Builds the Studio parts and the assembly ece/v2 from sat_v2.py, Final project (v1) and the two-breadboard bench layout.

    uv run --with build123d==0.14.0 --with trimesh --with scipy --with pyyaml python cad/v2/build_studio.py <in> <out>

<in>  holds asm/final-project.json and asm/breadboard-build.json, copied from pi:studio/site/projects/ece/assemblies.
<out> gets parts/<slug>/ (part.yaml, model.glb, pieces/*.glb, source/) and v2.json, ready for pi:~/sync-in-v2/apply.py.
It also prints a mass and inertia estimate for the body.
"""
import copy
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh
import yaml
from build123d import export_step, export_stl
from scipy.spatial.transform import Rotation as R

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import sat_v2 as V  # noqa: E402

BLACK, GREY, WHITE, DARK = (24, 24, 26, 255), (205, 206, 202, 255), (238, 238, 234, 255), (12, 12, 13, 255)
DY = V.DY_WHEEL
T_BB = np.array([-0.5, V.TOP_FLOOR + V.FLOOR_T, -26.8])          # bench (board bottoms at y 0) -> top drawer floor
PCB_TOP = 10.4                                                   # BH1750 PCB top above its pin tips


def mesh_of(shape, rgba, tmp):
    stl = tmp / "_tmp.stl"
    export_stl(shape, str(stl), tolerance=0.02, angular_tolerance=0.15)
    m = trimesh.load(stl, force="mesh"); stl.unlink()
    m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
        baseColorFactor=rgba, metallicFactor=0.0, roughnessFactor=0.75))
    return m


def stub(at, tmp):
    m = trimesh.creation.box((0.1, 0.1, 0.1)); m.apply_translation(at)
    return m


def glb(meshes, path):
    sc = trimesh.Scene()
    for i, m in enumerate(meshes):
        sc.add_geometry(m, geom_name=f"g{i}", node_name=f"g{i}")
    path.parent.mkdir(parents=True, exist_ok=True)
    sc.export(path)


PARTS = {  # slug: (maker, name, colour, piece (id, label, open move) or None, summary, print notes)
    "ece-v2-base": ("base", "v2 base ring", BLACK, None,
                    "150 x 150 x 6 mm bottom ring with v1's bearing cartridge (two 608s, GY-271 carrier well) underneath.",
                    "Print top face down (cartridge up): no supports. 4 x M3 x 25 countersunk from below into the corner rails, and 4 x M3 x 12 into the side frames' bottom bars (under the bottom skin)."),
    "ece-v2-side-right": ("side_right", "v2 right side frame", BLACK, None,
                          "Structural side frame: both corner rails and four cross bars (power drawer groove, top drawer groove, "
                          "servo bar) with gussets; drawer grooves (0.5 mm per side), wing servo seat, nut slots for the base, top "
                          "and drawer screws, rebates and pilots for the side skin and the front panel.",
                          "Print on its outer face. No supports: rails and bars lie flat, nut slots open upward or bridge 3 mm."),
    "ece-v2-side-left": ("side_left", "v2 left side frame", BLACK, None, "Mirror of the right frame.", "As the right frame."),
    "ece-v2-side-skin-right": ("side_skin_right", "v2 right side skin", GREY, ("skin", "Right side skin", [45, 0, 0]),
                               "2 mm cosmetic skin over the right frame, flush with the rails; 8 x M2 x 6 countersunk "
                               "self-tapping screws. Windows for the wing servo and its wire.",
                               "Print outer face down."),
    "ece-v2-side-skin-left": ("side_skin_left", "v2 left side skin", GREY, ("skin", "Left side skin", [-45, 0, 0]),
                              "Mirror of the right skin.", "Print outer face down."),
    "ece-v2-bottom-skin": ("bottom_skin", "v2 bottom skin", GREY, ("skin", "Bottom skin", [0, -45, 0]),
                           "2 mm cosmetic skin in a rebate under the base, round the bearing cartridge; 4 x M2 x 6 countersunk "
                           "self-tapping screws.",
                           "Print outer face down."),
    "ece-v2-top-ring": ("top_ring", "v2 top ring", BLACK, None,
                        "The frame's permanent top: a 12.5 mm square ring with 25 mm corner gussets on the four rails and the "
                        "side frames' tops; 4 x M3 x 20 into the rails and 4 x M3 x 12 into the servo bars. Keeps the frame square "
                        "and stiff with the motor cross off.",
                        "Print flat."),
    "ece-v2-top": ("top_module", "v2 motor cross (lifts off)", BLACK, ("top", "Motor cross", [0, 90, 0]),
                   "X spokes and a solid hub with the motor seat and the AS5600 carrier recess; its ends sit on the top ring's "
                   "corner gussets on 4 x M3 x 8 (reach them through the cap's top). Out, and it lifts off with the cap, wheel, "
                   "motor and encoder; the ring stays.",
                   "Print upside down (top on the bed). No supports."),
    "ece-v2-cap": ("top_cap", "v2 top cap", BLACK, ("cap", "Top cap", [0, 50, 0]),
                   "Cap over the wheel, as on v1: corner posts, vented walls, open over the wheel. 4 x M3 x 20 socket screws in "
                   "counterbores into nuts in the cross's spokes; four more holes in its top reach the cross's own screws.",
                   "Print top down, no supports."),
    "ece-v2-front-panel": ("front_panel", "v2 front panel", GREY, ("panel", "Front panel", [0, 0, 45]),
                           "Front skin: sits in rebates in the front rails, 4 x M2 x 8 countersunk self-tapping screws; comes off "
                           "the front with the top still on. OLED rims, switch antenna, touch pad pocket.",
                           "Print face down."),
    "ece-v2-eye-mask": ("eye_mask", "v2 eye mask", DARK, None, "Black inlay round the eyes.", "Print in black, 0.12 mm, ironed."),
    "ece-v2-tray-power": ("tray_power", "v2 power drawer", GREY, ("tray", "Power drawer", [0, 0, -100]),
                          "Floor in the lower grooves, rear plate, battery lane, centred buck seat, fuse/XT60 lane. 43 mm free height.",
                          "Print floor down, no supports."),
    "ece-v2-tray-electronics": ("tray_electronics", "v2 top drawer", GREY, ("tray", "Top drawer", [0, 0, -100]),
                                "Floor for two half breadboards side by side, SimpleFOC and MPU-6050 posts, rear sun sensor on "
                                "two bosses at its own holes.",
                                "Print floor down, no supports."),
    "ece-v2-wing": ("wing", "v2 wing", WHITE, None, "2 x 2 solar array: four AM-5412 cells (2S2P) in pockets on v1's horn root, ending in a flush sun-sensor strip: two BH1750s behind round apertures, tilted +/-20 deg about the hinge and 15 deg outward, each on 2 x M2 x 5 through its own holes.",
                    "Print face down, as v1: the sensor pockets open upward, no supports."),
    "ece-v2-enc-mount": ("enc_mount", "v2 AS5600 carrier", BLACK, ("mount", "AS5600 carrier", [0, -40, 0]),
                         "Removable carrier for the top AS5600: the board screws onto its 4 posts once (M2 x 6 self-tapping), "
                         "then 2 x M3 x 10 socket screws hold the carrier up under the hub, into nuts slid into the deck from "
                         "the recess. A spigot centres the chip under the magnet; the header plugs hang down through its window.",
                         "Print plate down, no supports."),
    "ece-v2-axle": ("axle", "v2 axle", WHITE, None, "Printed axle, 7.7 mm (v1 7.9 was tight), magnet bore for the GY-271.",
                    "Print lying on a flat, 5 mm brim."),
    "ece-v2-stand": ("stand", "v2 stand", BLACK, None, "Stand with a 124 mm foot and an 8.4 mm socket.", "Print foot down."),
}


def build_parts(out, tmp):
    shapes = {}
    for slug, (maker, name, rgba, piece, summary, prn) in PARTS.items():
        s = getattr(V, maker)()
        shapes[slug] = s
        d = out / "parts" / slug
        (d / "source").mkdir(parents=True, exist_ok=True)
        export_step(s, str(d / "source" / f"{maker}.step"))
        for f in ("sat_v2.py", "build_studio.py"):
            shutil.copy(HERE / f, d / "source" / f)
        m = mesh_of(s, rgba, tmp)
        doc = dict(slug=slug, name=name, category="enclosure" if "tray" in slug else "mechanical", origin="custom",
                   summary=summary, model=dict(glb="model-v1.glb", source=f"source/{maker}.step", units="mm"),
                   notes=f"Pat Pat v2 (2026-12-07), generated by source/sat_v2.py {maker}() in assembly coordinates. {prn} "
                         "Not printed or test-fitted yet.")
        if piece:
            pid, label, move = piece
            glb([stub(m.bounds.mean(axis=0), tmp)], d / "model-v1.glb")
            glb([m], d / "pieces" / f"{pid}-v1.glb")
            doc["pieces"] = [dict(id=pid, label=label, glb=f"pieces/{pid}-v1.glb", open=dict(move=move))]
        else:
            glb([m], d / "model-v1.glb")
        (d / "part.yaml").write_text(yaml.safe_dump(doc, sort_keys=False, width=120))
    return shapes


def quat(m):
    return [round(float(v), 6) for v in R.from_matrix(np.array(m)).as_quat()]


def bh_in_strip(upper):
    """Right-wing BH1750 in its strip pocket: part x -> -xdir, part y (chip side) -> the sensor normal, part z (header end) -> ydir;
    the part origin is the pin tips, PCB_TOP below the board's top, which sits CHIP_GAP under the seat."""
    pl, n = V.sensor_frame(upper)
    x, y, z = (np.array([v.X, v.Y, v.Z]) for v in (pl.x_dir, pl.y_dir, pl.z_dir))
    rot = np.column_stack([-x, z, y])
    o = pl.origin
    pos = np.array([o.X, o.Y, o.Z]) - z * (V.CHIP_GAP + PCB_TOP)
    return pos, rot


def left_of(pos, rot):
    rz = np.diag([-1.0, -1.0, 1.0])
    return rz @ pos + np.array([0, 2 * V.SERVO_Y, 0]), rz @ rot


def inst(id_, part, name, pos=(0, 0, 0), rot=(0, 0, 0, 1), **kw):
    d = dict(id=id_, part=part, name=name, pos=[round(float(v), 4) for v in pos], rot=[float(v) for v in rot])
    d.update(kw)
    return d


def assemble(src):
    fp = json.loads((src / "asm" / "final-project.json").read_text())
    bench = json.loads((src / "asm" / "breadboard-build.json").read_text())
    F = {i["id"]: i for i in fp["instances"]}
    B = {i["id"]: i for i in bench["instances"]}
    I = []
    # structure
    I += [inst("stand", "ece-v2-stand", "Stand"), inst("axle", "ece-v2-axle", "Axle"),
          inst("base", "ece-v2-base", "Base ring"), inst("sideR", "ece-v2-side-right", "Right side frame"),
          inst("sideL", "ece-v2-side-left", "Left side frame"),
          inst("skinR", "ece-v2-side-skin-right", "Right side skin"), inst("skinL", "ece-v2-side-skin-left", "Left side skin"),
          inst("skinB", "ece-v2-bottom-skin", "Bottom skin"), inst("ring", "ece-v2-top-ring", "Top ring"), inst("top", "ece-v2-top", "Motor cross (lifts off)"), inst("cap", "ece-v2-cap", "Top cap", on="top.top"),
          inst("panelF", "ece-v2-front-panel", "Front panel"), inst("mask", "ece-v2-eye-mask", "Eye mask", on="panelF.panel"),
          inst("tray1", "ece-v2-tray-power", "Power drawer"), inst("tray2", "ece-v2-tray-electronics", "Top drawer")]
    # bearing stack and bottom compass: v1 heights, unchanged
    for k in ("bearingL", "magnet2", "enc2", "enc2carrier", "enc2e0", "enc2e1"):
        I.append(copy.deepcopy(F[k]))
    I.append(inst("bearingU", "608-2rs-ball-bearing", "Upper 608", (0, V.UP_BOT, 0)))
    # wheel stack, 34 mm higher, riding on the top module
    for k in ("enc", "bldc", "bldcs0", "bldcs1", "bldcs2", "bldcs3"):   # v1's AS5600 screws replaced by the carrier's below
        i = copy.deepcopy(F[k]); i["pos"][1] += DY; i["on"] = "encmount.mount" if k == "enc" else "top.top"; I.append(i)
    for k in ("wheel", "magnet"):
        i = copy.deepcopy(F[k]); i["pos"][1] += DY; I.append(i)        # these ride the rotor (positions are absolute)
    # top AS5600 on its own carrier: board on the carrier's posts, carrier on 2 M3 screws into nuts in the deck
    I.append(inst("encmount", "ece-v2-enc-mount", "AS5600 carrier", on="top.top"))
    for n, (sx, sz) in enumerate(V.corners()):
        I.append(inst(f"encsc{n}", "m2-x-6-self-tapping-screw", "AS5600 screw M2 x 6", (sx * V.ENC_HOLE, V.ENC_PCB_BOT + 1.6, sz * V.ENC_HOLE), on="encmount.mount"))
    for n, s in enumerate(V.signs()):
        I.append(inst(f"encms{n}", "m3-oval-screw-10mm", "Carrier screw M3 x 10 (socket head)", (0, V.EAR_Y0, s * V.MOUNT_SCREW_Z), [1, 0, 0, 0], on="top.top"))
        I.append(inst(f"encmn{n}", "m3-nut", "Carrier nut", (0, V.SIDE_TOP + 2.5 - 1.25, s * V.MOUNT_SCREW_Z), on="top.top"))
    # front panel: OLED, switch
    # both stand portrait, header toward the middle: a quarter turn about z on top of the part's own rotation
    def qz(deg, q):
        h = np.radians(deg) / 2
        a = np.array([0, 0, np.sin(h), np.cos(h)]); x1, y1, z1, w1 = a; x2, y2, z2, w2 = q
        return [w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2]
    oc = -V.OLED_A_TOP + V.OLED_H / 2    # module centre from the lit centre, away from the header: 2.955
    I.append(inst("oled", F["oled"]["part"], "Left eye OLED (0x3C, portrait)", (-V.EYE_X - oc, V.DISP_Y, V.PANEL_Z0 - 1.1),
                  qz(-90, F["oled"]["rot"]), on="panelF.panel"))
    I.append(inst("oled2", F["oled"]["part"], "Right eye OLED (0x3D: address resistor moved; portrait)", (V.EYE_X + oc, V.DISP_Y, V.PANEL_Z0 - 1.1),
                  qz(90, F["oled"]["rot"]), on="panelF.panel", i2c_address="0x3D"))
    I.append(inst("sw", F["sw"]["part"], "Power switch (antenna)", (0, V.SWITCH_Y, 39.5 + (V.PANEL_Z0 - 55.9)), F["sw"]["rot"], on="panelF.panel"))
    # wings: servos flush in the side walls, wings, 8 cells, flush sensor strips, 4 BH1750s
    I.append(inst("servoR", "mg90s-micro-servo", "Right wing servo", (V.E, V.SERVO_Y, 0), [0.707107, 0.707107, 0, 0]))
    I.append(inst("servoL", "mg90s-micro-servo", "Left wing servo", (-V.E, V.SERVO_Y, 0), [0.707107, -0.707107, 0, 0]))
    for n, z in enumerate(V.SERVO_TAB_Z):
        I.append(inst(f"svRs{n}", "m2-screw-8mm", "Servo screw", (V.SERVO_TAB_X - 2.5, V.SERVO_Y, z), [0, 0, 0.707107, 0.707107]))
        I.append(inst(f"svLs{n}", "m2-screw-8mm", "Servo screw", (-V.SERVO_TAB_X + 2.5, V.SERVO_Y, z), [0, 0, -0.707107, 0.707107]))
    zl = [0, 0, 1, 0]
    I.append(inst("wingR", "ece-v2-wing", "Right wing", on="servoR.horn"))
    I.append(inst("wingL", "ece-v2-wing", "Left wing", (0, 2 * V.SERVO_Y, 0), zl, on="servoL.horn"))
    # four cells per wing, 2S2P: cell 1 (inner) and 2 (outer) are the upper string, 3 and 4 the lower one. The left wing is
    # the right one turned over about the front axis.
    names = {1: "inner, upper", 2: "outer, upper", 3: "inner, lower", 4: "outer, lower"}
    for n, (x, y) in zip((1, 3, 2, 4), V.cell_centres()):
        I.append(inst(f"cellR{n}", "am-5412-solar-cell", f"Cell right {names[n]}", (x, y, 2.1), F["cellR1"]["rot"], on="servoR.horn"))
        I.append(inst(f"cellL{n}", "am-5412-solar-cell", f"Cell left {names[n]}", (-x, 2 * V.SERVO_Y - y, 2.1), F["cellL1"]["rot"], on="servoL.horn"))
    # wing sun sensors: two per wing on one I2C bus, the upper board 0x23 and the lower 0x5C.
    # The left wing is the right one turned over about the front axis, so its frame-"upper" board is physically lower.
    for upper in V.SENSORS:
        pos, rot = bh_in_strip(upper)
        for side, u, (p, r) in (("R", upper, (pos, rot)), ("L", not upper, left_of(pos, rot))):
            iid = f"ws{side}{'U' if u else 'D'}"
            nm = f"{'Right' if side == 'R' else 'Left'} wing sun sensor, {'upper (0x23)' if u else 'lower (0x5C)'}"
            I.append(inst(iid, "bh1750-light-sensor-gy-302", nm, p, quat(r), on=f"servo{side}.horn", i2c_address="0x23" if u else "0x5C"))
            for k, (hx, hz) in enumerate(V.BH_HOLES):
                pl, _ = V.sensor_frame(upper)
                sp = pl.from_local_coords((hx, hz, -V.CHIP_GAP - 1.6))
                sp = np.array([sp.X, sp.Y, sp.Z]); srot = np.column_stack([np.array([pl.x_dir.X, pl.x_dir.Y, pl.x_dir.Z]),
                                                                            np.array([pl.z_dir.X, pl.z_dir.Y, pl.z_dir.Z]),
                                                                            -np.array([pl.y_dir.X, pl.y_dir.Y, pl.y_dir.Z])])
                if side == "L":
                    sp, srot = left_of(sp, srot)
                I.append(inst(f"{iid}s{k}", "m2-x-6-self-tapping-screw", "Sensor screw M2 x 5", sp, quat(srot), on=f"servo{side}.horn"))
    # rear sun sensor on the top drawer's rear plate, facing out
    rear_rot = np.column_stack([[-1, 0, 0], [0, 0, -1], [0, -1, 0]])
    z_face = V.DRAWER_REAR + V.PLATE_T + 1.6
    I.append(inst("sun3", "bh1750-light-sensor-gy-302", "Rear sun sensor (0x23, I2C0)",
                  (0, V.REAR_SENSOR_Y - 1.3, z_face + PCB_TOP), quat(rear_rot), on="tray2.tray"))
    # power drawer
    f1 = V.POWER_FLOOR + V.FLOOR_T
    I.append(inst("battery", F["battery"]["part"], "Ovonic 3S 1300 LiPo", (sum(V.PACK_X) / 2, f1, V.PACK_Z[0] + 42.5), on="tray1.tray"))
    I.append(inst("conv", F["conv"]["part"], "5 V buck (centred, IN at the front)", (V.BUCK_C[0], f1, V.BUCK_C[1]), on="tray1.tray"))
    rz90 = [0, 0.707107, 0, 0.707107]
    I.append(inst("fuse_holder", F["fuse_holder"]["part"], "5 A fuse holder", (V.FUSE_C[0], f1, V.FUSE_C[1]), rz90, on="tray1.tray"))
    I.append(inst("fuse", F["fuse"]["part"], "5 A blade fuse", (V.FUSE_C[0], f1, V.FUSE_C[1]), rz90, on="tray1.tray"))
    I.append(inst("xt", F["xt"]["part"], "XT60", (V.XT_C[0], f1, V.XT_C[1]), on="tray1.tray"))
    I.append(inst("rtop", "resistor-1-4-w", "Battery divider 100k (top)", (25.0, f1 + 2, 30.0), on="tray1.tray"))
    # top drawer: both breadboards and everything plugged into them, as on the bench
    for k in ("bb1", "bb2", "pico", "rled", "led", "buzz", "reset", "dsys", "rbot", "rload6", "rser6", "rload5", "rser5", "cbulk"):
        i = copy.deepcopy(B[k]); i["pos"] = list(np.round(np.array(i["pos"]) + T_BB, 4)); i["on"] = "tray2.tray"; I.append(i)
        if k.startswith("rload"):
            i["name"] = i["name"].replace("47R", "22R")        # v2: four cells 2S2P per wing, twice the current
    f2 = V.TOP_FLOOR + V.FLOOR_T + 4.0
    I.append(inst("foc", B["foc"]["part"], "SimpleFOC Mini (board 2 side)", (40.0, f2, 27.0), on="tray2.tray"))
    I.append(inst("imu", B["imu"]["part"], "MPU-6050 (board 1 side)", (-40.0, f2, 27.0), on="tray2.tray"))
    # 1000 uF on board 2's servo rail (was across the buck's output in v1)
    bp13 = np.array([-24.02 + 27.4, 9.5, -2.54 + 2.54]) + T_BB
    I.append(inst("capS", "1000-f-25-v-low-esr-capacitor", "1000 uF on the servo 5 V rail", (bp13[0] + 1.27, bp13[1], bp13[2] + 2.54), on="tray2.tray"))
    # skin screws: M2 countersunk self-tapping into the frame
    for n, (y, z) in enumerate(V.SKIN_SCREWS):
        for sz in V.signs():
            k = f"{n}{sz + 1}"
            I.append(inst(f"skRs{k}", "m2-x-6-self-tapping-screw", "Skin screw M2 x 6 (countersunk)", (V.E, y, sz * z), [0, 0, -0.707107, 0.707107], on="skinR.skin"))
            I.append(inst(f"skLs{k}", "m2-x-6-self-tapping-screw", "Skin screw M2 x 6 (countersunk)", (-V.E, y, sz * z), [0, 0, 0.707107, 0.707107], on="skinL.skin"))
    for n, (x, z) in enumerate(V.BOT_SCREWS):
        I.append(inst(f"skBs{n}", "m2-x-6-self-tapping-screw", "Skin screw M2 x 6 (countersunk)", (x, V.Y0, z), [1, 0, 0, 0], on="skinB.skin"))
    for n, (y, x) in enumerate(V.PANEL_SCREWS):
        for sx in V.signs():
            I.append(inst(f"pfs{n}{sx + 1}", "m2-screw-8mm", "Panel screw M2 x 8 (countersunk self-tapping)", (sx * x, y, V.PANEL_Z1), [0.707107, 0, 0, 0.707107], on="panelF.panel"))
    # screws and nuts that hold the structure
    n = 0
    for sx, sz in V.corners():
        x, z = sx * V.COL_C, sz * V.COL_C
        I.append(inst(f"bs{n}", "m3-oval-screw-25mm", "Base screw M3 x 25", (x, V.Y0 + 1.7, z), [1, 0, 0, 0]))
        I.append(inst(f"bn{n}", "m3-nut", "Base nut", (x, 84.0 - 1.25, z)))
        mx, mz = sx * V.BASE_SIDE_SCREWS[0], sz * V.BASE_SIDE_SCREWS[1]
        I.append(inst(f"bms{n}", "m3-oval-screw-10mm", "Base side screw M3 x 12 (countersunk)", (mx, V.Y0 + V.SKIN_T + 2.4, mz), [1, 0, 0, 0]))
        I.append(inst(f"bmn{n}", "m3-nut", "Base side nut", (mx, V.BASE_SIDE_NUT_Y - 1.25, mz)))
        I.append(inst(f"ts{n}", "m3-oval-screw-20mm", "Top ring screw M3 x 20 (use socket head)", (x, V.DECK_TOP - 2.5, z)))
        cx, cz = sx * V.CAP_SCREW, sz * V.CAP_SCREW
        I.append(inst(f"cs{n}", "m3-oval-screw-20mm", "Cap screw M3 x 20 (use socket head)", (cx, V.CAP_HEAD_Y, cz), on="cap.cap"))
        I.append(inst(f"cn{n}", "m3-nut", "Cap nut", (cx, V.SIDE_TOP + 3.0 - 1.25, cz), on="top.top"))
        kx, kz = sx * V.CROSS_SCREW, sz * V.CROSS_SCREW
        I.append(inst(f"xs{n}", "m3-oval-screw-10mm", "Cross screw M3 x 8 (socket head)", (kx, V.SPOKE_TOP, kz), on="top.top"))
        I.append(inst(f"xn{n}", "m3-nut", "Cross nut", (kx, V.SIDE_TOP + 2.5 - 1.25, kz)))
        rx, rz = sx * V.RING_SIDE_SCREWS[0], sz * V.RING_SIDE_SCREWS[1]
        I.append(inst(f"rs{n}", "m3-oval-screw-10mm", "Top ring side screw M3 x 12 (socket head)", (rx, V.DECK_TOP - 2.5, rz)))
        I.append(inst(f"rn{n}", "m3-nut", "Top ring side nut", (rx, 174.0 - 1.25, rz)))
        I.append(inst(f"tn{n}", "m3-nut", "Top nut", (x, 169.0 - 1.25, z)))
        n += 1
    for k, (y, host) in enumerate(((V.POWER_TAB_Y, "tray1.tray"), (V.TOP_TAB_Y, "tray2.tray"))):
        for sx in V.signs():
            x = sx * V.TAB_SCREW_X
            I.append(inst(f"ds{k}{sx + 1}", "m3-oval-screw-10mm", "Drawer screw M3 x 10", (x, y, V.DRAWER_REAR + 1.7), [-0.707107, 0, 0, 0.707107], on=host))
            I.append(inst(f"dn{k}{sx + 1}", "m3-nut", "Drawer nut", (x, y, -66.0 - 1.25), [0.707107, 0, 0, 0.707107]))
    for k, pts in V.MODULE_POSTS.items():
        for j, (x, z) in enumerate(pts):
            I.append(inst(f"{k}s{j}", "m2-x-6-self-tapping-screw", "Module screw", (x, f2 + 1.6, z), [1, 0, 0, 0], on="tray2.tray"))

    ids = {i["id"] for i in I}
    # wires: v1/bench wires whose ends still exist
    W = []
    drop_inst = {"light", "sun4"}
    for w in bench["wires"]:
        a, b = w["from"].split(".")[0], w["to"].split(".")[0]
        if a in drop_inst or b in drop_inst or w["from"] == "enc2.DIR" or w["to"] == "enc2.DIR":
            continue
        if w["id"] in ("c9", "c10"):
            continue
        w = copy.deepcopy(w)
        on_board = all(e.split(".")[0] in ("bb1", "bb2") for e in (w["from"], w["to"]))
        w["via"] = [list(np.round(np.array(v) + T_BB, 3)) for v in w.get("via", [])] if on_board else []
        if a not in ids or b not in ids:
            raise SystemExit(f"wire {w['id']} ends on a missing instance: {w['from']} {w['to']}")
        W.append(w)
    red, black, blue, yellow, grey = "#ef4444", "#111827", "#3b82f6", "#eab308", "#9ca3af"

    def wire(id_, a, b, color, awg=26):
        W.append(dict(id=id_, **{"from": a, "to": b}, kind="jumper", awg=awg, color=color, via=[]))

    wire("cap1", "capS.P", "bb2.BP13", red, 22); wire("cap2", "capS.N", "bb2.BN13", black, 22)
    wire("e1", "oled2.GND", "bb1.TN7", black); wire("e2", "oled2.VCC", "bb1.TP7", red)
    wire("e3", "oled2.SCL", "bb2.TN7", yellow); wire("e4", "oled2.SDA", "bb2.TP7", blue)
    # wing harnesses: per wing a 3V3 and a GND lead and one software I2C bus (SDA, SCL) to the strip's two sensors
    buses = {"L": ("bb1.J20", "bb1.J19"),    # GP16 / GP17
             "R": ("bb1.J17", "bb1.J16")}    # GP18 / GP19
    for side, vcc, gnd in (("R", "bb1.TP21", "bb1.TN20"), ("L", "bb1.TP22", "bb1.TN21")):
        up, dn = f"ws{side}U", f"ws{side}D"
        wire(f"h{side}v", f"{up}.VCC", vcc, red); wire(f"h{side}g", f"{up}.GND", gnd, black)
        wire(f"h{dn}v", f"{dn}.VCC", f"{up}.VCC", red); wire(f"h{dn}g", f"{dn}.GND", f"{up}.GND", black)
        sda, scl = buses[side]
        wire(f"h{up}d", f"{up}.SDA", sda, blue); wire(f"h{up}c", f"{up}.SCL", scl, yellow)
        wire(f"h{dn}d", f"{dn}.SDA", f"{up}.SDA", blue); wire(f"h{dn}c", f"{dn}.SCL", f"{up}.SCL", yellow)
        wire(f"h{up}a", f"{up}.ADDR", f"{up}.GND", grey); wire(f"h{dn}a", f"{dn}.ADDR", f"{dn}.VCC", grey)
        # the lower string of cells in parallel with the upper one (the upper string is wired as on the bench)
        orange = "#f59e0b"
        wire(f"pc{side}1", f"cell{side}4.NEG", f"cell{side}3.POS", orange)
        wire(f"pc{side}2", f"cell{side}4.POS", f"cell{side}2.POS", "#ec4899")
        wire(f"pc{side}3", f"cell{side}3.NEG", f"cell{side}1.NEG", black)
    return fp, I, W


def inertia(shapes, tmp):
    """Mass and inertia about the axle (y) of everything that turns with the body (not the stand, axle, inner races)."""
    rho, fill = 1.24e-3, 0.62                     # PLA g/mm3; walls plus 15 % infill come to about 60 % solid on these parts
    tot_m, tot_j = 0.0, 0.0
    rows = []
    count = {"ece-v2-wing": 2, "ece-v2-enc-spacer": 4}
    for slug, s in shapes.items():
        if slug in ("ece-v2-stand", "ece-v2-axle"):
            continue
        m = mesh_of(s, BLACK, tmp)
        mass = m.volume * rho * fill
        c = m.center_mass
        jy = (m.moment_inertia[1, 1] + m.volume * (c[0] ** 2 + c[2] ** 2)) * rho * fill
        k = count.get(slug, 1)
        tot_m += mass * k; tot_j += jy * k
        rows.append((slug, mass * k, jy * k))
    # bought parts: mass g, centre (x, z), size across (x, z) as a box
    bought = [("battery 3S 1300", 105, (-39.3, -19.5), (35, 85)), ("buck", 60, (2.5, -15), (44, 70)),
              ("fuse, XT60, leads", 25, (42, 0), (25, 60)), ("2 half breadboards + parts", 110, (0, -27), (110, 83)),
              ("SimpleFOC, MPU", 12, (0, 27), (90, 20)), ("wires", 35, (0, 0), (120, 120)),
              ("OLEDs x2, switch", 17, (0, 68), (30, 5)), ("servos x2", 27, (0, 0), (150, 25)),
              ("cells x8 (5 g each, assumed)", 40, (0, 0), (0, 0)), ("BH1750 x4 on the wing tips", 8, (0, 0), (0, 0)),
              ("motor stator, AS5600, screws", 30, (0, 0), (30, 30)), ("upper 608 outer race, GY-271", 8, (0, 0), (22, 22))]
    for name, g, (cx, cz), (wx, wz) in bought:
        if name.startswith("cells"):
            j = 5 * 4 * (99.6 ** 2 + 135.0 ** 2)                               # four at |x| 99.6 and four at 135
        elif name.startswith("BH1750"):
            j = 2 * 4 * V.SENSOR_X ** 2                                          # 2 g each, two per wing
        elif name.startswith("servos"):
            j = 2 * 13.5 * 62.0 ** 2
        else:
            j = g * ((wx ** 2 + wz ** 2) / 12 + cx ** 2 + cz ** 2)
        tot_m += g; tot_j += j
        rows.append((name, g, j))
    return tot_m, tot_j * 1e-9, rows                                         # g, kg m2


def main():
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    tmp = out / "tmp"; tmp.mkdir()
    shapes = build_parts(out, tmp)
    fp, I, W = assemble(src)
    m, j, rows = inertia(shapes, tmp)
    for name, g, jj in rows:
        print(f"  {name:32} {g:7.1f} g  J {jj * 1e-9:.2e}")
    print(f"body (turning) mass {m:.0f} g, inertia about the axle {j:.2e} kg m2 (v1 sim used 1.24e-3)")
    dyn = copy.deepcopy(fp["dynamics"])
    dyn["body"]["inertia"] = float(f"{j:.3g}")
    dyn["motor"]["volts"] = 11.1
    notes = (Path(HERE / "studio_notes.md").read_text() if (HERE / "studio_notes.md").exists() else "Pat Pat v2.") \
        .replace("{J}", f"{j:.2e}").replace("{M}", f"{m:.0f}")
    doc = dict(slug="v2", name="v2", project="ece", rev=1, instances=I, wires=W, firmware=[], notes=notes, dynamics=dyn)
    (out / "v2.json").write_text(json.dumps(doc, indent=1))
    shutil.rmtree(tmp)
    print(len(I), "instances,", len(W), "wires")


if __name__ == "__main__":
    main()
