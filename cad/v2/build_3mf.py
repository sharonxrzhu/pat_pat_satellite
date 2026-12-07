"""Bambu Studio print project for Pat Pat v2: every printed part, no supports anywhere, settings tuned against stringing.

Run from cad/:
    uv run -q --with build123d==0.14.0 --with trimesh python -c "import sys; sys.path.insert(0, 'v2'); import sat_v2; sat_v2.build('v2/build')"
    uv run -q --with trimesh python v2/build_3mf.py
Check it slices:  /Applications/BambuStudio.app/Contents/MacOS/BambuStudio --slice 0 --outputdir <dir> v2/print/pat-pat-v2.3mf

Printer P1P, 0.4 nozzle, Textured PEI, Generic PLA, 0.20 mm Standard. The STLs from sat_v2.build() are already turned to
their print orientation (see PARTS there): every part lies on a flat face and its pockets open upward.

v1 came out stringy. Changes against stringing (and what to do off the printer):
  - dry the filament first (PLA that has sat out a few weeks strings at any setting): 55 C for 6 h, or the P1P bed at 65 C
    under a box
  - nozzle 210 C, not 220 (first layer stays 220 for adhesion)
  - retraction 1.0 mm (0.8), wipe on, 2 mm
  - z hop 0.2 mm only when crossing (Auto Lift), not 0.4: tall hops pull long hairs on the P1P
  - travel avoids crossing perimeters (reduce_crossing_wall), so strings end up inside the part, not across windows
  - no supports at all, so nothing to pull off and no support-to-part strings
"""
import json, zipfile
from pathlib import Path
import numpy as np, trimesh

HERE = Path(__file__).parent
CAD = HERE.parent
TEMPLATE = CAD / "print-20261206" / "ece-reprint-20261206-bambu.3mf"
PROFILES = Path("/Applications/BambuStudio.app/Contents/Resources/profiles/BBL/process")
PROCESS = "0.20mm Standard @BBL P1P"
STL = HERE / "build"
OUT = HERE / "print" / "pat-pat-v2.3mf"
PLATE_STRIDE = 256 * 1.2                                      # Bambu lays plates out in a grid 307.2 mm apart


def rz(deg):
    return trimesh.transformations.rotation_matrix(np.radians(deg), [0, 0, 1])


# name, stl, turn about z on the bed, plate, bed centre x, y, object settings
BRIM = dict(brim_type="outer_only", brim_width="5")
PARTS = [
    ("base", "base", 0, 1, 128, 128, {}),
    ("side_right", "side_right", 90, 2, 68, 128, {}),
    ("side_left", "side_left", 90, 2, 188, 128, {}),
    ("top", "top", 0, 3, 128, 128, {}),
    ("tray_power", "tray_power", 0, 4, 128, 70, {}),
    ("tray_electronics", "tray_electronics", 0, 4, 128, 190, {}),
    ("front_panel", "front_panel", 0, 5, 128, 188, dict(ironing_type="no ironing")),
    ("wing_right", "wing", 0, 5, 70, 66, {}),
    ("wing_left", "wing", 0, 5, 175, 66, {}),
    ("axle", "axle", 0, 5, 240, 66, BRIM),
    ("eye_mask", "eye_mask", 0, 6, 128, 215, dict(ironing_type="top", layer_height="0.12")),
    ("stand", "stand", 0, 6, 128, 110, {}),
    ("enc_mount", "enc_mount", 0, 6, 225, 110, {}),
    ("side_skin_right", "side_skin_right", 90, 7, 68, 128, {}),
    ("side_skin_left", "side_skin_left", 90, 7, 188, 128, {}),
    ("bottom_skin", "bottom_skin", 0, 8, 128, 128, {}),
    ("top_cap", "top_cap", 0, 9, 128, 128, {}),
    ("top_ring", "top_ring", 0, 10, 128, 128, {}),
]
PLATES = {1: "grey: base ring", 2: "grey: side walls", 3: "grey: motor cross", 4: "grey: both drawers",
          5: "white: front panel, wings, axle", 6: "black: eye mask, stand, AS5600 carrier",
          7: "grey: both side skins", 8: "grey: bottom skin", 9: "grey: top cap", 10: "grey: top ring"}
GLOBAL = dict(wall_loops="3", sparse_infill_density="15%", sparse_infill_pattern="gyroid", top_shell_layers="5",
              bottom_shell_layers="4", enable_support="0", brim_type="no_brim", seam_position="aligned",
              elefant_foot_compensation="0.15", reduce_crossing_wall="1", reduce_infill_retraction="1",
              ironing_flow="10%", ironing_spacing="0.15", ironing_speed="30")
FILAMENT = dict(nozzle_temperature="210", retraction_length="1.0", wipe="1", wipe_distance="2", z_hop="0.2",
                z_hop_types="Auto Lift", retract_when_changing_layer="1")


def resolve(name):
    d = json.loads((PROFILES / f"{name}.json").read_text())
    base = resolve(d["inherits"]) if d.get("inherits") else {}
    base.update(d)
    return base


def settings(template):
    cfg = json.loads(template)
    prof = resolve(PROCESS)
    skip = {"type", "name", "inherits", "from", "setting_id", "instantiation", "description", "compatible_printers",
            "compatible_printers_condition", "version"}
    for k, v in prof.items():
        if k in cfg and k not in skip:
            cfg[k] = v
    cfg["print_settings_id"] = cfg["default_print_profile"] = PROCESS
    changed = []
    for k, v in {**GLOBAL, **FILAMENT}.items():
        if k not in cfg:
            raise SystemExit(f"setting {k} not in the template")
        if isinstance(cfg[k], list):
            v = [v] * len(cfg[k])
        if cfg[k] != v:
            changed.append(k)
        cfg[k] = v
    dts = cfg.get("different_settings_to_system", ["", "", ""])
    dts[0] = ";".join(sorted(set(changed)))
    cfg["different_settings_to_system"] = dts
    return json.dumps(cfg, indent=4)


def col_row(plate):
    """Bambu's plate grid: ceil(sqrt(n)) columns (its compute_colum_count), rows going towards -y."""
    n = len(PLATES)
    cols = int(np.ceil(np.sqrt(n) - 1e-9))
    return (plate - 1) % cols, (plate - 1) // cols


def mesh_xml(m):
    v = "".join(f'<vertex x="{a:.4f}" y="{b:.4f}" z="{c:.4f}"/>' for a, b, c in m.vertices)
    t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
    return f"<mesh><vertices>{v}</vertices><triangles>{t}</triangles></mesh>"


def main():
    with zipfile.ZipFile(TEMPLATE) as z:
        files = {n: z.read(n) for n in z.namelist()}
    objs, items, cfg_objs, plates, boxes = [], [], [], {}, {}
    for i, (name, stl, turn, plate, bx, by, opts) in enumerate(PARTS, 1):
        m = trimesh.load(STL / f"{stl}.stl")
        m.merge_vertices()
        m.apply_transform(rz(turn))
        lo, hi = m.bounds
        m.apply_translation(-lo)
        size = hi - lo
        local = (bx - size[0] / 2, by - size[1] / 2, bx + size[0] / 2, by + size[1] / 2)
        assert local[0] >= 3 and local[1] >= 3 and local[2] <= 253 and local[3] <= 253, (name, local)
        assert not (local[0] < 18 and local[1] < 28), f"{name} in the P1P's no-go corner"
        for other, ob in boxes.get(plate, []):
            gap = max(ob[0] - local[2], local[0] - ob[2], ob[1] - local[3], local[1] - ob[3])
            assert gap >= 4, f"{name} too close to {other} ({gap:.1f} mm)"
        boxes.setdefault(plate, []).append((name, local))
        print(f"{name:17} plate {plate}  {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:5.1f} mm  watertight={m.is_watertight}")
        x, y = local[0] + col_row(plate)[0] * PLATE_STRIDE, local[1] - col_row(plate)[1] * PLATE_STRIDE
        objs.append(f'<object id="{i}" type="model">{mesh_xml(m)}</object>')
        items.append(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x:.3f} {y:.3f} 0" printable="1"/>')
        meta = "".join(f'<metadata key="{k}" value="{v}"/>' for k, v in opts.items())
        cfg_objs.append(f'<object id="{i}"><metadata key="name" value="{name}"/><metadata key="extruder" value="1"/>{meta}'
                        f'<part id="1" subtype="normal_part"><metadata key="name" value="{name}"/></part></object>')
        plates.setdefault(plate, []).append(i)
    plate_xml = "".join(
        f'<plate><metadata key="plater_id" value="{p}"/><metadata key="plater_name" value="{PLATES[p]}"/><metadata key="locked" value="false"/>'
        + "".join(f'<model_instance><metadata key="object_id" value="{o}"/><metadata key="instance_id" value="0"/>'
                  f'<metadata key="identify_id" value="{1000 + o}"/></model_instance>' for o in ids) + "</plate>"
        for p, ids in sorted(plates.items()))
    model = files["3D/3dmodel.model"].decode()
    head = model[:model.index("<resources>")]
    files["3D/3dmodel.model"] = (head + "<resources>" + "".join(objs) + "</resources><build>" + "".join(items) + "</build></model>").encode()
    files["Metadata/model_settings.config"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>' + "".join(cfg_objs) + plate_xml + "</config>").encode()
    files["Metadata/project_settings.config"] = settings(files["Metadata/project_settings.config"].decode()).encode()
    for n in [n for n in files if n.startswith("Metadata/plate_") or n.endswith(".gcode")]:
        del files[n]                                                   # stale thumbnails and gcode from the template
    OUT.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(OUT, "w", zipfile.ZIP_DEFLATED) as z:
        for n, b in files.items():
            z.writestr(n, b)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
