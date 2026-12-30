"""Arrange STLs onto 256 x 256 mm print plates. Writes print/plates/plate_N.3mf and plate_N.stl."""
import itertools
import os
import numpy as np
import trimesh

BED = 256.0
os.makedirs("print/plates", exist_ok=True)


def part(name):
    m = trimesh.load(f"print/stl/{name}.stl", force="mesh")
    m.apply_translation(-m.bounds[0])
    return m


def place(name, x, y, center=False):
    m = part(name)
    if center:
        m.apply_translation((-m.extents[0] / 2, -m.extents[1] / 2, 0))
    m.apply_translation((x, y, 0))
    return name, m


PLATES = {
    1: [
        place("fit_test", 12, 12),
        place("horn_shims", 132, 12),
    ],
    2: [
        place("base", 85, 85, center=True),
        place("turntable", 191, 191, center=True),
        place("idler_tower", 192, 24),
    ],
    3: [],
    "fix": [
        place("upper_arm_right", 20, 20),
        place("idler_tower", 20, 70),
        place("gear_servo", 80, 70),
    ],
}

# Plate 3: base_lid (with palm nested inside its 105 mm center hole) + arm cheeks, bridges, gears, idler post & cap
p3 = PLATES[3]
p3.append(place("base_lid", 86, 86, center=True))
p3.append(place("palm", 86, 86, center=True))
p3.append(place("upper_arm_left", 12, 176))
p3.append(place("forearm_left", 144, 176))
p3.append(place("upper_arm_right", 12, 214))
p3.append(place("forearm_right", 144, 214))
p3.append(place("gear_servo", 178, 12))
p3.append(place("gear_idler", 178, 50))
p3.append(("bridge_upper_1", place("bridge_upper", 178, 92)[1]))
p3.append(("bridge_upper_2", place("bridge_upper", 198, 92)[1]))
p3.append(("bridge_fore", place("bridge_fore", 218, 92)[1]))
p3.append(place("idler_post", 178, 126))
p3.append(place("idler_cap", 198, 126))

all_ok = True
for n, items in PLATES.items():
    lo = np.min([m.bounds[0] for _, m in items], axis=0)
    hi = np.max([m.bounds[1] for _, m in items], axis=0)
    inb = bool(lo[0] >= 0 and lo[1] >= 0 and hi[0] <= BED and hi[1] <= BED and abs(lo[2]) < 1e-6)
    clash = []
    for (a, ma), (b, mb) in itertools.combinations(items, 2):
        if np.any(ma.bounds[1][:2] + 2 < mb.bounds[0][:2]) or np.any(mb.bounds[1][:2] + 2 < ma.bounds[0][:2]):
            continue
        v = trimesh.boolean.intersection([ma, mb], engine="manifold").volume
        if v > 0.01:
            clash.append((a, b, round(v, 2)))
    if not inb or clash:
        all_ok = False
    scene = trimesh.Scene()
    for name, m in items:
        scene.add_geometry(m, node_name=name, geom_name=name)
    scene.export(f"print/plates/plate_{n}.3mf")
    trimesh.util.concatenate([m for _, m in items]).export(f"print/plates/plate_{n}.stl")
    print(f"plate_{n}: ok={inb and not clash} lo={np.round(lo,1).tolist()} hi={np.round(hi,1).tolist()} clash={clash}")
if not all_ok:
    raise SystemExit(1)
