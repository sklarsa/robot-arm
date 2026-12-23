"""Coupled elbow limit sweep (v0.5): for each shoulder angle, the lowest elbow angle at which no part of the
forearm/gripper touches the base, turntable, idler tower, base servo or a table plane raised by TABLE_MARGIN,
checked across gripper openings (0..35 in 5 deg steps) and yaw (0, 90, -90).
Usage: uv run --python 3.12 --with trimesh --with manifold3d python3 limits.py"""
import json
import sys
import numpy as np
import trimesh
import assemble as AS

TABLE_MARGIN = 5.0
_cache = {}
_orig_load = AS.load


def cached_load(name):
    if name not in _cache:
        _cache[name] = _orig_load(name)
    return _cache[name]


AS.load = cached_load

MOVING = ("forearm_left", "forearm_right", "palm", "idler_post", "idler_cap", "gear_servo", "gear_idler", "servo_grip")
SLAB = trimesh.creation.box(extents=(800, 800, 30))
SLAB.apply_translation((0, 0, TABLE_MARGIN - 15))


def hits(s, e, g, yaw):
    P = AS.pose(yaw=yaw, shoulder=s, elbow=e, grip_open=g, table=False)
    fixed = [P[k][0] for k in ("base", "base_lid", "turntable", "idler_tower", "servo_base")] + [SLAB]
    mov = [m for n, (m, grp) in P.items() if n in MOVING or n.startswith("bridge_f") or (n.startswith("hw") and grp == "fo")]
    for a in mov:
        for b in fixed:
            if np.any(a.bounds[1] < b.bounds[0]) or np.any(b.bounds[1] < a.bounds[0]):
                continue
            if trimesh.boolean.intersection([a, b], engine="manifold").volume > 0.01:
                return True
    return False


lo, hi = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (0, 180)
res = {}
for s in range(lo, hi + 1, 5):
    emin = -140
    for e in range(-140, 1, 5):
        bad = any(hits(s, e, g, yaw) for yaw in (0, 90) for g in (0, 15, 25, 35))
        if bad:
            emin = e + 5
    res[str(s)] = emin
    print(f"sh={s:3d} -> el_min={emin:4d}", flush=True)

if lo == 0 and hi == 180:
    out = {
        "method": "limits.py v0.5: L1=85 LF=45, gripper 0/15/25/35, yaw 0 and 90, table margin 5 mm",
        "elbow_min_by_shoulder": res,
    }
    json.dump(out, open("limits.json", "w"), indent=1)
    print("Wrote limits.json")
else:
    json.dump(res, open(f"limits_{lo}_{hi}.json", "w"), indent=1)
