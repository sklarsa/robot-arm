"""Place the v0.5 printed parts, hardware, and dummy servos in a pose; check collisions; used for renders."""
import os
import numpy as np
import trimesh
import arm as A

DEG = np.pi / 180


def load(name):
    p = f"print/stl/asm/{name}.stl" if os.path.exists(f"print/stl/asm/{name}.stl") else f"print/stl/{name}.stl"
    return trimesh.load(p, force="mesh")


def box(x0, x1, y0, y1, z0, z1):
    b = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    b.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return b


def mg_dummy(s=0.25):
    far, near = A.MG_SHAFT_TO_FAR, A.MG_SHAFT_FROM_END
    body = box(-far + s, near - s, -A.MG_W / 2 + s, A.MG_W / 2 - s, s, A.MG_BODY_H - s)
    ears = box(-far - A.MG_EAR_OVER + s, near + A.MG_EAR_OVER - s, -A.MG_W / 2 + s, A.MG_W / 2 - s,
               A.MG_EAR_TOP_H - 2.5 + s, A.MG_EAR_TOP_H - s)
    hub = trimesh.creation.cylinder(radius=4.5, height=A.MG_HORN_FACE_H - A.MG_HORN_T - A.MG_BODY_H - 2 * s)
    hub.apply_translation((0, 0, (A.MG_BODY_H + A.MG_HORN_FACE_H - A.MG_HORN_T) / 2))
    disc = trimesh.creation.cylinder(radius=A.MG_HORN_D / 2 - s, height=A.MG_HORN_T - 2 * s)
    disc.apply_translation((0, 0, A.MG_HORN_FACE_H - A.MG_HORN_T / 2))
    return trimesh.util.concatenate([body, ears, hub, disc])


def sg_dummy(s=0.25):
    far, near = A.SG_L - A.SG_SHAFT_FROM_END, A.SG_SHAFT_FROM_END
    ear_over = (A.SG_EAR_SPAN - A.SG_L) / 2
    body = box(-far + s, near - s, -A.SG_W / 2 + s, A.SG_W / 2 - s, s, A.SG_BODY_H - s)
    ears = box(-far - ear_over + s, near + ear_over - s, -A.SG_W / 2 + s, A.SG_W / 2 - s,
               A.SG_EAR_TOP_H - 2.5 + s, A.SG_EAR_TOP_H - s)
    boss = trimesh.creation.cylinder(radius=5.9, height=26.5 - A.SG_BODY_H)
    boss.apply_translation((0, 0, (A.SG_BODY_H + 26.5) / 2))
    spline = trimesh.creation.cylinder(radius=2.4, height=A.SG_HORN_BOTTOM_H - 26.5 - s)
    spline.apply_translation((0, 0, (26.5 + A.SG_HORN_BOTTOM_H - s) / 2))
    return trimesh.util.concatenate([body, ears, boss, spline])


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    c = trimesh.creation.cylinder(radius=r, height=abs(y1 - y0))
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, (1, 0, 0)))
    c.apply_translation((x, (y0 + y1) / 2, z))
    return c


def cyl_z(r, z0, z1, x=0.0, y=0.0):
    c = trimesh.creation.cylinder(radius=r, height=abs(z1 - z0))
    c.apply_translation((x, y, (z0 + z1) / 2))
    return c


def M(R=np.eye(3), t=(0, 0, 0)):
    m = np.eye(4)
    m[:3, :3] = R
    m[:3, 3] = t
    return m


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


CHEEK_R = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])   # left cheeks: printed top face -> outer (-y) face
CHEEK_RR = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])  # right cheeks: printed top face -> outer (+y) face


def pose(yaw=0.0, shoulder=60.0, elbow=-60.0, grip_open=0.0, with_servos=True, hardware=True, table=False):
    parts = {}
    parts["base"] = (load("base"), "base")
    lid = load("base_lid").copy(); lid.apply_translation((0, 0, A.BALLAST_H))
    parts["base_lid"] = (lid, "base")
    if table:
        parts["table"] = (box(-400, 400, -400, 400, -30, -0.05), "base")

    W_tt = M(Rz(yaw * DEG), (0, 0, A.TT_BOTTOM_WORLD))
    tt = load("turntable").copy(); tt.apply_transform(W_tt)
    parts["turntable"] = (tt, "tt")
    it = load("idler_tower").copy(); it.apply_transform(W_tt @ M(np.eye(3), (0, A.yTR_in, A.TT_TOP)))
    parts["idler_tower"] = (it, "tt")

    sz = A.SHOULDER_LOCAL_Z
    W_up = W_tt @ M(np.eye(3), (0, 0, sz)) @ M(Ry(-shoulder * DEG))
    for name, R_, y0 in (("upper_arm_left", CHEEK_R, A.yUL + A.T), ("upper_arm_right", CHEEK_RR, A.yUR - A.T)):
        m = load(name).copy(); m.apply_transform(W_up @ M(R_, (0, y0, 0)))
        parts[name] = (m, "up")
    for i, x in enumerate(A.UP_BRIDGES):
        m = load("bridge_upper").copy()
        m.apply_transform(W_up @ M(CHEEK_RR, (x, A.yUL + A.T, 0)))
        parts[f"bridge_u{i}"] = (m, "up")

    W_fo = W_up @ M(np.eye(3), (A.L1, 0, 0)) @ M(Ry(-elbow * DEG))
    for name, R_, y0 in (("forearm_left", CHEEK_R, A.yFL + A.T), ("forearm_right", CHEEK_RR, A.yFR - A.T)):
        m = load(name).copy(); m.apply_transform(W_fo @ M(R_, (0, y0, 0)))
        parts[name] = (m, "fo")
    for i, x in enumerate(A.FORE_BRIDGES):
        m = load("bridge_fore").copy()
        m.apply_transform(W_fo @ M(CHEEK_RR, (x, A.yFL + A.T, 0)))
        parts[f"bridge_f{i}"] = (m, "fo")

    W_palm = W_fo @ M(np.eye(3), (A.LF, A.FORE_C, 0))
    m = load("palm").copy(); m.apply_transform(W_palm); parts["palm"] = (m, "fo")

    post = load("idler_post").copy()
    post.apply_transform(W_palm @ M(np.eye(3), (A.G2[0], A.G2[1], A.PALM_TOP_Z)))
    parts["idler_post"] = (post, "fo")
    cap = load("idler_cap").copy()
    cap.apply_transform(W_palm @ M(np.eye(3), (A.G2[0], A.G2[1], A.PALM_TOP_Z + A.IDLER_POST_BASE_H + A.IDLER_POST_SHAFT_H)))
    parts["idler_cap"] = (cap, "fo")

    gz = A.PALM_TOP_Z + A.IDLER_POST_BASE_H
    m = load("gear_servo").copy(); m.apply_transform(W_palm @ M(Rz(-grip_open * DEG), (A.G1[0], A.G1[1], gz)))
    parts["gear_servo"] = (m, "g1")
    m = load("gear_idler").copy(); m.apply_transform(W_palm @ M(Rz(grip_open * DEG), (A.G2[0], A.G2[1], gz)))
    parts["gear_idler"] = (m, "g2")

    if hardware:
        e = 0.2
        hw = []
        # Upper-arm bridge M3x12 heads (recessed flush on upper_arm_right to clear idler_tower!)
        for x in A.UP_BRIDGES:
            for zz in (7.5, -7.5):
                hw.append((W_up, cyl_y(2.8, A.yUL - 2.2, A.yUL - e, x, zz), "up"))
        # Forearm bridge (recessed flush on right cheek) + palm M3x12 heads
        for x, zz in [(A.FORE_BRIDGES[0], 7.5), (A.FORE_BRIDGES[0], -7.5)]:
            hw.append((W_fo, cyl_y(2.8, A.yFL - 2.2, A.yFL - e, x, zz), "fo"))
        for p in A.FORE_TIP_HOLES:
            hw.append((W_fo, cyl_y(2.8, A.yFL - 2.2, A.yFL - e, p[0], p[1]), "fo"))
            hw.append((W_fo, cyl_y(2.8, A.yFR + e, A.yFR + 2.2, p[0], p[1]), "fo"))
        # Shoulder pivot M3x12 head outside idler_tower
        hw.append((W_tt @ M(np.eye(3), (0, 0, sz)), cyl_y(2.8, A.yTR_in + A.IDLER_TOWER_T + e, A.yTR_in + A.IDLER_TOWER_T + 2.2, 0, 0), "tt"))
        # Elbow pivot M3x12 head outside upper_arm_right
        hw.append((W_up, cyl_y(2.8, A.yUR + e, A.yUR + 2.2, A.L1, 0), "up"))
        # Cheek horn screws (M2x6 tips protrude 1 mm on inner face of left cheeks)
        for W, y_in in ((W_up, A.yUL + A.T), (W_fo, A.yFL + A.T)):
            ring = trimesh.creation.annulus(r_min=5.0, r_max=9.5, height=1.0)
            ring.apply_transform(M(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]), (0, y_in + 0.5 + e, 0)))
            hw.append((W, ring, "up" if W is W_up else "fo"))
        # Gripper idler M3x12 bottom head (below palm) + M3x8 top head (above idler_cap)
        z_pb = A.PALM_TOP_Z - A.PALM_T
        z_ct = A.PALM_TOP_Z + A.IDLER_POST_BASE_H + A.IDLER_POST_SHAFT_H + 2.0
        hw.append((W_palm, cyl_z(2.8, z_pb - 2.2, z_pb - e, A.G2[0], A.G2[1]), "fo"))
        hw.append((W_palm, cyl_z(2.8, z_ct + e, z_ct + 2.2, A.G2[0], A.G2[1]), "fo"))
        for i, (W, m, g) in enumerate(hw):
            m.apply_transform(W)
            parts[f"hw{i}"] = (m, g)

    if with_servos:
        s = mg_dummy(); s.apply_transform(M(np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]]), (0, 0, A.BASE_FLOOR)))
        parts["servo_base"] = (s, "base")
        R_sh = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]])
        s = mg_dummy(); s.apply_transform(W_tt @ M(R_sh, (0, A.yTL_out - A.MG_EAR_TOP_H, sz)))
        parts["servo_shoulder"] = (s, "tt")
        R_el = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        s = mg_dummy(); s.apply_transform(W_up @ M(R_el, (A.L1, A.yUL - A.MG_EAR_TOP_H, 0)))
        parts["servo_elbow"] = (s, "up")
        s = sg_dummy(); s.apply_transform(W_palm @ M(np.eye(3), (A.G1[0], A.G1[1], A.PALM_TOP_Z - A.PALM_T - A.SG_EAR_TOP_H)))
        parts["servo_grip"] = (s, "fo")
    return parts


def collisions(parts, tol=1.0):
    names = list(parts)
    bad = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = parts[names[i]][0], parts[names[j]][0]
            if a.bounds is not None and (np.any(a.bounds[1] < b.bounds[0]) or np.any(b.bounds[1] < a.bounds[0])):
                continue
            try:
                v = trimesh.boolean.intersection([a, b], engine="manifold").volume
            except Exception:
                v = -1
            if v > tol or v < -0.5:
                bad.append((names[i], names[j], round(v, 1)))
    return bad


if __name__ == "__main__":
    poses = [
        dict(shoulder=90, elbow=-90),
        dict(shoulder=45, elbow=-45),
        dict(shoulder=20, elbow=-75),
        dict(shoulder=110, elbow=-140),
        dict(shoulder=60, elbow=0),
        dict(shoulder=90, elbow=-90, grip_open=30),
        dict(shoulder=150, elbow=-140),
    ]
    for p in poses:
        parts = pose(**p)
        print(p, collisions(parts))
