import sys
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
from assemble import pose, load

COL = {
    "base": (0.30, 0.33, 0.38), "tt": (0.92, 0.55, 0.20), "up": (0.18, 0.52, 0.78),
    "fo": (0.20, 0.66, 0.50), "g1": (0.85, 0.33, 0.35), "g2": (0.85, 0.33, 0.35), "servo": (0.12, 0.12, 0.14),
}


def to_poly(mesh):
    pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(np.asarray(mesh.vertices, dtype=np.float64), deep=True))
    f = np.hstack([np.full((len(mesh.faces), 1), 3), mesh.faces]).astype(np.int64).ravel()
    cells = vtk.vtkCellArray(); cells.SetCells(len(mesh.faces), numpy_to_vtkIdTypeArray(f, deep=True))
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(35); n.Update()
    return n.GetOutput()


def render(items, out, cam_pos, focal, up=(0, 0, 1), size=(1400, 1050), title=None, parallel=False, scale=None, dolly=1.45, reset=True):
    ren = vtk.vtkRenderer(); ren.SetBackground(0.97, 0.97, 0.96); ren.SetBackground2(0.86, 0.88, 0.90); ren.GradientBackgroundOn()
    for mesh, color in items:
        mp = vtk.vtkPolyDataMapper(); mp.SetInputData(to_poly(mesh))
        a = vtk.vtkActor(); a.SetMapper(mp); p = a.GetProperty()
        p.SetColor(*color); p.SetSpecular(0.25); p.SetSpecularPower(25); p.SetAmbient(0.15); p.SetDiffuse(0.85)
        ren.AddActor(a)
    cam = ren.GetActiveCamera(); cam.SetPosition(*cam_pos); cam.SetFocalPoint(*focal); cam.SetViewUp(*up)
    if parallel:
        cam.ParallelProjectionOn()
    else:
        cam.SetViewAngle(28)
    if reset:
        ren.ResetCamera()
    if not reset:
        pass
    elif parallel:
        cam.SetParallelScale(cam.GetParallelScale() * (scale or 0.72))
    else:
        cam.Dolly(dolly)
    ren.ResetCameraClippingRange()
    light = vtk.vtkLight(); light.SetLightTypeToCameraLight(); light.SetPosition(0.5, 1, 1); light.SetIntensity(0.55); ren.AddLight(light)
    if title:
        t = vtk.vtkTextActor(); t.SetInput(title); tp = t.GetTextProperty(); tp.SetFontSize(26); tp.SetColor(0.15, 0.15, 0.15)
        t.SetPosition(24, size[1] - 50); ren.AddActor2D(t)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(*size); w.AddRenderer(ren); w.SetMultiSamples(8); w.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(w); f.Update()
    wr = vtk.vtkPNGWriter(); wr.SetFileName(out); wr.SetInputConnection(f.GetOutputPort()); wr.Write()


HW = (0.72, 0.72, 0.75)


def arm_items(explode=0.0, **kw):
    P = pose(**kw)
    out = []
    for n, (m, g) in P.items():
        c = COL["servo"] if n.startswith("servo_") else (HW if n.startswith("hw") else COL[g])
        if explode:
            m = m.copy()
            off = {"base": 0, "tt": 1, "up": 2, "fo": 3, "g1": 4, "g2": 4}[g] * explode
            if n == "base_lid":
                off = 0.45 * explode
            if n == "idler_tower":
                m.apply_translation((0, explode * 0.5, 0))
            if n.startswith("servo_"):
                off = {"servo_base": 0.5, "servo_shoulder": 1, "servo_elbow": 2, "servo_grip": 3}[n] * explode
                side = {"servo_shoulder": -1, "servo_elbow": -1}.get(n, 0)
                m.apply_translation((0, side * explode * 0.8, 0))
            if n in ("upper_arm_right", "forearm_right"):
                m.apply_translation((0, explode * 0.5, 0))
            m.apply_translation((0, 0, off))
        out.append((m, c))
    return out


if __name__ == "__main__":
    which = sys.argv[1:] or ["all"]
    V = [
        ("renders/view_01_hero.png", dict(yaw=-25, shoulder=70, elbow=-85, grip_open=15),
         dict(cam_pos=(520, -560, 360), focal=(60, 0, 80), title="4-DOF desktop robot arm")),
        ("renders/view_02_side.png", dict(yaw=0, shoulder=90, elbow=-90, grip_open=25),
         dict(cam_pos=(80, -900, 90), focal=(80, 0, 90), title="Side view, shoulder 90 / elbow -90", parallel=True)),
        ("renders/view_03_back.png", dict(yaw=30, shoulder=45, elbow=-30),
         dict(cam_pos=(-480, 420, 420), focal=(40, 0, 90), title="Back view: bolt-on idler tower & recessed M3 cheeks")),
        ("renders/view_04_top.png", dict(yaw=0, shoulder=35, elbow=-35, grip_open=25),
         dict(cam_pos=(90, 0.01, 900), focal=(90, 0, 0), up=(1, 0, 0), title="Top view, gripper open", parallel=True)),
        ("renders/view_05_low_reach.png", dict(yaw=20, shoulder=25, elbow=-60, grip_open=10),
         dict(cam_pos=(600, -380, 260), focal=(100, 0, 50), title="Reaching down toward the desk")),
        ("renders/view_06_tall.png", dict(yaw=-40, shoulder=100, elbow=-20),
         dict(cam_pos=(-300, -650, 300), focal=(0, 0, 160), title="Stretched up (shoulder 100, elbow -20)", dolly=1.1)),
    ]
    for fn, p, c in V:
        if "all" in which or fn in which:
            render(arm_items(**p), fn, **c)
    if "all" in which:
        P = pose(shoulder=0, elbow=0, grip_open=28)
        items = [(m, COL["servo"] if n.startswith("servo_") else (HW if n.startswith("hw") else COL[g])) for n, (m, g) in P.items()
                 if g in ("fo", "g1", "g2")]
        render(items, "renders/view_07_gripper.png", cam_pos=(380, -240, 240), focal=(185, 4, 0), title="Gripper: SG90 + printed idler post (M3x12 + M3x8)")
        P = pose(shoulder=75, elbow=-75)
        items = [(m, COL["servo"] if n.startswith("servo_") else (HW if n.startswith("hw") else COL[g])) for n, (m, g) in P.items()]
        render(items, "renders/view_08_shoulder.png", cam_pos=(-150, -400, 150), focal=(0, -20, 100), title="Shoulder joint close-up", reset=False)
        render(arm_items(explode=55, yaw=0, shoulder=90, elbow=-90, grip_open=10), "renders/view_09_exploded.png",
               cam_pos=(720, -820, 380), focal=(40, 0, 180), title="Exploded view: base, lid, turntable, arm, gripper", size=(1050, 1400), dolly=1.0)
        lay = [
            ("base", (0, 0)), ("base_lid", (180, 0)), ("turntable", (360, 0)), ("idler_tower", (500, 0)),
            ("upper_arm_left", (0, 185)), ("upper_arm_right", (135, 185)),
            ("forearm_left", (0, 230)), ("forearm_right", (90, 230)),
            ("bridge_upper", (180, 230)), ("bridge_fore", (205, 230)),
            ("palm", (265, 185)), ("gear_servo", (265, 255)), ("gear_idler", (265, 300)),
            ("idler_post", (235, 230)), ("idler_cap", (255, 230)),
            ("fit_test", (360, 185)),
        ]
        items = []
        for n, (x, y) in lay:
            m = load(n).copy()
            m.apply_translation((-m.bounds[0][0], -m.bounds[0][1], -m.bounds[0][2]))
            m.apply_translation((x, y, 0))
            items.append((m, (0.18, 0.52, 0.78) if n != "fit_test" else (0.85, 0.33, 0.35)))
        render(items, "renders/view_10_parts.png", cam_pos=(200, -280, 620), focal=(200, 140, 0), title="All printed parts (fit_test in red)")
        ft = load("fit_test").copy(); ft.apply_translation(-ft.bounds[0])
        render([(ft, (0.85, 0.33, 0.35))], "renders/view_11_fit_test.png", cam_pos=(200, -180, 180), focal=(54, 50, 25), title="Fit test (plate 1)")
    if "all" in which or "board" in which:
        import math, trimesh
        from assemble import M, Rz, box
        items = []
        # 16" wide (Y in [-254, +152.4]) x 12" deep (X in [-101.6, +203.2]) x 1" hardwood board
        items.append((box(-101.6, 203.2, -254.0, 152.4, -25.4, 0.0), (0.76, 0.58, 0.38)))
        # Reachable pickup ring (r = 117..192 mm, yaw = -90..+90) clipped to board
        r_in, r_out, n_seg = 117.0, 192.0, 90
        pts_in, pts_out = [], []
        for i in range(n_seg + 1):
            a = math.radians(-90 + 180 * i / n_seg)
            pts_in.append((min(max(r_in * math.cos(a), -101.0), 202.5), min(max(r_in * math.sin(a), -253.0), 151.5)))
            pts_out.append((min(max(r_out * math.cos(a), -101.0), 202.5), min(max(r_out * math.sin(a), -253.0), 151.5)))
        v, f = [], []
        for i in range(n_seg):
            k = len(v)
            p0, p1, q0, q1 = pts_in[i], pts_in[i + 1], pts_out[i], pts_out[i + 1]
            v.extend([[p0[0], p0[1], 0.3], [q0[0], q0[1], 0.3], [q1[0], q1[1], 0.3], [p1[0], p1[1], 0.3]])
            f.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]])
        items.append((trimesh.Trimesh(vertices=v, faces=f), (0.62, 0.78, 0.60)))
        # White PLA Plate 2 + Blue PETG Plate 3; base rotated +55 deg so -x rear chute aims straight at PCB
        P = pose(yaw=-18, shoulder=65, elbow=-80, grip_open=18, with_servos=True, hardware=True, table=False)
        base_rot = M(Rz(math.radians(55)))
        WHITE, BLUE = (0.92, 0.92, 0.91), (0.14, 0.45, 0.80)
        for name, (m, _) in P.items():
            m = m.copy()
            if name in ("base", "base_lid", "servo_base"):
                m.apply_transform(base_rot)
            c = COL["servo"] if name.startswith("servo_") else (HW if name.startswith("hw") else (WHITE if name in ("base", "turntable", "idler_tower") else BLUE))
            items.append((m, c))
        # Raised 3D-printed pcb_mount sled + Adafruit #1606 Full-Size Perma-Proto (157.5 x 50.8 mm) in back-left corner
        # Rotated 180 deg so USB-C (Col 59) exits LEFT edge and servos/barrel (Cols 1-23) face the base chute!
        pcb_cx, pcb_cy = -55.9, -166.05
        sled = load("pcb_mount").copy()
        sled.apply_transform(M(Rz(math.radians(90)), (pcb_cx, pcb_cy, 0.0)))
        items.append((sled, BLUE))
        px0, px1 = pcb_cx - 25.4, pcb_cx + 25.4
        py0, py1 = pcb_cy - 78.74, pcb_cy + 78.74
        pcb_z = 8.4
        items.append((box(px0, px1, py0, py1, pcb_z, pcb_z + 1.6), (0.10, 0.42, 0.22)))
        # Barrel screw terminal + 1000 uF cap + 4x servo headers + 4x divider blocks + socketed ESP32-C6 (USB-C off left edge)
        items.append((box(px0 + 4, px0 + 18, py1 - 24, py1 - 2, pcb_z + 1.6, pcb_z + 13.6), (0.12, 0.48, 0.20)))
        cap = trimesh.creation.cylinder(radius=5.0, height=16.0)
        cap.apply_translation((px0 + 13, py1 - 32, pcb_z + 1.6 + 8.0))
        items.append((cap, (0.12, 0.14, 0.22)))
        for i in range(4):
            hy = py1 - 45 - i * 10.2
            items.append((box(px0 + 13, px0 + 17, hy - 3.5, hy + 3.5, pcb_z + 1.6, pcb_z + 10.5), (0.15, 0.15, 0.17)))
            items.append((box(px1 - 19, px1 - 11, hy - 3, hy + 3, pcb_z + 1.6, pcb_z + 4.5), (0.76, 0.65, 0.42)))
        items.append((box(px0 + 12, px1 - 12, py0 + 2, py0 + 56, pcb_z + 1.6, pcb_z + 9.6), (0.15, 0.15, 0.17)))
        items.append((box(px0 + 11, px1 - 11, py0 + 1, py0 + 57, pcb_z + 9.6, pcb_z + 11.4), (0.10, 0.12, 0.15)))
        items.append((box(px0 + 17, px1 - 17, py0 + 34, py0 + 50, pcb_z + 11.4, pcb_z + 14.5), HW))
        items.append((box(px0 + 22, px1 - 22, py0 - 2, py0 + 6, pcb_z + 11.4, pcb_z + 14.8), HW))
        render(items, "renders/view_board_layout.png",
               cam_pos=(640, -540, 490), focal=(45, -50, 35),
               title="16x12 in hardwood board: White PLA + Blue PETG arm + Perma-Proto Sled (91% pickup zone)",
               size=(1400, 1000))
        render(items, "renders/view_board_top.png",
               cam_pos=(50, -50.8, 920), focal=(50, -50.8, 0), up=(-1, 0, 0),
               title="Top-down layout: Base 6 in from right / 4 in from back, Perma-Proto Sled in back-left",
               size=(1300, 1000), parallel=True)
    print("done")
