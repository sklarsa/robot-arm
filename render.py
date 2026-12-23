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
         dict(cam_pos=(520, -560, 360), focal=(60, 0, 80), title="v0.5 lean arm with weighted ballast base")),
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
               cam_pos=(720, -820, 380), focal=(40, 0, 180), title="Exploded v0.5: weighted ballast base, lid, turntable, arm, gripper", size=(1050, 1400), dolly=1.0)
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
        render(items, "renders/view_10_parts.png", cam_pos=(200, -280, 620), focal=(200, 140, 0), title="All v0.5 printed parts (fit_test in red)")
        ft = load("fit_test").copy(); ft.apply_translation(-ft.bounds[0])
        render([(ft, (0.85, 0.33, 0.35))], "renders/view_11_fit_test.png", cam_pos=(200, -180, 180), focal=(54, 50, 25), title="Fit test v0.5 (plate 1)")
    print("done")
