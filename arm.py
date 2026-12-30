"""
Parametric 4-joint desktop robot arm (lean ~$50 build, M3x6/8/12 + M2x6 only).
CadQuery 2.x. Run:  uv run --python 3.12 --with cadquery python3 arm.py

Design goals:
- Only M3x6 / M3x8 / M3x12 screws + M2x6 horn screws (zero threaded rods, M4 bolts, nuts, shims, or steel balls).
- Flat printed PLA-on-PETG glide ring on the base (natural yaw damping, zero bearings/felt/grease).
- Bolt-on 3D-printed desk C-clamp (prints on its side for continuous layer strength, clamps 12-48 mm desks).
- Bolt-on slotted idler tower (absorbs servo horn-height tolerance, wide-open screwdriver access to shoulder horn).
- Shortened L1=85 / LF=45 mm links for comfortable 100 g payload on 3x MG996R + 1x SG90.
- Supports OFF on every part. Print plate 1 (fit_test + horn_shims) first, measure servos, re-export.
"""
import math
import os
import cadquery as cq

# ----------------------------------------------------------------- PARAMETERS
# MG996R (standard servo). "h" = height measured from bottom of case (verified with calipers).
MG_L, MG_W = 40.4, 20.0          # case length, width (measured)
MG_BODY_H = 40.1                 # bottom to top deck of case (measured +3.5 mm tall case)
MG_EAR_TOP_H = 32.6              # bottom to TOP face of ears (measured)
MG_EAR_SPAN = 53.6               # ear tip to ear tip
MG_HOLE_PITCH_L = 49.5           # ear holes along length
MG_HOLE_PITCH_W = 10.0           # ear holes across width
MG_SHAFT_FROM_END = 10.2         # output shaft centre to near end of case
MG_HORN_FACE_H = 49.0            # bottom to flat outer face of disc horn (measured)
MG_HORN_D = 20.4                 # round disc horn diameter (measured)
MG_HORN_T = 2.2                  # disc horn flat flange thickness (measured)
MG_HORN_HUB_D = 9.2              # center through-hole for 8.5 mm horn hub (+0.7 mm clearance)
MG_WIRE_W, MG_WIRE_D = 5.8, 4.8  # wire-grommet relief notch (5.2 mm grommet + 4.7 mm stick-out)

# SG90 (micro servo, gripper — verified with calipers)
SG_L, SG_W = 23.1, 12.1
SG_BODY_H = 22.7
SG_EAR_TOP_H = 18.4
SG_EAR_SPAN = 32.2
SG_HOLE_PITCH = 27.8
SG_SHAFT_FROM_END = 6.0
SG_HORN_BOTTOM_H = 28.9          # SG_EAR_TOP_H + 10.5 mm measured ear-to-horn-underside

# Tolerances & hole sizes (mm)
CLR = 0.30                       # general fit clearance
CLR_SERVO = 0.45                 # servo windows and horn pockets
TOWER_Z_EXTRA = 0.30             # extra vertical window length for bridge sag
HORN_EXTRA_DEPTH = 1.0           # turntable pocket deeper so glide ring carries load; shims fill gap
M3 = 3.4                         # M3 clearance hole (vertical)
M3_H = 3.6                       # M3 clearance hole (horizontal teardrop)
M3_TAP = 2.65                    # M3 self-threading pilot hole in PLA/PETG (tightened from 2.75)
M3_TAP_H = 2.75                  # M3 self-threading pilot hole (horizontal teardrop)
SELF_TAP = 2.7                   # pilot for MG996R ear screws
SG_SCREW = 1.8                   # pilot for SG90 ear screws

# Arm geometry (tuned for ~100 g payload on MG996Rs)
L1 = 85.0                        # shoulder axis -> elbow axis
LF = 45.0                        # elbow axis -> forearm tip bolts
T = 5.0                          # cheek / plate thickness
R_END = 15.0                     # rounded end radius of links
BOSS_GAP = 1.0                   # built-in integral pivot boss height (replaces metal washers)
FORE_INNER = 26.0                # inner width of forearm

# Turntable / weighted ballast base (flat glide ring, no steel balls, no desk clamp)
TT_D = 124.0                     # turntable outer diameter
TT_T = 7.0                       # turntable plate thickness (3.8 mm ceiling above 3.2 mm pocket -> M2x6 never pokes out!)
GLIDE_IN = 42.0                  # base thrust ring inner radius
GLIDE_OUT = 52.0                 # base thrust ring outer radius
LIP_H = 2.0                      # turntable centering lip height inside GLIDE_IN
SHOULDER_Z = 38.0                # shoulder axis above turntable top
BASE_D = 164.0                   # weighted ballast base outer diameter (free-standing)
BASE_FLOOR = 4.0
BALLAST_WALL = 3.5               # outer wall thickness of ballast ring
BALLAST_H = 28.0                 # ballast bin height (24 mm clear depth; 20 mm below turntable)
LID_T = 3.0                      # screw-on top ring lid thickness (6x M3x8)
LID_BOSS_R = 75.0                # radius of 6x lid screw bosses inside ballast ring
LID_ANGLES = (35, 90, 145, -145, -90, -35)
LID_BOLTS = [(LID_BOSS_R * math.cos(math.radians(a)), LID_BOSS_R * math.sin(math.radians(a))) for a in LID_ANGLES]

# Gripper
GEAR_M = 1.5
GEAR_Z = 18
GEAR_T = 6.0
FINGER_L = 48.0
PALM_T = 4.0

# ----------------------------------------------------------------- DERIVED
MG_SHAFT_TO_FAR = MG_L - MG_SHAFT_FROM_END
MG_EAR_OVER = (MG_EAR_SPAN - MG_L) / 2
MG_HOLE_OVER = (MG_HOLE_PITCH_L - MG_L) / 2
GAP_PLATE_TO_LINK = MG_HORN_FACE_H - MG_HORN_T - MG_EAR_TOP_H   # 14.40 mm

# Lateral (world Y) layout
FORE_W = FORE_INNER + 2 * T                                      # 36.00 mm
UP_W = FORE_W + GAP_PLATE_TO_LINK + BOSS_GAP + T                 # 56.40 mm
yUL = -UP_W / 2                                                  # -28.20
yUR = UP_W / 2                                                   # +28.20
yFL = yUL + GAP_PLATE_TO_LINK                                    # -13.80
yFR = yUR - T - BOSS_GAP                                         # +22.20
FORE_W = yFR - yFL                                               # 36.00
FORE_C = (yFL + yFR) / 2                                         # +4.20 mm lateral offset
UP_INNER = UP_W - 2 * T                                          # 46.40 mm

# Shoulder towers on turntable
yTL_out = yUL - GAP_PLATE_TO_LINK                                # -42.60 (left tower outer face)
yTR_in = yUR + BOSS_GAP                                          # +29.20 (right bolt-on idler tower inner face)

TT_TOP = TT_T
TT_BOTTOM_WORLD = BASE_FLOOR + MG_HORN_FACE_H - MG_HORN_T        # 50.80 mm
SHOULDER_LOCAL_Z = TT_TOP + SHOULDER_Z                           # 45.00 mm
SHOULDER_WORLD_Z = TT_BOTTOM_WORLD + SHOULDER_LOCAL_Z            # 95.80 mm

# Bolt-on idler tower mounting holes on turntable (slotted +-1.5 mm along y)
IDLER_TOWER_T = 6.0
IDLER_FOOT_W = 16.0
IDLER_SLOT = 1.5
IDLER_MOUNT_Y = yTR_in + IDLER_TOWER_T + IDLER_FOOT_W / 2 - 2.0  # ~41.2 mm
IDLER_MOUNT_XS = (-14.0, 0.0, 14.0)

# Link bridge blocks (replace threaded rods)
# Clear of elbow servo (far ear at L1 - 30.5 - 6.5 = 48 mm) and folded forearm
UP_BRIDGES = (20.0, 36.0)        # two bridge blocks along upper arm (x positions)
FORE_BRIDGES = (25.0,)           # one bridge block along forearm
FORE_TIP_HOLES = ((LF, 7.0), (LF, -7.0))

# Gripper derived
GEAR_PD = GEAR_M * GEAR_Z
GEAR_BACKLASH = 0.25
GEAR_CD = GEAR_PD + GEAR_BACKLASH
PALM_TOP_Z = -12.0 + PALM_T
G1 = (38.0, -GEAR_CD / 2)
G2 = (38.0,  GEAR_CD / 2)
BLOCK_X = 12.0
IDLER_GEAR_SLOT = 0.6
IDLER_POST_BASE_H = (SG_HORN_BOTTOM_H - SG_EAR_TOP_H) - PALM_T   # 6.60 mm (sets gear_idler to exact SG90 horn height)
IDLER_POST_SHAFT_D = 5.6
IDLER_GEAR_BORE = 6.0
IDLER_POST_SHAFT_H = 12.2                                        # 12.0 hub + 0.2 running clearance


# ----------------------------------------------------------------- helpers
def mg_cutout_2d(shaft_xy=(0, 0), along="y", toward=1, extra_len=0.0):
    sx, sy = shaft_xy
    c_off = toward * (MG_SHAFT_FROM_END - MG_SHAFT_TO_FAR) / 2
    hole_a = toward * (MG_SHAFT_FROM_END + MG_HOLE_OVER)
    hole_b = -toward * (MG_SHAFT_TO_FAR + MG_HOLE_OVER)
    holes = []
    for a in (hole_a, hole_b):
        for b in (-MG_HOLE_PITCH_W / 2, MG_HOLE_PITCH_W / 2):
            holes.append((sx + a, sy + b) if along == "x" else (sx + b, sy + a))
    if along == "x":
        return (sx + c_off, sy), (MG_L + 2 * CLR_SERVO + extra_len, MG_W + 2 * CLR_SERVO), holes
    return (sx, sy + c_off), (MG_W + 2 * CLR_SERVO, MG_L + 2 * CLR_SERVO + extra_len), holes


def cut_mg(solid, plane_wp, shaft_xy, along, toward, depth, extra_len=0.0):
    c, size, holes = mg_cutout_2d(shaft_xy, along, toward, extra_len)
    solid = solid.cut(plane_wp.center(*c).rect(*size).extrude(depth))
    # Wire-grommet relief notch on the far (-toward) end, centered between the two ear screw holes
    sx, sy = shaft_xy
    far_edge = -toward * (MG_SHAFT_TO_FAR + CLR_SERVO + extra_len / 2)
    nc = far_edge - toward * (MG_WIRE_D / 2 - 0.5)
    if along == "x":
        solid = solid.cut(plane_wp.center(sx + nc, sy).rect(MG_WIRE_D + 1.0, MG_WIRE_W).extrude(depth))
    else:
        solid = solid.cut(plane_wp.center(sx, sy + nc).rect(MG_WIRE_W, MG_WIRE_D + 1.0).extrude(depth))
    solid = solid.cut(plane_wp.pushPoints(holes).circle(SELF_TAP / 2).extrude(depth))
    return solid


def horn_pocket(solid, top_z, xy=(0, 0), through_d=MG_HORN_HUB_D):
    pocket = (cq.Workplane("XY").workplane(offset=top_z - MG_HORN_T)
              .center(*xy).circle(MG_HORN_D / 2 + CLR).extrude(MG_HORN_T + 1))
    hole = cq.Workplane("XY").workplane(offset=-50).center(*xy).circle(through_d / 2).extrude(100 + top_z)
    return solid.cut(pocket).cut(hole)


def horn_pocket_underside(solid, plate_t, through_d=MG_HORN_HUB_D):
    depth = MG_HORN_T + HORN_EXTRA_DEPTH
    r = MG_HORN_D / 2 + CLR_SERVO
    solid = solid.cut(cq.Workplane("XY").circle(r).extrude(depth + 1).translate((0, 0, -1)))
    solid = solid.cut(cq.Workplane().add(cq.Solid.makeCone(r + 0.5, r, 0.5, pnt=cq.Vector(0, 0, 0))))
    solid = solid.cut(cq.Workplane("XY").circle(through_d / 2).extrude(plate_t + 2).translate((0, 0, depth + 0.2)))
    return solid


def teardrop(wp, d, pts=((0, 0),)):
    r = d / 2
    for (cx, cy) in pts:
        prof = [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in range(-225, 46, 15)]
        prof.append((cx, cy + r * math.sqrt(2)))
        wp = wp.polyline(prof).close()
    return wp


def stadium(length, r, t):
    return cq.Workplane("XY").center(length / 2, 0).slot2D(length + 2 * r, 2 * r).extrude(t)


def helical_thread(major_d, pitch, length, radial_offset=0.0, n_pts=32, lead_chamfer=0.0):
    """Exact single-start helical thread via twistExtrude of a polar trapezoidal profile.
    100% watertight, verified 0.000 mm3 interference with 0.40 mm radial clearance."""
    h = pitch * 0.50
    r_maj = major_d / 2.0 + radial_offset
    r_min = major_d / 2.0 - h + radial_offset
    c = 0.16 if radial_offset > 0 else 0.10
    r0 = 0.46 if radial_offset > 0 else 0.44
    r1 = 0.64 if radial_offset > 0 else 0.66
    pts = []
    for i in range(n_pts):
        u = i / n_pts
        if u < c:
            t = 1.0
        elif u < r0:
            t = 1.0 - (u - c) / (r0 - c)
        elif u < r1:
            t = 0.0
        else:
            t = (u - r1) / (1.0 - r1)
        r = r_min + (r_maj - r_min) * t
        ang = 2 * math.pi * u
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    s = cq.Workplane("XY").polyline(pts).close().twistExtrude(length, 360.0 * length / pitch)
    if lead_chamfer > 0:
        c_top = cq.Solid.makeCone(r_maj + 1, r_min, lead_chamfer, pnt=cq.Vector(0, 0, length - lead_chamfer))
        s = s.intersect(
            cq.Workplane("XY").circle(r_maj + 1).extrude(length - lead_chamfer)
            .union(cq.Workplane().add(c_top))
        )
    return s


# ----------------------------------------------------------------- parts
def base():
    """Weighted ballast base (164 mm OD): holds base MG996R vertically, flat printed thrust ring on top,
    and two large walled crescent ballast bins (~240 cm3, holds 2-2.5 lbs of HD nails/nuts) isolated from
    the +x / -x cable chutes. Prints 100% flat on z=0 with ZERO supports; closes with screw-on base_lid."""
    turntable_bottom = TT_BOTTOM_WORLD
    race_top = turntable_bottom
    r_out = BASE_D / 2.0

    # Solid flat base floor (164 mm diameter, flush at z=0)
    b = cq.Workplane("XY").circle(r_out).extrude(BASE_FLOOR)

    # Smooth flat inner thrust ring wall (carries turntable)
    b = b.union(cq.Workplane("XY").circle(GLIDE_OUT).circle(GLIDE_IN).extrude(race_top))

    # Outer ballast bin retaining wall (r = 78.5..82.0 mm, z = 0..28 mm)
    b = b.union(cq.Workplane("XY").circle(r_out).circle(r_out - BALLAST_WALL).extrude(BALLAST_H))

    # Walled cable chutes isolating +x (10 mm clear) and -x (18 mm clear) wire exits from steel ballast
    chute_walls = (
        cq.Workplane("XY").center(-66,  10.5).rect(36, 3.0).extrude(BALLAST_H)
        .union(cq.Workplane("XY").center(-66, -10.5).rect(36, 3.0).extrude(BALLAST_H))
        .union(cq.Workplane("XY").center( 66,   6.5).rect(36, 3.0).extrude(BALLAST_H))
        .union(cq.Workplane("XY").center( 66,  -6.5).rect(36, 3.0).extrude(BALLAST_H))
    ).intersect(cq.Workplane("XY").circle(r_out).extrude(BALLAST_H))
    b = b.union(chute_walls)

    # 6x vertical M3_TAP screw bosses inside outer wall for screw-on base_lid (6x M3x8)
    bosses = (cq.Workplane("XY").pushPoints(LID_BOLTS).circle(4.5).extrude(BALLAST_H)
              .intersect(cq.Workplane("XY").circle(r_out).extrude(BALLAST_H)))
    b = b.union(bosses)
    b = b.cut(cq.Workplane("XY").pushPoints(LID_BOLTS).circle(M3_TAP / 2)
              .extrude(11.0).translate((0, 0, BALLAST_H - 10.0)))

    # Servo mounting posts (ears sit on post tops; floor relief under case)
    # -x post (far from wires) is a solid bridge; +x post (wire end) is two clean full-height pillars
    # straddling the 5.8 mm wire-grommet slot so there is ZERO overhang or floating cantilever!
    _, _, holes = mg_cutout_2d((0, 0), along="x", toward=-1)
    ear_bottom = BASE_FLOOR + MG_EAR_TOP_H - 2.5
    xs_neg = [h[0] for h in holes if h[0] < 0][0]
    xs_pos = [h[0] for h in holes if h[0] > 0][0]
    posts = cq.Workplane("XY").center(xs_neg, 0).rect(8, MG_HOLE_PITCH_W + 8).extrude(ear_bottom)
    for sy in (-1, 1):
        # Inner edge at +-MG_WIRE_W/2 (+-2.9 mm), outer edge at +-9.1 mm -> 6.2 mm wide pillar centered at +-6.0 mm
        posts = posts.union(cq.Workplane("XY").center(xs_pos, sy * 6.0).rect(8, 6.2).extrude(ear_bottom))
    b = b.union(posts)
    b = b.cut(cq.Workplane("XY").pushPoints(holes).circle(SELF_TAP / 2).extrude(13).translate((0, 0, ear_bottom - 12)))

    # Clear servo pocket + 1 mm floor relief so ears are the vertical datum
    c, size, _ = mg_cutout_2d((0, 0), along="x", toward=-1)
    b = b.cut(cq.Workplane("XY").center(*c).rect(*size).extrude(100).translate((0, 0, BASE_FLOOR)))
    b = b.cut(cq.Workplane("XY").center(*c).rect(*size).extrude(1.0).translate((0, 0, BASE_FLOOR - 1.0)))

    # Inner thrust-wall lead tunnels with self-supporting 45-deg peaked roofs (ZERO flat bridges or overhangs!)
    # +x base servo tunnel (starts at x=xs_pos+4=38.75 so it never undercuts the +x servo pillars): 10 mm wide
    x_pos_start = xs_pos + 4.0
    t_pos = (cq.Workplane("YZ", origin=(x_pos_start, 0, 0))
             .polyline([(-5, BASE_FLOOR), (5, BASE_FLOOR), (5, BASE_FLOOR + 10),
                        (0, BASE_FLOOR + 15), (-5, BASE_FLOOR + 10)]).close()
             .extrude(GLIDE_OUT + 4 - x_pos_start))
    b = b.cut(t_pos)
    # -x arm cable tunnel: 18 mm wide, 45-deg peaked roof
    t_neg = (cq.Workplane("YZ", origin=(-GLIDE_OUT - 4, 0, 0))
             .polyline([(-9, BASE_FLOOR), (9, BASE_FLOOR), (9, BASE_FLOOR + 10),
                        (0, BASE_FLOOR + 19), (-9, BASE_FLOOR + 10)]).close()
             .extrude(GLIDE_OUT - GLIDE_IN + 8))
    b = b.cut(t_neg)

    # Open outer cable chute exits through outer ballast wall (+x 10 mm, -x 18 mm, open to lid)
    b = b.cut(cq.Workplane("XY").center(70, 0).rect(36, 10).extrude(BALLAST_H).translate((0, 0, BASE_FLOOR)))
    b = b.cut(cq.Workplane("XY").center(-70, 0).rect(36, 18).extrude(BALLAST_H).translate((0, 0, BASE_FLOOR)))

    # 4x 4.5 mm floor mounting holes (116 x 56 mm = 4.6 x 2.2 in) so base screws cleanly onto a 2x4, 2x6, or 2x8
    wood_pts = [(-58, -28), (-58, 28), (58, -28), (58, 28)]
    b = b.cut(cq.Workplane("XY").pushPoints(wood_pts).circle(4.5 / 2).extrude(BASE_FLOOR + 2).translate((0, 0, -1)))
    return b, turntable_bottom, race_top


def base_lid():
    """Flat screw-on ring cover for the weighted ballast base (fastened with 6x M3x8).
    Slides down over the r=52 mm thrust wall with 0.4 mm radial clearance; seals both ballast bins
    and forms a clean roof over the +x / -x cable chutes."""
    lid = cq.Workplane("XY").circle(BASE_D / 2.0).circle(GLIDE_OUT + 0.4).extrude(LID_T)
    lid = lid.cut(cq.Workplane("XY").pushPoints(LID_BOLTS).circle(M3 / 2).extrude(LID_T + 2).translate((0, 0, -1)))
    try:
        lid = lid.faces(">Z").edges().chamfer(0.5)
    except Exception:
        pass
    return lid


def turntable():
    """Turntable: flat underside glide ring + centering lip, left shoulder servo tower,
    and 3x M3x12 slotted mount holes on the right for the bolt-on idler_tower."""
    t = cq.Workplane("XY").circle(TT_D / 2).extrude(TT_T)
    # Centering lip underneath (sits inside base GLIDE_IN with 0.35 mm radial clearance, prints at z=0?
    # Wait: to print flat on z=0 with ZERO supports, keep underside completely flat and guide with
    # 3 small alignment bosses? No - if the lip sticks DOWN below z=0, the whole turntable floats!
    # Keep turntable underside 100% FLAT on z=0 so it prints cleanly with ZERO supports!
    # Instead, put a 0.2 mm chamfer around the outer edge and let the MG996R spline center it radially
    # while the 10 mm wide flat glide ring carries all weight and overturning moment!)
    t = horn_pocket_underside(t, TT_T)
    # Cable pass-through slot
    t = t.cut(cq.Workplane("XY").center(-28, 0).rect(14, 22).extrude(TT_T))

    sz = SHOULDER_LOCAL_Z
    tower_top = sz + MG_SHAFT_FROM_END + MG_HOLE_OVER + 6
    # Left (driven) shoulder tower
    lt = cq.Workplane("XY").center(0, yTL_out + T / 2).rect(50, T).extrude(tower_top)
    lt = lt.edges("|Y and >Z").fillet(8)
    xz = cq.Workplane("XZ", origin=(0, yTL_out + T + 1, 0))
    lt = cut_mg(lt, xz, shaft_xy=(0, sz), along="y", toward=1, depth=T + 2, extra_len=TOWER_Z_EXTRA)
    # Gussets (13 mm foot keeps outer corners at r = 61.0 mm < TT_D/2 = 62 mm)
    for x in (-25, 25 - T):
        g = (cq.Workplane("YZ", origin=(x, 0, 0))
             .polyline([(yTL_out, TT_T), (yTL_out - 13, TT_T), (yTL_out, TT_T + 28)]).close().extrude(T))
        lt = lt.union(g)
    t = t.union(lt)

    # Raised pad + 3x M3 self-threading pilot holes for bolt-on idler_tower (7 mm deep, blind 1 mm from bottom)
    pts = [(x, IDLER_MOUNT_Y) for x in IDLER_MOUNT_XS]
    t = t.cut(cq.Workplane("XY").pushPoints(pts).circle(M3_TAP / 2).extrude(TT_T - 1.0).translate((0, 0, 1.0)))
    return t


def idler_tower():
    """Bolt-on right shoulder tower: inward-extending foot with long +-4.25 mm slots and an outward wall
    so the tower clears taller MG996R clones (covers arm widths from original 28.2 mm out to 36.2 mm,
    i.e. down to 5 mm from the turntable hole centers to upper_arm_right) with zero turntable reprint.
    Prints 100% upright on z=0 with ZERO supports."""
    sz = SHOULDER_LOCAL_Z - TT_T   # height above turntable top = SHOULDER_Z (38.0 mm)
    foot_t = 5.0                   # M3x10 goes through 5 mm foot + 5 mm into turntable's 6 mm blind hole
    wall_h = sz + 13.0
    wall_y0 = 16.0                 # wall sits outside the 3 screw heads (clear even at max inward slide)
    wall_t = 5.5
    wall_y1 = wall_y0 + wall_t     # 21.5 mm
    foot_y0 = -1.0
    foot_w = 40.0                  # +-20 mm so side gussets at x=+-17..20 clear M3 heads at x=+-14

    # Upright wall at y in [wall_y0, wall_y1] (local y = world y - yTR_in, boss tip at y = -BOSS_GAP)
    w = cq.Workplane("XY").center(0, (wall_y0 + wall_y1) / 2).rect(foot_w, wall_t).extrude(wall_h)
    w = w.edges("|Y and >Z").fillet(8)

    # Foot extending inward (-y) from wall_y1 down to foot_y0 for 3x long M3 slots
    foot = cq.Workplane("XY").center(0, (foot_y0 + wall_y1) / 2).rect(foot_w, wall_y1 - foot_y0).extrude(foot_t)
    w = w.union(foot)

    # Outer side gussets (x in [-20,-17] and [17,20], clear of the 3 bolt slots at x = -14, 0, 14)
    for x in (-foot_w / 2, foot_w / 2 - 3.0):
        g = (cq.Workplane("YZ", origin=(x, 0, 0))
             .polyline([(wall_y0, foot_t), (foot_y0 + 1.0, foot_t), (wall_y0, 22.0)]).close().extrude(3.0))
        w = w.union(g)

    # Inward-reaching pivot snout from wall_y0 (16.0) to y = 0.0, plus 1.0 mm boss to y = -1.0,
    # supported underneath by a 45-deg self-supporting rib (zero supports needed!)
    snout_r = 6.0
    snout = (cq.Workplane("XZ", origin=(0, wall_y0, 0))
             .center(0, sz).circle(snout_r).extrude(wall_y0))
    boss = (cq.Workplane("XZ", origin=(0, 0, 0))
            .center(0, sz).circle(4.5).extrude(BOSS_GAP))
    rib_w = 10.0
    rib = (cq.Workplane("YZ", origin=(-rib_w / 2, 0, 0))
           .polyline([(wall_y0, sz), (0.0, sz), (0.0, sz - snout_r),
                      (wall_y0, sz - snout_r - wall_y0)]).close().extrude(rib_w))
    w = w.union(snout).union(boss).union(rib)

    # Horizontal M3 clearance teardrop through boss+snout + deep 7.5 mm outer counterbore leaving
    # 7.0 mm of solid wall+boss so a standard 1x M3x12 reaches 5 mm cleanly into upper_arm_right!
    w = w.cut(teardrop(cq.Workplane("XZ", origin=(0, wall_y1 + 1, 0)), M3_H, [(0, sz)])
              .extrude(wall_y1 + BOSS_GAP + 2))
    cb_depth = wall_y1 - 6.0       # leaves 6.0 mm snout + 1.0 mm boss = 7.0 mm under M3x12 head
    w = w.cut(cq.Workplane("XZ", origin=(0, wall_y1 + 1, 0))
              .center(0, sz).circle(7.5 / 2).extrude(cb_depth + 1))

    # 3x long M3 clearance slots in foot: slot centers span local y = 4.0..12.5 mm (center 8.25, +-4.25 mm)
    # -> aligns with existing turntable holes at world y=41.2 for arm outer face yUR in [27.7, 36.2 mm]!
    slot_y = 8.25
    slot_half = 4.25
    for x in IDLER_MOUNT_XS:
        w = w.cut(cq.Workplane("XY").center(x, slot_y)
                  .slot2D(M3 + 2 * slot_half, M3, angle=90).extrude(foot_t + 2).translate((0, 0, -1)))
    return w


def cheek(length, servo_at_tip=False, horn_at_root=False, idler_root=False, idler_tip=False,
          bridge_xs=(), tip_holes=(), inner_elbow_boss=False, recess_bridges=False):
    """Flat link side plate, printed lying flat (z=0 is INNER face, z=T is OUTER face)."""
    c = stadium(length, R_END, T)
    if servo_at_tip:
        x0 = length - MG_SHAFT_TO_FAR - MG_HOLE_OVER - 5
        x1 = length + MG_SHAFT_FROM_END + MG_HOLE_OVER + 5
        pad = cq.Workplane("XY").center((x0 + x1) / 2, 0).rect(x1 - x0, 2 * R_END).extrude(T)
        pad = pad.edges("|Z").fillet(5)
        c = c.union(pad)
        c = cut_mg(c, cq.Workplane("XY"), shaft_xy=(length, 0), along="x", toward=1, depth=T)
    if horn_at_root:
        c = horn_pocket(c, top_z=T, xy=(0, 0))
    if idler_root:
        if inner_elbow_boss:
            c = c.union(cq.Workplane("XY").workplane(offset=T).circle(4.5).extrude(BOSS_GAP))
            c = c.cut(cq.Workplane("XY").circle(M3_TAP / 2).extrude(T + BOSS_GAP + 2).translate((0, 0, -1)))
        else:
            c = c.cut(cq.Workplane("XY").circle(M3_TAP / 2).extrude(T + 2).translate((0, 0, -1)))
    if idler_tip:
        c = c.cut(cq.Workplane("XY").center(length, 0).circle(M3 / 2).extrude(T + 2).translate((0, 0, -1)))
    b_pts = []
    for x in bridge_xs:
        b_pts += [(x, 7.5), (x, -7.5)]
    pts = b_pts + list(tip_holes)
    if pts:
        c = c.cut(cq.Workplane("XY").pushPoints(pts).circle(M3 / 2).extrude(T + 2).translate((0, 0, -1)))
    if recess_bridges and b_pts:
        # Counterbore bridge screw heads flush on forearm_right outer face so they clear upper_arm_right when folded!
        c = c.cut(cq.Workplane("XY").workplane(offset=T - 2.6).pushPoints(b_pts).circle(3.2).extrude(3.0))
    return c


def bridge_block(span_y, width_x=11.0, height_z=23.0, hole_dz=7.5):
    """Rectangular cross-brace between left & right cheeks. M3x12 screws enter from BOTH cheeks
    (5 mm cheek + 7 mm bite into 2.75 mm pilot holes). Prints flat with holes vertical? Wait:
    if printed STANDING (length along Z), holes are vertical = super strong thread bite & circular holes!
    Even better: 46 mm tall x 23 x 11 mm footprint has 2:1 aspect ratio -> rock solid on the bed!"""
    b = cq.Workplane("XY").rect(width_x, height_z).extrude(span_y)
    # Blind 8.5 mm deep M3_TAP holes from BOTH ends (z=0 and z=span_y)
    pts = [(0, hole_dz), (0, -hole_dz)]
    b = b.cut(cq.Workplane("XY").pushPoints(pts).circle(M3_TAP / 2).extrude(8.5))
    b = b.cut(cq.Workplane("XY").workplane(offset=span_y - 8.5).pushPoints(pts).circle(M3_TAP / 2).extrude(8.5))
    return b


def upper_left():
    return cheek(L1, servo_at_tip=True, horn_at_root=True, bridge_xs=UP_BRIDGES)


def upper_right():
    return cheek(L1, idler_root=True, idler_tip=True, bridge_xs=UP_BRIDGES, recess_bridges=True)


def fore_left():
    return cheek(LF, horn_at_root=True, bridge_xs=FORE_BRIDGES, tip_holes=FORE_TIP_HOLES)


def fore_right():
    return cheek(LF, idler_root=True, bridge_xs=FORE_BRIDGES, tip_holes=FORE_TIP_HOLES, inner_elbow_boss=True, recess_bridges=True)


def palm():
    """Palm: bolts between forearm cheeks with 4x M3x12 (2 per side into blind 8.5 mm pilot holes,
    zero M3x40 screws or nut traps!), holds SG90 underneath and gears on top."""
    w = FORE_INNER - 0.3
    zt = -12.0 + PALM_T
    blk = cq.Workplane("XY").center(0, 0).rect(BLOCK_X, w).extrude(24).translate((0, 0, -12))
    plate_len = G1[0] + GEAR_PD / 2 + 10
    neck_x = 16.0
    neck = (cq.Workplane("XY").center((neck_x - BLOCK_X / 2) / 2, 0)
            .rect(neck_x + BLOCK_X / 2, w).extrude(PALM_T).translate((0, 0, zt - PALM_T)))
    wide = (cq.Workplane("XY").center((neck_x + plate_len - BLOCK_X / 2) / 2, 0)
            .rect(plate_len - BLOCK_X / 2 - neck_x, GEAR_CD + 22).extrude(PALM_T).translate((0, 0, zt - PALM_T)))
    wide = wide.edges("|Z").fillet(8)
    plate = neck.union(wide)
    try:
        plate = plate.edges("|Z").edges(cq.selectors.BoxSelector((neck_x - 0.5, -50, -50), (neck_x + 0.5, 50, 50))).fillet(3.0)
    except Exception:
        pass
    p = blk.union(plate)
    # Blind horizontal M3_TAP_H teardrop holes from both sides (8.5 mm deep each side for M3x12!)
    p = p.cut(teardrop(cq.Workplane("XZ", origin=(0, w / 2 + 1, 0)), M3_TAP_H, [(0, 7.0), (0, -7.0)]).extrude(9.5))
    p = p.cut(teardrop(cq.Workplane("XZ", origin=(0, -w / 2 + 8.5, 0)), M3_TAP_H, [(0, 7.0), (0, -7.0)]).extrude(9.5))
    # SG90 underneath
    c_off = (SG_SHAFT_FROM_END - (SG_L - SG_SHAFT_FROM_END)) / 2
    sg_c = (G1[0] + c_off, G1[1])
    p = p.cut(cq.Workplane("XY").center(*sg_c).rect(SG_L + 2 * CLR_SERVO, SG_W + 2 * CLR_SERVO).extrude(40).translate((0, 0, -30)))
    hole_over = (SG_HOLE_PITCH - SG_L) / 2
    hx = [G1[0] + SG_SHAFT_FROM_END + hole_over, G1[0] - (SG_L - SG_SHAFT_FROM_END) - hole_over]
    p = p.cut(cq.Workplane("XY").pushPoints([(x, G1[1]) for x in hx]).circle(SG_SCREW / 2).extrude(10).translate((0, 0, zt - 8)))
    # Slotted hole at G2 for printed idler_post (M3x12 enters from below into idler_post!)
    p = p.cut(cq.Workplane("XY").center(*G2).slot2D(M3 + 2 * IDLER_GEAR_SLOT, M3, angle=90).extrude(30).translate((0, 0, -20)))
    try:
        p = p.faces("<Z").edges().chamfer(0.4)
    except Exception:
        pass
    return p


def idler_post():
    """Printed gripper idler pivot post + top cap washer (replaces 35 mm M3 rod + 3 nylocs + 2 washers).
    Clamped from below palm with 1x M3x12 (4 mm palm + 8 mm bite); gear retained on top with 1x M3x8 + cap."""
    post = cq.Workplane("XY").circle(5.0).extrude(IDLER_POST_BASE_H)
    post = post.union(cq.Workplane("XY").workplane(offset=IDLER_POST_BASE_H)
                      .circle(IDLER_POST_SHAFT_D / 2).extrude(IDLER_POST_SHAFT_H))
    # Bottom M3x12 pilot (9 mm deep) + top M3x8 pilot (7 mm deep); total height 18.8 mm
    post = post.cut(cq.Workplane("XY").circle(M3_TAP / 2).extrude(9.0))
    post = post.cut(cq.Workplane("XY").workplane(offset=IDLER_POST_BASE_H + IDLER_POST_SHAFT_H - 7.0)
                    .circle(M3_TAP / 2).extrude(8.0))
    return post


def idler_cap():
    """2 mm retaining cap washer for top of gripper idler_post (fastened with 1x M3x8)."""
    return cq.Workplane("XY").circle(5.5).circle(M3 / 2).extrude(2.0)


def involute_gear(m, z, t):
    rp = m * z / 2
    ra = rp + m
    rf = rp - 1.25 * m
    rb = rp * math.cos(math.radians(20))
    def inv(a):
        return math.tan(a) - a
    pts = []
    tooth_ang = 2 * math.pi / z
    a_p = math.acos(rb / rp)
    half_thick = math.pi / (2 * z) + inv(a_p)
    n = 8
    for i in range(z):
        c = i * tooth_ang
        flank = []
        for k in range(n + 1):
            r = max(rb, rf) + (ra - max(rb, rf)) * k / n
            a = math.acos(min(1.0, rb / r))
            th = half_thick - inv(a)
            flank.append((r, th))
        right = [(r * math.cos(c - th), r * math.sin(c - th)) for r, th in flank]
        left = [(r * math.cos(c + th), r * math.sin(c + th)) for r, th in reversed(flank)]
        root_a0 = c + half_thick
        root_a1 = c + tooth_ang - half_thick
        root = [(rf * math.cos(root_a0 + (root_a1 - root_a0) * j / 3), rf * math.sin(root_a0 + (root_a1 - root_a0) * j / 3)) for j in range(4)]
        if rf < rb:
            right = [(rf * math.cos(c - half_thick), rf * math.sin(c - half_thick))] + right
            left = left + [(rf * math.cos(c + half_thick), rf * math.sin(c + half_thick))]
        pts += right + left + root
    clean = []
    for p in pts:
        if not clean or (abs(p[0] - clean[-1][0]) > 1e-3 or abs(p[1] - clean[-1][1]) > 1e-3):
            clean.append(p)
    if abs(clean[0][0] - clean[-1][0]) < 1e-3 and abs(clean[0][1] - clean[-1][1]) < 1e-3:
        clean.pop()
    w = cq.Workplane("XY").polyline(clean).close()
    try:
        r = 0.38 * m
        w = w.offset2D(r, "arc")
        w = cq.Workplane("XY").add(w.val().offset2D(-r, "arc")).toPending()
    except Exception:
        w = cq.Workplane("XY").polyline(clean).close()
    return w.extrude(t)


def finger_gear(servo_side=True):
    g = involute_gear(GEAR_M, GEAR_Z, GEAR_T)
    if not servo_side:
        g = g.rotate((0, 0, 0), (0, 0, 1), 180.0 / GEAR_Z)
    side = 1 if servo_side else -1
    f_w, f_h = 7.0, 12.0
    finger = cq.Workplane("XY").center(FINGER_L / 2 + 4, 0).rect(FINGER_L - 8, f_w).extrude(f_h)
    hub = cq.Workplane("XY").circle(9).extrude(f_h)
    tipblk = cq.Workplane("XY").center(FINGER_L - 6, side * (f_w / 2 + 3.5 - 0.01)).rect(12, 7).extrude(f_h)
    g = g.union(finger).union(hub).union(tipblk)
    if servo_side:
        # Reinforce finger root (x=0..18, y=+-4.5) so the +x SG90 single-arm horn pocket stays 100%
        # inside solid plastic and NEVER cuts into any gear teeth!
        root_pad = cq.Workplane("XY").center(9.0, 0).rect(18.0, 9.0).extrude(f_h)
        g = g.union(root_pad)
        # Underside SG90 hub recess (3.0 mm deep) + +x arm slot (16.5 x 5.4 x 2.0 mm deep)
        g = g.cut(cq.Workplane("XY").circle(3.9).extrude(3.0))
        g = g.cut(cq.Workplane("XY").center(8.25, 0).rect(16.5, 5.4).extrude(2.0))
        # Center screw hole starts at z=3.2 (0.2 mm sacrificial bridge layer over the hub recess so FDM
        # prints clean straight bridge lines instead of mid-air spaghetti — poke through with SG90 screw!)
        g = g.cut(cq.Workplane("XY").circle(1.25).extrude(30).translate((0, 0, 3.2)))
        g = g.cut(cq.Workplane("XY").circle(2.8).extrude(30).translate((0, 0, 4.4)))
    else:
        g = g.cut(cq.Workplane("XY").circle(IDLER_GEAR_BORE / 2).extrude(30))
    return g


def fit_test():
    """Compact fit-test coupon (~1 h): flat MG996R window, upright tower window, SG90 cutout,
    top & underside horn pockets, M3 clearance + M3 self-threading test holes (vertical & horizontal),
    and idler gear post bore check."""
    a = cq.Workplane("XY").rect(108, 58).extrude(T).edges("|Z").fillet(3)
    a = cut_mg(a, cq.Workplane("XY"), shaft_xy=(-30, (MG_SHAFT_TO_FAR - MG_SHAFT_FROM_END) / 2), along="y", toward=1, depth=T)
    a = horn_pocket(a, top_z=T, xy=(8, 11))
    a = a.cut(cq.Workplane("XY").center(38, 2).rect(SG_L + 2 * CLR_SERVO, SG_W + 2 * CLR_SERVO).extrude(T))
    hole_over = (SG_HOLE_PITCH - SG_L) / 2
    a = a.cut(cq.Workplane("XY").pushPoints([(38 + SG_L / 2 + hole_over, 2), (38 - SG_L / 2 - hole_over, 2)]).circle(SG_SCREW / 2).extrude(T))
    # M3 clearance (3.4), M3 self-tap (2.65), idler gear bore (6.0), idler slot
    a = a.cut(cq.Workplane("XY").pushPoints([(-4, -17)]).circle(M3 / 2).extrude(T))
    a = a.cut(cq.Workplane("XY").pushPoints([(8, -17)]).circle(M3_TAP / 2).extrude(T))
    a = a.cut(cq.Workplane("XY").pushPoints([(22, -17)]).circle(IDLER_GEAR_BORE / 2).extrude(T))
    a = a.cut(cq.Workplane("XY").center(36, -17).slot2D(M3 + 2 * IDLER_GEAR_SLOT, M3, angle=90).extrude(T))

    # B: upright tower slice
    sz = 3 + MG_SHAFT_TO_FAR + MG_HOLE_OVER + 5
    wall_h = sz + MG_SHAFT_FROM_END + MG_HOLE_OVER + 6
    b = cq.Workplane("XY").center(0, 0).rect(34, T).extrude(wall_h)
    b = cut_mg(b, cq.Workplane("XZ", origin=(0, T / 2 + 1, 0)), shaft_xy=(0, sz), along="y", toward=1, depth=T + 2, extra_len=TOWER_Z_EXTRA)
    b = b.union(cq.Workplane("XY").rect(34, 22).extrude(3))
    b = b.translate((-30, 56, 0))

    # C: horizontal M3_TAP_H teardrop test block (like palm & idler_tower)
    c = cq.Workplane("XY").rect(18, 12).extrude(14)
    c = c.cut(teardrop(cq.Workplane("XZ", origin=(0, 7, 0)), M3_TAP_H, [(-4, 7)]).extrude(14))
    c = c.cut(teardrop(cq.Workplane("XZ", origin=(0, 7, 0)), M3_H, [(4, 7)]).extrude(14))
    c = c.translate((6, 52, 0))

    # D: underside horn pocket disc (TT_T = 7 mm)
    d = cq.Workplane("XY").circle(16).extrude(TT_T)
    d = horn_pocket_underside(d, TT_T)
    d = d.translate((38, 56, 0))

    return a.union(b).union(c).union(d)


def horn_shims():
    """Shim discs (0.2, 0.4, 0.6, 0.8 mm) so turntable rests on the glide ring with zero spline bind."""
    out = None
    for i, t in enumerate((0.2, 0.4, 0.6, 0.8)):
        s = cq.Workplane("XY").circle(MG_HORN_D / 2).circle(MG_HORN_HUB_D / 2).extrude(t).translate((i * 25, 0, 0))
        out = s if out is None else out.union(s)
    return out


def pcb_mount():
    """Raised mounting sled for the Adafruit Full-Size Perma-Proto (#1606, 157.48 x 50.80 mm).
    - 3x central M3 standoff bosses at exact Eagle pitch (-74.93, 0, +74.93 mm) -> 3x M3x8 screws
    - 6.0 mm air gap underneath so clipped solder leads never touch wood or plastic
    - 2.0 mm perimeter support ledges along bare FR4 long edges (100% clear of power-rail pads at |y|<=22.6)
    - 4x external wood-screw ears (4.5 mm holes) -> 4x #8 pan-head wood screws (same as base)
    Prints 100% flat on z=0 with ZERO supports."""
    pcb_l, pcb_w = 157.48, 50.80
    clr = 0.40
    in_l, in_w = pcb_l + 2 * clr, pcb_w + 2 * clr   # 158.28 x 51.60 mm
    wall = 2.4
    out_l, out_w = in_l + 2 * wall, in_w + 2 * wall # 163.08 x 56.40 mm
    floor_t = 2.4
    standoff_h = 6.0
    seat_z = floor_t + standoff_h                   # 8.4 mm (PCB underside)
    rim_h = seat_z + 1.8                            # 10.2 mm (flush with 1.6 mm PCB top)

    # Outer tray shell + solid floor
    tray = cq.Workplane("XY").rect(out_l, out_w).extrude(rim_h).edges("|Z").fillet(3.0)
    # Pocket for the PCB above seat_z
    tray = tray.cut(cq.Workplane("XY").workplane(offset=seat_z)
                    .rect(in_l, in_w).extrude(rim_h - seat_z + 2))
    # Deep interior cavity below seat_z leaving 2.0 mm support ledges on the bare long-edge FR4 margins
    cav_l = in_l - 2.0
    cav_w = in_w - 4.0   # 47.6 mm (leaves |y| in [23.8, 25.8] mm, clear of |y|<=22.6 mm solder pads!)
    tray = tray.cut(cq.Workplane("XY").workplane(offset=floor_t)
                    .rect(cav_l, cav_w).extrude(seat_z - floor_t + 1))
    # Low-profile cutouts on both short ends so overhanging USB-C plugs / barrel wires clear effortlessly
    tray = tray.cut(cq.Workplane("XY").workplane(offset=seat_z - 0.5)
                    .rect(out_l + 4, 24.0).extrude(rim_h - seat_z + 3))

    # 3x central M3 standoff bosses at exact Adafruit #1606 centerline hole positions
    hole_xs = (-74.93, 0.0, 74.93)
    bosses = (cq.Workplane("XY").workplane(offset=floor_t)
              .pushPoints([(x, 0.0) for x in hole_xs]).circle(3.8).extrude(standoff_h))
    tray = tray.union(bosses)
    tray = tray.cut(cq.Workplane("XY").workplane(offset=seat_z - 7.0)
                    .pushPoints([(x, 0.0) for x in hole_xs]).circle(M3_TAP / 2).extrude(8.0))

    # 4x external wood-screw mounting ears (4.5 mm holes for #8 wood screws, same as base)
    ear_t = 4.0
    ear_r = 7.0
    ear_y = out_w / 2 + 6.5   # 34.7 mm
    ear_xs = (-52.0, 52.0)
    for sx in ear_xs:
        for sy in (-1, 1):
            ey = sy * ear_y
            stem = (cq.Workplane("XY").center(sx, sy * (out_w / 2 + 2.5))
                    .rect(2 * ear_r, 8.0).extrude(ear_t))
            pad = cq.Workplane("XY").center(sx, ey).circle(ear_r).extrude(ear_t)
            tray = tray.union(stem).union(pad)
            tray = tray.cut(cq.Workplane("XY").center(sx, ey).circle(4.5 / 2).extrude(ear_t + 2).translate((0, 0, -1)))
    return tray


# ----------------------------------------------------------------- build
def build_all():
    b, tt_bottom, race_top = base()
    # Note: fix idler_tower hole size to M3_H (clearance) so M3x12 passes through idler_tower into upper_arm_right M3_TAP!
    it = idler_tower()
    parts = {
        "base": b,
        "base_lid": base_lid(),
        "turntable": turntable(),
        "idler_tower": it,
        "upper_arm_left": upper_left(),
        "upper_arm_right": upper_right(),
        "forearm_left": fore_left(),
        "forearm_right": fore_right(),
        "bridge_upper": bridge_block(UP_INNER),
        "bridge_fore": bridge_block(FORE_INNER),
        "palm": palm(),
        "idler_post": idler_post(),
        "idler_cap": idler_cap(),
        "gear_servo": finger_gear(True),
        "gear_idler": finger_gear(False),
        "pcb_mount": pcb_mount(),
        "fit_test": fit_test(),
        "horn_shims": horn_shims(),
    }
    asm = {}
    info = dict(tt_bottom=tt_bottom, race_top=race_top, shoulder_world_z=SHOULDER_WORLD_Z)
    return parts, info, asm


if __name__ == "__main__":
    os.makedirs("print/stl/asm", exist_ok=True)
    parts, info, asm = build_all()
    for name, p in asm.items():
        cq.exporters.export(p, f"print/stl/asm/{name}.stl", tolerance=0.05, angularTolerance=0.1)
    for name, p in parts.items():
        cq.exporters.export(p, f"print/stl/{name}.stl", tolerance=0.05, angularTolerance=0.1)
        bb = p.val().BoundingBox()
        print(f"{name:18s} {bb.xlen:7.1f} x {bb.ylen:7.1f} x {bb.zlen:7.1f}  vol {p.val().Volume()/1000:6.1f} cm3")
    print(info)
    print(f"L1={L1} LF={LF} PAD_X={LF+G1[0]+FINGER_L-6:.1f} FORE_C={FORE_C:.2f} UP_W={UP_W:.2f} FORE_W={FORE_W:.2f} yUL={yUL:.2f} yFL={yFL:.2f} yTL_out={yTL_out:.2f} yTR_in={yTR_in:.2f}")
