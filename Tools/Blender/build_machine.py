"""Generates the excavator body meshes: undercarriage, upper structure,
boom, arm, bucket and the hydraulic cylinders.

Same conventions as build_cab.py (which this reuses): coordinates are in
Unreal cm, X forward, Y right, Z up, and every mesh's origin is the pawn
component it hangs on, so each FBX drops straight onto that component:

    SM_Undercarriage  -> Undercarriage (box centre; the ground is at Z -45)
    SM_Upper          -> SwingPivot (top of the swing bearing)
    SM_Boom           -> BoomPivot   (boom foot pin; arm pin at X BOOM_LENGTH)
    SM_Arm            -> ArmPivot    (boom tip pin; bucket pin at X ARM_LENGTH)
    SM_Bucket         -> BucketPivot (bucket pin; teeth at X 125, opening down)
    SM_*CylBarrel/Rod -> placed every frame by the pawn between two pins

The joint numbers must match ExcavatorPawn.cpp; the script writes them,
with the cylinder pins and sizes, to Source/ExcaSimulator/MachineLayout.h.

Run with the bpy module (Blender as a Python package):
    python Tools/Blender/build_machine.py --repo . [--preview]
"""

import argparse
import math
import os
import sys

import bpy  # noqa: F401  (bmesh needs bpy imported first)
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_cab as cab  # noqa: E402
from build_cab import Part, fillet, ue_rotation  # noqa: E402

# Must match ExcavatorPawn.cpp.
GROUND_Z = -45.0               # ground in the undercarriage frame
SWING_Z = 55.0                 # SwingPivot above the undercarriage origin
TRACK_Y = 110.0                # track centre line (gauge 220)
BOOM_FOOT = (110.0, 30.0, 50.0)  # BoomPivot in the SwingPivot frame
BOOM_LENGTH = 570.0
ARM_LENGTH = 290.0
BOOM_LIMITS = (-25.0, 60.0)
ARM_LIMITS = (-155.0, -35.0)
BUCKET_LIMITS = (-160.0, 30.0)
REST_POSE = (20.0, -110.0, -70.0)  # boom, arm, bucket, as FExcavatorJointState

cab.MATERIALS.update({
    "M_Paint":     ((0.80, 0.50, 0.02), 0.0, 0.40, 1.0),
    "M_PaintDark": ((0.020, 0.020, 0.022), 0.0, 0.55, 1.0),
    "M_Steel":     ((0.10, 0.10, 0.11), 0.6, 0.55, 1.0),
    "M_Chrome":    ((0.80, 0.80, 0.82), 1.0, 0.12, 1.0),
    "M_Track":     ((0.045, 0.043, 0.040), 0.7, 0.75, 1.0),
    "M_Wear":      ((0.30, 0.29, 0.28), 0.9, 0.45, 1.0),
})

# Hydraulic cylinders: base pin on one link, rod pin on the next, both in
# that link's frame (cm). Y is the pin's offset across the machine.
#   name: (parent of base, base pin, parent of rod end, rod pin, bore radius, rod radius)
CYLINDERS = {
    "BoomCylLeft":  ("Swing", (150.0, BOOM_FOOT[1] - 38.0, 10.0), "Boom", (210.0, -38.0, 45.0), 11.0, 6.5),
    "BoomCylRight": ("Swing", (150.0, BOOM_FOOT[1] + 38.0, 10.0), "Boom", (210.0, 38.0, 45.0), 11.0, 6.5),
    "ArmCyl":       ("Boom", (240.0, 0.0, 130.0), "Arm", (-65.0, 0.0, 45.0), 12.0, 7.0),
    "BucketCyl":    ("Arm", (40.0, 0.0, 52.0), "Bucket", (15.0, 0.0, 18.0), 10.0, 6.0),
}


# ---------------------------------------------------------------------------
# Kinematics (same as the pawn: FRotator pitch about Y, +pitch lifts +X)
# ---------------------------------------------------------------------------

def pitch_xz(deg, p):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (p[0] * c - p[2] * s, p[1], p[0] * s + p[2] * c)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def link_frames(boom, arm, bucket):
    """Point transforms from each link frame to the SwingPivot frame."""
    def boom_f(p):
        return add(BOOM_FOOT, pitch_xz(boom, p))

    def arm_f(p):
        return boom_f(add((BOOM_LENGTH, 0, 0), pitch_xz(arm, p)))

    def bucket_f(p):
        return arm_f(add((ARM_LENGTH, 0, 0), pitch_xz(bucket, p)))

    return {"Swing": lambda p: p, "Boom": boom_f, "Arm": arm_f, "Bucket": bucket_f}


def cylinder_range(name):
    """Pin-to-pin length over the joint's limits (other joints at rest)."""
    base_link, a, rod_link, b, _, _ = CYLINDERS[name]
    joint = {"Boom": 0, "Arm": 1, "Bucket": 2}[rod_link]
    lo, hi = (BOOM_LIMITS, ARM_LIMITS, BUCKET_LIMITS)[joint]
    lengths = []
    for i in range(61):
        pose = list(REST_POSE)
        pose[joint] = lo + (hi - lo) * i / 60
        f = link_frames(*pose)
        pa, pb = f[base_link](a), f[rod_link](b)
        lengths.append((Vector(pa) - Vector(pb)).length)
    return min(lengths), max(lengths)


def cylinder_sizes(name):
    """Barrel and rod lengths so the rod stays in the barrel at full stroke
    and the eyes never touch when fully retracted."""
    lo, hi = cylinder_range(name)
    barrel = lo - 12.0
    rod = hi - barrel + 12.0
    assert rod < lo - 6.0, (name, lo, hi)
    return barrel, rod


# ---------------------------------------------------------------------------
# Undercarriage
# ---------------------------------------------------------------------------

def build_undercarriage(p):
    paint_dark, track, steel = "M_PaintDark", "M_Track", "M_Steel"
    half = 175.0          # sprocket / idler centres along X
    top, bottom = 33.0, GROUND_Z + 3.0
    for sy in (-1, 1):
        y = sy * TRACK_Y
        # Track chain: a band around the idler and sprocket.
        r_out = (top - bottom) / 2.0
        zc = (top + bottom) / 2.0
        outer = fillet([(-half - r_out, bottom), (half + r_out, bottom), (half + r_out, top), (-half - r_out, top)],
                       r_out - 0.5, segments=10)
        inner = fillet([(-half - r_out + 8, bottom + 8), (half + r_out - 8, bottom + 8),
                        (half + r_out - 8, top - 8), (-half - r_out + 8, top - 8)], r_out - 8.5, segments=10)
        p.profile([outer, inner], 'XZ', y, 60, track, bevel=1.2)
        # Grousers on the shoes, along the bottom run and the top run.
        n = 22
        for i in range(n):
            x = -half + 2 * half * (i + 0.5) / n
            p.box((x, y, GROUND_Z + 1.5), (5, 60, 3), track, bevel=0.6, segments=1)
            p.box((x, y, top + 1.5), (5, 60, 3), track, bevel=0.6, segments=1)
        # Track links seen from inside: a row of pins along the chain's inner face.
        for i in range(n):
            x = -half + 2 * half * (i + 0.5) / n
            for z in (bottom + 6, top - 6):
                p.cylinder((x, y - sy * 22, z), (x, y - sy * 30, z), 2.2, steel, segments=8)

        # Sprocket at the rear: toothed wheel with the travel motor behind.
        sx = -half
        p.cylinder((sx, y - 12, zc), (sx, y + 12, zc), r_out - 9, steel, segments=28)
        for k in range(11):
            a = 2 * math.pi * k / 11
            p.box((sx + math.cos(a) * (r_out - 7), y, zc + math.sin(a) * (r_out - 7)), (7, 10, 5), steel,
                  bevel=1.0, segments=1, rot=ue_rotation(pitch=-math.degrees(a)))
        p.cylinder((sx, y - sy * 12, zc), (sx, y - sy * 34, zc), 18, paint_dark, segments=24)
        p.cylinder((sx, y - sy * 34, zc), (sx, y - sy * 38, zc), 14, steel, segments=24)
        # Idler at the front.
        ix = half
        p.cylinder((ix, y - 14, zc), (ix, y + 14, zc), r_out - 9, steel, segments=28)
        p.cylinder((ix, y - 4, zc), (ix, y + 4, zc), r_out - 7.5, steel, segments=28)
        p.cylinder((ix, y - sy * 14, zc), (ix, y - sy * 20, zc), 9, steel, segments=16)

        # Track frame: a box beam inside the chain, with roller brackets.
        frame = fillet([(-half + 20, -24), (half - 30, -24), (half - 10, -8), (half - 10, 16), (-half + 25, 16),
                        (-half + 8, -2)], [3, 3, 4, 4, 3, 4])
        p.profile([frame], 'XZ', y, 44, paint_dark, bevel=2.0)
        p.box((0, y, 18.5), (2 * half - 60, 30, 5), paint_dark, bevel=1.5)
        # Lower track rollers.
        for i in range(7):
            x = -120 + 240 * i / 6
            p.cylinder((x, y - 26, bottom + 18), (x, y + 26, bottom + 18), 10, steel, segments=20)
            p.cylinder((x, y - 17, bottom + 18), (x, y + 17, bottom + 18), 12, steel, segments=20)
        # Carrier rollers on top.
        for x in (-60.0, 60.0):
            p.cylinder((x, y - 15, top - 18), (x, y + 15, top - 18), 8, steel, segments=16)
            p.box((x, y - sy * 2, top - 26), (10, 20, 10), paint_dark, bevel=1.5)
        # Track guard plates over the rollers.
        for x in (-80.0, 0.0, 80.0):
            p.box((x, y - sy * 24, bottom + 4), (30, 3, 14), paint_dark, bevel=0.8)

    # Car body: centre frame joining the track frames, swing bearing on top.
    body = fillet([(-95, -70), (95, -70), (95, 70), (-95, 70)], 25)
    p.profile([body], 'XY', 8, 34, paint_dark, bevel=3.0)
    for x in (-60.0, 60.0):
        p.box((x, 0, 4), (60, 2 * TRACK_Y - 30, 30), paint_dark, bevel=3.0)
    p.cylinder((0, 0, 25), (0, 0, SWING_Z - 6), 72, steel, segments=48)
    p.cylinder((0, 0, SWING_Z - 6), (0, 0, SWING_Z), 76, paint_dark, segments=48)
    for k in range(24):
        a = 2 * math.pi * k / 24
        p.cylinder((math.cos(a) * 70, math.sin(a) * 70, SWING_Z - 6), (math.cos(a) * 70, math.sin(a) * 70, SWING_Z - 3),
                   2.0, "M_Wear", segments=6)


# ---------------------------------------------------------------------------
# Upper structure
# ---------------------------------------------------------------------------

def build_upper(p):
    paint, dark, steel = "M_Paint", "M_PaintDark", "M_Steel"
    tail_r = 230.0   # tail swing radius

    # Revolving frame: dark deck plate; rounded tail, square front.
    deck = fillet([(140.0, -126.0), (140.0, 126.0), (-tail_r + 8, 126.0), (-tail_r + 8, -126.0)], [6, 6, 70, 70])
    p.profile([deck], 'XY', 8, 16, dark, bevel=2.0)

    # Counterweight: tall block at the tail with big rounded rear corners.
    cw_loop = fillet([(-172.0, 127.0), (-tail_r, 127.0), (-tail_r, -127.0), (-172.0, -127.0)], [0, 64, 64, 0])
    p.profile([cw_loop], 'XY', 62, 108, paint, bevel=6.0)
    p.profile([cw_loop], 'XY', 13, 10, dark, bevel=2.0)
    # Recessed lamp pockets at the rear corners.
    for sy in (-1, 1):
        p.box((-tail_r + 12, sy * 70, 92), (6, 22, 10), dark, bevel=1.5)
        p.box((-tail_r + 9, sy * 70, 92), (2, 18, 7), "M_Chrome", bevel=0.8)

    # Engine house: hood between the counterweight and the cab / tank.
    hood = fillet([(-172.0, 16.0), (-58.0, 16.0), (-58.0, 108.0), (-70.0, 118.0), (-172.0, 118.0)],
                  [0, 0, 6, 8, 10])
    p.profile([hood], 'XZ', 0, 250, paint, bevel=4.0)
    # Louvres on the right side panel and on top.
    for i in range(7):
        x = -160 + 13 * i
        p.box((x, 125.5, 72), (6, 2, 52), dark, bevel=0.8, segments=1)
    for i in range(6):
        p.box((-150 + 14 * i, 40, 118.5), (8, 70, 2), dark, bevel=0.8, segments=1)
    # Door seams and handle on the left side panel.
    for x in (-130.0, -95.0):
        p.box((x, -125.5, 66), (1.2, 1.5, 92), dark, bevel=0.4, segments=1)
    p.box((-112, -126.5, 60), (14, 2, 3), "M_Chrome", bevel=0.6)
    # Exhaust stack and air intake.
    p.cylinder((-120, 70, 116), (-120, 70, 150), 6.5, dark, segments=20)
    p.cylinder((-120, 70, 150), (-120, 70, 152), 7.5, dark, segments=20)
    p.box((-85, 95, 124), (26, 26, 14), dark, bevel=3.0)

    # Right front: tank and tool box housing with a sloped front.
    tank = fillet([(-58.0, 16.0), (128.0, 16.0), (138.0, 40.0), (138.0, 80.0), (120.0, 98.0), (-58.0, 98.0)],
                  [0, 2, 8, 10, 10, 2])
    p.profile([tank], 'XZ', 92, 66, paint, bevel=4.0)
    for x in (20.0, 75.0):
        p.box((x, 125.5, 55), (1.2, 1.5, 70), dark, bevel=0.4, segments=1)
    p.box((48, 126.5, 60), (14, 2, 3), "M_Chrome", bevel=0.6)
    # Handrails on the housing and steps at the front.
    x0, x1 = -40.0, 110.0
    if True:
        for y in (68.0, 118.0):
            p.cylinder((x0, y, 98), (x0, y, 126), 1.6, paint, segments=10)
            p.cylinder((x1, y, 98), (x1, y, 126), 1.6, paint, segments=10)
            p.cylinder((x0, y, 126), (x1, y, 126), 1.6, paint, segments=10)
    for z in (30.0, 60.0):
        p.box((141, 105, z), (8, 34, 3), steel, bevel=0.6)
    # Anti-slip top plates.
    p.box((40, 92, 98.8), (150, 60, 1.2), "M_Wear", bevel=0.4)

    # Left: filler between the cab and the engine house, and a low step
    # ahead of the cab.
    p.box((-60, -77, 64), (12, 96, 96), paint, bevel=2.0)
    p.box((145, -100, 12), (14, 40, 4), steel, bevel=0.8)

    # Boom foot: two tower plates with bosses, and the boom cylinder lugs.
    fx, fy, fz = BOOM_FOOT
    tower = fillet([(fx - 70, 14), (fx + 35, 14), (fx + 25, fz + 10), (fx, fz + 30), (fx - 25, fz + 20)],
                   [2, 4, 10, 18, 8])
    for sy in (-1, 1):
        y = fy + sy * 29
        p.profile([tower], 'XZ', y, 8, paint, bevel=1.5)
        p.cylinder((fx, y - sy * 4, fz), (fx, y + sy * 8, fz), 14, paint, segments=24)
        p.cylinder((fx, y + sy * 8, fz), (fx, y + sy * 10, fz), 6, steel, segments=16)
    for name in ("BoomCylLeft", "BoomCylRight"):
        _, (ax, ay, az), _, _, _, _ = CYLINDERS[name]
        for dy in (-9.0, 9.0):
            lug = fillet([(ax - 16, 14), (ax + 16, 14), (ax + 10, az + 10), (ax - 10, az + 10)], [1, 1, 8, 8])
            p.profile([lug], 'XZ', ay + dy, 4, paint, bevel=1.0)
        p.cylinder((ax, ay - 13, az), (ax, ay + 13, az), 3.5, steel, segments=14)


# ---------------------------------------------------------------------------
# Front: boom, arm, bucket
# ---------------------------------------------------------------------------

def boss(p, x, z, radius, width, material="M_Paint", pin=True, y=0.0):
    p.cylinder((x, y - width / 2, z), (x, y + width / 2, z), radius, material, segments=28)
    if pin:
        p.cylinder((x, y - width / 2 - 3, z), (x, y + width / 2 + 3, z), radius * 0.42, "M_Steel", segments=16)


def build_boom(p):
    L = BOOM_LENGTH
    # Banana boom: side profile with the knee raised above the pin line.
    outline = [(-22, 8), (40, 52), (150, 100), (250, 122), (300, 118), (430, 66), (L - 10, 26), (L + 8, 0),
               (L - 10, -26), (430, 18), (300, 70), (250, 74), (160, 50), (40, 8), (-10, -24)]
    outline = fillet(outline, [12, 20, 30, 20, 30, 30, 12, 6, 12, 30, 30, 20, 30, 20, 12])
    p.profile([outline], 'XZ', 0, 50, "M_Paint", bevel=3.5)
    # Top and bottom flanges slightly wider than the webs.
    p.box((200, 0, 112), (110, 54, 3), "M_Paint", bevel=1.2, rot=ue_rotation(pitch=12))
    boss(p, 0, 0, 26, 60)
    boss(p, L, 0, 22, 58)
    # Boom cylinder rod-end bosses on both sides.
    _, _, _, (bx, by, bz), _, _ = CYLINDERS["BoomCylRight"]
    for sy in (-1, 1):
        p.cylinder((bx, sy * 24, bz), (bx, sy * 44, bz), 10, "M_Paint", segments=20)
        p.cylinder((bx, sy * 44, bz), (bx, sy * 47, bz), 4, "M_Steel", segments=12)
    # Arm cylinder base lugs on the boom top.
    _, (ax, ay, az), _, _, _, _ = CYLINDERS["ArmCyl"]
    for dy in (-12.0, 12.0):
        lug = fillet([(ax - 30, az - 22), (ax + 30, az - 18), (ax + 10, az + 10), (ax - 10, az + 10)], [2, 2, 9, 9])
        p.profile([lug], 'XZ', dy, 6, "M_Paint", bevel=1.2)
    p.cylinder((ax, -17, az), (ax, 17, az), 4, "M_Steel", segments=14)
    # Hydraulic lines along the top (pairs of steel pipes).
    for dy in (-8.0, 8.0):
        p.cylinder((40, dy, 58), (240, dy, 128), 1.6, "M_Steel", segments=8)
        p.cylinder((240, dy, 128), (440, dy, 72), 1.6, "M_Steel", segments=8)
        p.cylinder((440, dy, 72), (L - 30, dy, 30), 1.6, "M_Steel", segments=8)
    # Work light on the left of the boom.
    p.box((120, -28, 80), (10, 6, 8), "M_PaintDark", bevel=1.5)
    p.box((125, -28, 80), (1.5, 5, 6), "M_Chrome", bevel=0.5)


def build_arm(p):
    L = ARM_LENGTH
    outline = [(-82, 30), (-60, 58), (-20, 62), (60, 44), (L - 15, 20), (L + 6, 0), (L - 15, -20),
               (60, -38), (-10, -38), (-55, -12)]
    outline = fillet(outline, [14, 16, 20, 30, 12, 6, 12, 30, 20, 18])
    p.profile([outline], 'XZ', 0, 40, "M_Paint", bevel=3.0)
    boss(p, 0, 0, 22, 52)          # boom tip pin
    boss(p, L, 0, 17, 50)          # bucket pin
    # Arm cylinder rod-end lugs at the tail.
    _, _, _, (tx, ty, tz), _, _ = CYLINDERS["ArmCyl"]
    boss(p, tx, tz, 12, 44)
    # Bucket cylinder base lugs on the arm top.
    _, (bx, by, bz), _, _, _, _ = CYLINDERS["BucketCyl"]
    for dy in (-11.0, 11.0):
        lug = fillet([(bx - 24, bz - 16), (bx + 24, bz - 20), (bx + 8, bz + 9), (bx - 8, bz + 9)], [2, 2, 8, 8])
        p.profile([lug], 'XZ', dy, 6, "M_Paint", bevel=1.2)
    p.cylinder((bx, -15, bz), (bx, 15, bz), 3.5, "M_Steel", segments=14)
    # Wear plate under the arm tip and hydraulic lines along the side.
    p.box((L - 40, 0, -20), (60, 36, 2.5), "M_Wear", bevel=0.8, rot=ue_rotation(pitch=5))
    for dy in (-6.0, 6.0):
        p.cylinder((-40, dy, 64), (60, dy, 47), 1.5, "M_Steel", segments=8)


def bucket_shell():
    """Inner face of the bucket wrapper in its side view: from the lip, over
    the top, round the hinge corner and down the rear wall."""
    pts = []
    for i in range(13):
        t = i / 12
        a = math.radians(-90 + 180 * t)
        # Ellipse quarter-ish blend: wide along X, deep along Z.
        pts.append((60 + 62 * math.cos(a) * (1 - 0.15 * t), -30 + 32 * math.sin(a)))
    return pts


def build_bucket(p):
    width = 96.0
    # Side view of the wrapper: outer curve and inner curve form a thick band.
    outer = [(122, -6), (110, 4), (80, 10), (45, 9), (15, 4), (-4, -8), (-10, -26), (-6, -48), (4, -62)]
    inner = [(4, -56), (-2, -46), (-4, -27), (2, -11), (18, -1), (46, 3), (80, 4), (108, -1), (120, -8)]
    band = fillet(outer + inner, [2, 10, 20, 20, 16, 14, 16, 12, 3, 3, 12, 16, 14, 16, 20, 20, 10, 2])
    p.profile([band], 'XZ', 0, width, "M_Paint", bevel=0.8)
    # Side plates fill the profile between the wrapper and the opening.
    side = fillet(outer, [2, 10, 20, 20, 16, 14, 16, 12, 3])
    for sy in (-1, 1):
        p.profile([side], 'XZ', sy * (width / 2 + 1.5), 3, "M_Paint", bevel=0.6)
        # Side cutter.
        p.profile([[(70, -2), (122, -8), (118, -18), (70, -14)]], 'XZ', sy * (width / 2 + 3.5), 2.5, "M_Wear",
                  bevel=0.4)
    # Cutting edge and teeth.
    p.box((121, 0, -8), (8, width + 2, 4), "M_Wear", bevel=0.8, rot=ue_rotation(pitch=-12))
    for i in range(5):
        y = -36 + 18 * i
        p.box((126, y, -8), (10, 9, 8), "M_Wear", bevel=1.5, rot=ue_rotation(pitch=-12))
        p.cylinder((130, y, -9), (142, y, -11), 3.8, "M_Wear", radius_b=1.2, segments=10)
    # Wear strips on the back of the wrapper.
    for y in (-30.0, 0.0, 30.0):
        p.box((60, y, 11), (60, 5, 2), "M_Wear", bevel=0.6)
    # Hinge and link lugs on the back.
    for sy in (-1, 1):
        y = sy * 22
        lug = fillet([(-14, -4), (34, 4), (24, 26), (2, 22), (-12, 12)], [3, 4, 9, 9, 6])
        p.profile([lug], 'XZ', y, 7, "M_Paint", bevel=1.2)
    boss(p, 0, 0, 10, 52, material="M_Paint")
    _, _, _, (lx, ly, lz), _, _ = CYLINDERS["BucketCyl"]
    boss(p, lx, lz, 8, 52, material="M_Paint")


def build_cylinder(barrel, rod, name):
    """Barrel from the base eye along +X; rod from the rod eye along -X."""
    _, _, _, _, bore, rod_r = CYLINDERS[name]
    b_len, r_len = cylinder_sizes(name)
    eye = bore * 0.9
    barrel.cylinder((0, -bore * 0.8, 0), (0, bore * 0.8, 0), eye, "M_Paint", segments=20)
    barrel.cylinder((eye * 0.6, 0, 0), (b_len, 0, 0), bore, "M_Paint", segments=24)
    barrel.cylinder((b_len - 8, 0, 0), (b_len, 0, 0), bore + 1.5, "M_Paint", segments=24)
    barrel.cylinder((eye * 0.6, 0, 0), (eye * 0.6 + 6, 0, 0), bore + 1.5, "M_Paint", segments=24)
    # Hose ports.
    for x in (eye + 10, b_len - 16):
        barrel.cylinder((x, 0, bore - 1), (x, 0, bore + 4), 2.0, "M_Steel", segments=10)
    rod.cylinder((0, -rod_r * 1.3, 0), (0, rod_r * 1.3, 0), rod_r * 1.5, "M_Paint", segments=18)
    rod.cylinder((-rod_r, 0, 0), (-r_len, 0, 0), rod_r, "M_Chrome", segments=20)
    rod.cylinder((-rod_r * 1.2, 0, 0), (-rod_r * 2.6, 0, 0), rod_r * 1.25, "M_Paint", segments=18)


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

def write_header(path):
    def vec(v):
        return "FVector({:.1f}f, {:.1f}f, {:.1f}f)".format(*v)

    lines = [
        "#pragma once",
        "",
        "#include \"CoreMinimal.h\"",
        "",
        "// Generated by Tools/Blender/build_machine.py. Edit the script and rebuild,",
        "// not this file. Positions in cm, each in its link's frame.",
        "namespace ExcaMachine",
        "{",
        "\tinline const TCHAR* const UndercarriagePath = TEXT(\"/Game/Excavator/Machine/SM_Undercarriage.SM_Undercarriage\");",
        "\tinline const TCHAR* const UpperPath = TEXT(\"/Game/Excavator/Machine/SM_Upper.SM_Upper\");",
        "\tinline const TCHAR* const BoomPath = TEXT(\"/Game/Excavator/Machine/SM_Boom.SM_Boom\");",
        "\tinline const TCHAR* const ArmPath = TEXT(\"/Game/Excavator/Machine/SM_Arm.SM_Arm\");",
        "\tinline const TCHAR* const BucketPath = TEXT(\"/Game/Excavator/Machine/SM_Bucket.SM_Bucket\");",
        "",
        "\t// Which link a cylinder pin is on.",
        "\tenum class ELink : uint8 { Swing, Boom, Arm, Bucket };",
        "",
        "\tstruct FCylinder",
        "\t{",
        "\t\tconst TCHAR* Name;",
        "\t\tELink BaseLink;",
        "\t\tFVector BasePin;",
        "\t\tELink RodLink;",
        "\t\tFVector RodPin;",
        "\t\tconst TCHAR* BarrelPath;",
        "\t\tconst TCHAR* RodPath;",
        "\t};",
        "",
        "\tinline const FCylinder Cylinders[] =",
        "\t{",
    ]
    for name, (bl, a, rl, b, _, _) in CYLINDERS.items():
        lines.append("\t\t{{ TEXT(\"{n}\"), ELink::{bl}, {a}, ELink::{rl}, {b}, "
                     "TEXT(\"/Game/Excavator/Machine/SM_{n}Barrel.SM_{n}Barrel\"), "
                     "TEXT(\"/Game/Excavator/Machine/SM_{n}Rod.SM_{n}Rod\") }},".format(
                         n=name, bl=bl, rl=rl, a=vec(a), b=vec(b)))
    lines += ["\t};", "}", ""]
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines))


def build_parts():
    parts = {}
    for name, fn in (("SM_Undercarriage", build_undercarriage), ("SM_Upper", build_upper),
                     ("SM_Boom", build_boom), ("SM_Arm", build_arm), ("SM_Bucket", build_bucket)):
        part = Part(name)
        fn(part)
        parts[name] = part
    for name in CYLINDERS:
        barrel, rod = Part("SM_" + name + "Barrel"), Part("SM_" + name + "Rod")
        build_cylinder(barrel, rod, name)
        parts[barrel.name] = barrel
        parts[rod.name] = rod
    return parts


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", default=".")
    args = parser.parse_args(argv)
    repo = os.path.abspath(args.repo)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    materials = cab.make_materials()
    art_dir = os.path.join(repo, "Art", "Machine")
    os.makedirs(art_dir, exist_ok=True)
    for name, part in build_parts().items():
        obj = part.to_object(materials)
        cab.export_fbx(obj, os.path.join(art_dir, name + ".fbx"))
        print("{:26s} {:7d} tris".format(name, cab.count_tris(obj)))
    for name in CYLINDERS:
        lo, hi = cylinder_range(name)
        print("{:14s} pin to pin {:.0f}..{:.0f} cm".format(name, lo, hi))
    write_header(os.path.join(repo, "Source", "ExcaSimulator", "MachineLayout.h"))


if __name__ == "__main__":
    main()
