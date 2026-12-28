"""Generates the excavator body meshes: undercarriage, upper structure,
boom, arm, bucket and the hydraulic cylinders.

Same conventions as build_cab.py (which this reuses): coordinates are in
Unreal cm, X forward, Y right, Z up, and every mesh's origin is the pawn
component it hangs on, so each FBX drops straight onto that component:

    SM_Undercarriage  -> Undercarriage (box centre; the ground is at Z -45)
    SM_Upper          -> SwingPivot (top of the swing bearing)
    SM_Boom           -> BoomPivot   (boom foot pin; arm pin at X BOOM_LENGTH)
    SM_Arm            -> ArmPivot    (boom tip pin; bucket pin at X ARM_LENGTH)
    SM_Bucket         -> BucketPivot (bucket pin; teeth at X 150, opening toward -Z)
    SM_*CylBarrel/Rod -> placed every frame by the pawn between two pins
    SM_GuideLink      -> placed by the pawn at the arm's guide link pin
    SM_PushLink       -> placed by the pawn at the bucket's link pin

Main dimensions follow the Doosan DX225LC operation manual (general
dimensions table, 5.7 m boom, 2.9 m arm): track gauge 2390, shoe 600,
tumbler distance 3650, track length 4445, tail swing radius 2750, upper
width 1400 left + 1310 right of the swing centre, boom on the centre line.
The bucket is driven through a guide link (arm to cylinder rod end) and a
push link (cylinder rod end to bucket), measured off the manual's side view.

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
TRACK_Y = 119.5                # track centre line (gauge 239)
BOOM_FOOT = (10.9, 0.0, 84.6)    # BoomPivot in the SwingPivot frame, on the centre line
UPPER_LEFT, UPPER_RIGHT = 140.0, 131.0  # upper structure half widths
TAIL_R = 275.0                 # tail swing radius
BOOM_LENGTH = 570.0
ARM_LENGTH = 290.0
# Limits fitted to the manual's working range for the 2.9 m arm: reach at
# ground 9730, digging depth 6620, cutting height 9750, bucket pin 8455 mm.
BOOM_LIMITS = (-46.0, 62.0)
ARM_LIMITS = (-156.0, -30.0)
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

# Bucket linkage (cm, link frames). The guide link swings on the arm, the
# push link on the bucket; both meet the bucket cylinder's rod eye.
GUIDE_PIN = (245.7, 0.0, 4.6)    # arm frame
LINK_PIN = (-9.4, 0.0, 45.3)     # bucket frame
GUIDE_LENGTH = 60.6
PUSH_LENGTH = 56.1
# Across the machine (arm side plates at +-20): the guide links lie flat
# against the arm sides, the push links just outside them, and the bucket
# lugs outside the push links.
BUCKET_LUG_Y = 31.5
PUSH_Y = 26.0
GUIDE_Y = 22.0
LINK_T = 4.0

# Hydraulic cylinders: base pin on one link, rod pin on the next, both in
# that link's frame (cm). Y is the pin's offset across the machine.
#   name: (parent of base, base pin, parent of rod end, rod pin, bore radius, rod radius)
CYLINDERS = {
    "BoomCylLeft":  ("Swing", (87.4, -34.0, 41.5), "Boom", (227.3, -34.0, 104.6), 8.0, 5.0),
    "BoomCylRight": ("Swing", (87.4, 34.0, 41.5), "Boom", (227.3, 34.0, 104.6), 8.0, 5.0),
    "ArmCyl":       ("Boom", (310.6, 0.0, 131.2), "Arm", (-87.7, 0.0, 34.8), 9.0, 5.5),
    # The bucket cylinder's rod eye is the linkage joint, not a fixed pin.
    "BucketCyl":    ("Arm", (41.6, 0.0, 69.5), "Linkage", None, 8.0, 5.0),
}


# ---------------------------------------------------------------------------
# Kinematics (same as the pawn: FRotator pitch about Y, +pitch lifts +X)
# ---------------------------------------------------------------------------

def pitch_xz(deg, p):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (p[0] * c - p[2] * s, p[1], p[0] * s + p[2] * c)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def linkage_joint(bucket):
    """Where the guide link, push link and bucket cylinder rod eye meet, in
    the arm frame, for a bucket angle. Same solution as the pawn's."""
    c = add((ARM_LENGTH, 0, 0), pitch_xz(bucket, LINK_PIN))
    b = GUIDE_PIN
    dx, dz = c[0] - b[0], c[2] - b[2]
    d = math.hypot(dx, dz)
    a = (GUIDE_LENGTH ** 2 - PUSH_LENGTH ** 2 + d * d) / (2 * d)
    h = math.sqrt(max(GUIDE_LENGTH ** 2 - a * a, 0.0))
    return (b[0] + a * dx / d - h * dz / d, 0.0, b[2] + a * dz / d + h * dx / d)


def link_frames(boom, arm, bucket):
    """Point transforms from each link frame to the SwingPivot frame."""
    def boom_f(p):
        return add(BOOM_FOOT, pitch_xz(boom, p))

    def arm_f(p):
        return boom_f(add((BOOM_LENGTH, 0, 0), pitch_xz(arm, p)))

    def bucket_f(p):
        return arm_f(add((ARM_LENGTH, 0, 0), pitch_xz(bucket, p)))

    return {"Swing": lambda p: p, "Boom": boom_f, "Arm": arm_f, "Bucket": bucket_f,
            "Linkage": lambda _p: arm_f(linkage_joint(bucket))}


def cylinder_range(name):
    """Pin-to-pin length over the joint's limits (other joints at rest)."""
    base_link, a, rod_link, b, _, _ = CYLINDERS[name]
    joint = {"Boom": 0, "Arm": 1, "Bucket": 2, "Linkage": 2}[rod_link]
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
    barrel = lo - 8.0
    rod = hi - barrel + 10.0
    assert rod < lo - 2.0, (name, lo, hi)
    return barrel, rod


# ---------------------------------------------------------------------------
# Undercarriage
# ---------------------------------------------------------------------------

def build_undercarriage(p):
    paint_dark, track, steel = "M_PaintDark", "M_Track", "M_Steel"
    half = 182.5          # sprocket / idler centres along X (tumbler distance 365)
    bottom = GROUND_Z + 3.0
    top = bottom + 79.5   # chain height; overall track length 444.5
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
            x = -128 + 256 * i / 6
            p.cylinder((x, y - 26, bottom + 18), (x, y + 26, bottom + 18), 10, steel, segments=20)
            p.cylinder((x, y - 17, bottom + 18), (x, y + 17, bottom + 18), 12, steel, segments=20)
        # Carrier rollers on top.
        for x in (-64.0, 64.0):
            p.cylinder((x, y - 15, top - 18), (x, y + 15, top - 18), 8, steel, segments=16)
            p.box((x, y - sy * 2, top - 26), (10, 20, 10), paint_dark, bevel=1.5)
        # Track guard plates over the rollers.
        for x in (-80.0, 0.0, 80.0):
            p.box((x, y - sy * 24, bottom + 4), (30, 3, 14), paint_dark, bevel=0.8)

    # Car body: centre frame joining the track frames, swing bearing on top.
    body = fillet([(-95, -70), (95, -70), (95, 70), (-95, 70)], 25)
    p.profile([body], 'XY', 14, 22, paint_dark, bevel=3.0)   # 48 cm ground clearance
    for x in (-60.0, 60.0):
        p.box((x, 0, 14), (60, 2 * TRACK_Y - 30, 22), paint_dark, bevel=3.0)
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
    left, right, tail_r = UPPER_LEFT, UPPER_RIGHT, TAIL_R
    cw_front = -tail_r + 58.0     # front face of the counterweight
    h0 = -58.0                    # front of the engine house
    mid_y = (right - left) / 2.0  # centre of the full-width blocks

    def tail_outline(front_x, inset, front_radius):
        """Plan outline from front_x back to the tail, whose rear face is an
        arc about the swing centre (the tail swing radius)."""
        r = tail_r - inset
        yl, yr = -(left - inset), right - inset
        a_r, a_l = math.asin(yr / r), math.asin(-yl / r)
        arc = []
        for i in range(17):
            a = a_r - (a_r + a_l) * i / 16
            arc.append((-r * math.cos(a), r * math.sin(a)))
        pts = [(front_x, yl), (front_x, yr)] + arc
        radii = [front_radius, front_radius] + [12] + [0] * 15 + [12]
        return fillet(pts, radii)

    # Revolving frame: dark deck plate; square front, curved tail.
    p.profile([tail_outline(140.0, 9.0, 6)], 'XY', 8, 16, dark, bevel=2.0)

    # Counterweight: tall block at the tail, its back an arc of the tail radius.
    cw_loop = tail_outline(cw_front, 0.0, 0)
    p.profile([cw_loop], 'XY', 56, 96, paint, bevel=6.0)    # top 2040 mm above ground
    p.profile([cw_loop], 'XY', 13, 10, dark, bevel=2.0)
    # Recessed lamp pockets in the rear face.
    for sy in (-1, 1):
        a = math.asin(sy * 70.0 / tail_r)
        x = -tail_r * math.cos(a)
        yaw = -math.degrees(a)
        p.box((x + 2, sy * 70, 92), (6, 22, 10), dark, bevel=1.5, rot=ue_rotation(yaw=yaw))
        p.box((x - 1, sy * 70 * 0.995, 92), (2, 18, 7), "M_Chrome", bevel=0.8, rot=ue_rotation(yaw=yaw))

    # Engine house between the counterweight and the cab / tank, flush with
    # the counterweight top, with the raised engine hood (top 2280 mm above
    # ground in the manual's side view) over the engine.
    hood = fillet([(cw_front, 16.0), (h0, 16.0), (h0, 98.0), (h0 - 10, 104.0), (-132.0, 104.0), (-140.0, 128.0),
                   (-240.0, 128.0), (-247.0, 104.0), (cw_front, 104.0)],
                  [0, 0, 6, 6, 4, 8, 8, 4, 0])
    hood_w = left + right - 4
    p.profile([hood], 'XZ', mid_y, hood_w, paint, bevel=4.0)
    span = h0 - cw_front
    # Louvres on the right side panel and on top.
    for i in range(7):
        x = cw_front + 14 + (span - 28) * i / 6
        p.box((x, right - 1.5, 66), (6, 2, 52), dark, bevel=0.8, segments=1)
    for i in range(6):
        x = -232 + 18 * i
        p.box((x, 40, 128.5), (8, 70, 2), dark, bevel=0.8, segments=1)
    # Door seams and handle on the left side panel.
    for f in (1 / 3, 2 / 3):
        p.box((cw_front + span * f, -left + 1.5, 66), (1.2, 1.5, 92), dark, bevel=0.4, segments=1)
    p.box((cw_front + span * 0.5, -left + 0.5, 60), (14, 2, 3), "M_Chrome", bevel=0.6)
    # Exhaust stack and air intake.
    p.cylinder((-200, 70, 126), (-200, 70, 160), 6.5, dark, segments=20)
    p.cylinder((-200, 70, 160), (-200, 70, 162), 7.5, dark, segments=20)
    p.box((-160, 100, 134), (26, 26, 14), dark, bevel=3.0)

    # Right front: tank and tool box housing with a sloped front.
    tank = fillet([(h0, 16.0), (128.0, 16.0), (138.0, 40.0), (138.0, 84.0), (120.0, 104.0), (h0, 104.0)],
                  [0, 2, 8, 10, 10, 2])
    tank_y = right - 2 - 33
    p.profile([tank], 'XZ', tank_y, 66, paint, bevel=4.0)
    for x in (20.0, 75.0):
        p.box((x, right - 1.5, 55), (1.2, 1.5, 70), dark, bevel=0.4, segments=1)
    p.box((48, right - 0.5, 60), (14, 2, 3), "M_Chrome", bevel=0.6)
    # Handrails on the housing and steps at the front.
    x0, x1 = -40.0, 110.0
    for y in (tank_y - 24, tank_y + 26):
        p.cylinder((x0, y, 104), (x0, y, 132), 1.6, paint, segments=10)
        p.cylinder((x1, y, 104), (x1, y, 132), 1.6, paint, segments=10)
        p.cylinder((x0, y, 132), (x1, y, 132), 1.6, paint, segments=10)
    for z in (30.0, 60.0):
        p.box((141, tank_y + 9, z), (8, 34, 3), steel, bevel=0.6)
    # Anti-slip top plates.
    p.box((40, tank_y, 104.8), (150, 60, 1.2), "M_Wear", bevel=0.4)

    # Left: filler between the cab and the engine house, and a low step
    # ahead of the cab.
    cab_y = cab.CAB_ORIGIN_IN_SWING[1]
    p.box((-60, cab_y, 60), (12, 2 * cab.HALF_W, 88), paint, bevel=2.0)
    p.box((145, cab_y - 23, 12), (14, 40, 4), steel, bevel=0.8)

    # Boom foot: two tower plates with bosses either side of the boom's foot
    # boss, and the boom cylinder lugs.
    fx, fy, fz = BOOM_FOOT
    tower = fillet([(fx - 70, 14), (fx + 35, 14), (fx + 25, fz + 10), (fx, fz + 30), (fx - 25, fz + 20)],
                   [2, 4, 10, 18, 8])
    for sy in (-1, 1):
        y = fy + sy * 29
        p.profile([tower], 'XZ', y, 8, paint, bevel=1.5)
        p.cylinder((fx, y - sy * 4, fz), (fx, y + sy * 6, fz), 14, paint, segments=24)
        p.cylinder((fx, y + sy * 6, fz), (fx, y + sy * 8, fz), 6, steel, segments=16)
    for name in ("BoomCylLeft", "BoomCylRight"):
        _, (ax, ay, az), _, _, _, _ = CYLINDERS[name]
        for dy in (-7.0, 7.0):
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
    # Traced from the manual's side view (boom frame: foot pin to arm pin).
    outline = [(-24, 10), (24, 46), (84, 80), (156, 119), (216, 143), (268, 153), (324, 141), (397, 111),
               (470, 73), (530, 38), (L - 10, 24), (L + 8, 0), (L - 10, -24), (520, 2), (475, 25), (404, 44),
               (317, 62), (239, 68), (183, 58), (146, 42), (60, 10), (-10, -24)]
    outline = fillet(outline, [12, 14, 24, 30, 30, 30, 30, 30, 30, 14, 10, 6, 10, 14, 30, 30, 30, 30, 30, 24,
                               14, 12])
    p.profile([outline], 'XZ', 0, 50, "M_Paint", bevel=3.5)
    boss(p, 0, 0, 26, 48)          # foot boss, between the tower plates
    boss(p, L, 0, 22, 58)
    # Boom cylinder rod-end bosses on both sides.
    _, _, _, (bx, by, bz), _, _ = CYLINDERS["BoomCylRight"]
    for sy in (-1, 1):
        p.cylinder((bx, sy * 24, bz), (bx, sy * 40, bz), 9, "M_Paint", segments=20)
        p.cylinder((bx, sy * 40, bz), (bx, sy * 43, bz), 3.5, "M_Steel", segments=12)
    # Arm cylinder base lugs on the boom top.
    _, (ax, ay, az), _, _, _, _ = CYLINDERS["ArmCyl"]
    for dy in (-12.0, 12.0):
        lug = fillet([(ax - 30, az - 22), (ax + 30, az - 18), (ax + 10, az + 10), (ax - 10, az + 10)], [2, 2, 9, 9])
        p.profile([lug], 'XZ', dy, 6, "M_Paint", bevel=1.2)
    p.cylinder((ax, -17, az), (ax, 17, az), 4, "M_Steel", segments=14)
    # Hydraulic lines along the top (pairs of steel pipes).
    for dy in (-8.0, 8.0):
        p.cylinder((40, dy, 62), (268, dy, 156), 1.6, "M_Steel", segments=8)
        p.cylinder((268, dy, 156), (470, dy, 76), 1.6, "M_Steel", segments=8)
        p.cylinder((470, dy, 76), (L - 30, dy, 32), 1.6, "M_Steel", segments=8)
    # Work light on the left of the boom.
    p.box((120, -28, 80), (10, 6, 8), "M_PaintDark", bevel=1.5)
    p.box((125, -28, 80), (1.5, 5, 6), "M_Chrome", bevel=0.5)


def build_arm(p):
    L = ARM_LENGTH
    outline = [(-100, 32), (-82, 54), (-30, 68), (60, 58), (L - 15, 20), (L + 6, 0), (L - 15, -20),
               (60, -38), (-10, -38), (-62, -10)]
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
    # Guide link pin boss, flush with the arm side plates.
    gx, _, gz = GUIDE_PIN
    boss(p, gx, gz, 9, 2 * (GUIDE_Y - LINK_T / 2))
    # Wear plate under the arm tip and hydraulic lines along the side.
    p.box((L - 40, 0, -20), (60, 36, 2.5), "M_Wear", bevel=0.8, rot=ue_rotation(pitch=5))
    for dy in (-6.0, 6.0):
        p.cylinder((-40, dy, 64), (60, dy, 47), 1.5, "M_Steel", segments=8)


# Bucket side view traced from the DX225LC manual (page 57), in the bucket
# frame: X from the hinge pin to the tooth tips, +Z toward the shell. The
# mouth runs roughly along X, so the opening faces -Z.
BUCKET_SHELL = [(146, 2), (134, 18), (109, 44), (81, 79), (70, 88), (60, 94), (48, 95), (35, 90), (22, 81),
                (10, 71), (3, 60), (0, 45), (3, 25), (10, 10)]
BUCKET_MOUTH = [(14, 6), (95, 12), (130, 5)]


def offset_inward(points, centre, t):
    out = []
    for x, z in points:
        dx, dz = centre[0] - x, centre[1] - z
        d = math.hypot(dx, dz)
        out.append((x + dx / d * t, z + dz / d * t))
    return out


def build_bucket(p):
    width = 105.0
    centre = (62.0, 45.0)
    # Wrapper: the shell from the cutting edge round the bottom and back to
    # the hinge, as a 3 cm band.
    outer = BUCKET_SHELL
    inner = offset_inward(outer, centre, 3.0)
    band = fillet(outer + list(reversed(inner)), [1] + [8] * (len(outer) - 2) + [1, 1] + [6] * (len(inner) - 2) + [1])
    p.profile([band], 'XZ', 0, width, "M_Paint", bevel=0.8)
    # Side plates: the whole silhouette, shell to mouth.
    side = fillet(outer + list(reversed(BUCKET_MOUTH)), [2] + [8] * (len(outer) - 2) + [3, 3, 3, 2])
    for sy in (-1, 1):
        p.profile([side], 'XZ', sy * (width / 2 + 1.5), 3, "M_Paint", bevel=0.6)
        # Side cutter along the mouth at the front corner.
        p.profile([[(96, 11), (130, 5), (128, 22), (104, 30)]], 'XZ', sy * (width / 2 + 3.5), 2.5, "M_Wear",
                  bevel=0.4)
    # Cutting edge and teeth, pointing on along the lip.
    lip = math.degrees(math.atan2(2 - 18, 146 - 134))
    p.box((132, 0, 8), (12, width + 2, 4), "M_Wear", bevel=0.8, rot=ue_rotation(pitch=lip * 0.5))
    for i in range(5):
        y = -42 + 21 * i
        p.box((136, y, 6), (12, 10, 9), "M_Wear", bevel=1.5, rot=ue_rotation(pitch=-17))
        p.cylinder((140, y, 5), (150, y, 1), 4.2, "M_Wear", radius_b=1.3, segments=10)
    # Wear strips on the underside of the shell.
    for (x0, z0), (x1, z1) in zip(outer[1:4], outer[2:5]):
        a = math.degrees(math.atan2(z1 - z0, x1 - x0))
        for y in (-34.0, 0.0, 34.0):
            p.box(((x0 + x1) / 2, y, (z0 + z1) / 2 + 1.0), (math.hypot(x1 - x0, z1 - z0) * 0.8, 5, 2), "M_Wear",
                  bevel=0.6, rot=ue_rotation(pitch=a))
    # Lifting eye on the back of the shell.
    p.profile([fillet([(1, 60), (12, 72), (20, 80), (12, 84), (3, 78)], [2, 3, 3, 3, 3])], 'XZ', 0, 5, "M_Paint",
              bevel=0.6)
    # Hinge and link lugs on the back, either side of the arm tip; the
    # bucket pin and the push link pin both go through them.
    lx, _, lz = LINK_PIN
    lug = fillet([(-10, -11), (14, -6), (16, 22), (6, 50), (lx + 2, lz + 12), (lx - 11, lz + 4), (-16, 12)],
                 [5, 4, 8, 8, 9, 9, 6])
    for sy in (-1, 1):
        p.profile([lug], 'XZ', sy * BUCKET_LUG_Y, 7, "M_Paint", bevel=1.2)
    boss(p, 0, 0, 11, 2 * BUCKET_LUG_Y + 7, material="M_Paint")
    boss(p, lx, lz, 9, 2 * PUSH_Y - 4, material="M_Paint")


def link_plate(p, length, y, radius, material="M_Paint"):
    """One dog-bone link plate from (0, 0) to (length, 0), in the XZ plane."""
    outline = fillet([(0, -radius), (length, -radius * 0.9), (length, radius * 0.9), (0, radius)],
                     [radius - 0.5, radius * 0.9 - 0.5, radius * 0.9 - 0.5, radius - 0.5], segments=10)
    p.profile([outline], 'XZ', y, LINK_T, material, bevel=0.8)


def build_guide_link(p):
    """Pair of plates from the arm's guide pin (origin) to the linkage joint
    at X GUIDE_LENGTH, with the joint's cross pin."""
    for sy in (-1, 1):
        link_plate(p, GUIDE_LENGTH, sy * GUIDE_Y, 9.0)
    p.cylinder((GUIDE_LENGTH, -GUIDE_Y - 3, 0), (GUIDE_LENGTH, GUIDE_Y + 3, 0), 4.5, "M_Steel", segments=16)
    p.cylinder((0, -GUIDE_Y - 3, 0), (0, GUIDE_Y + 3, 0), 4.0, "M_Steel", segments=16)


def build_push_link(p):
    """Pair of plates from the bucket's link pin (origin) to the linkage joint
    at X PUSH_LENGTH, tied by a cross tube."""
    for sy in (-1, 1):
        link_plate(p, PUSH_LENGTH, sy * PUSH_Y, 8.0)
    p.cylinder((PUSH_LENGTH * 0.55, -PUSH_Y, 0), (PUSH_LENGTH * 0.55, PUSH_Y, 0), 4.0, "M_Paint", segments=16)
    p.cylinder((0, -PUSH_Y - 2.5, 0), (0, PUSH_Y + 2.5, 0), 3.8, "M_Steel", segments=16)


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
        "\tinline const TCHAR* const GuideLinkPath = TEXT(\"/Game/Excavator/Machine/SM_GuideLink.SM_GuideLink\");",
        "\tinline const TCHAR* const PushLinkPath = TEXT(\"/Game/Excavator/Machine/SM_PushLink.SM_PushLink\");",
        "",
        "\t// Bucket linkage. The guide link turns on GuidePin (arm frame), the push",
        "\t// link on LinkPin (bucket frame); they meet at the bucket cylinder's rod",
        "\t// eye. Of the two circle crossings, take the one to the left of GuidePin",
        "\t// -> LinkPin in the arm's X-Z plane (positive cross product).",
        "\tinline const FVector GuidePin = {gp};",
        "\tinline const FVector LinkPin = {lp};",
        "\tconstexpr float GuideLinkLength = {gl:.1f}f;",
        "\tconstexpr float PushLinkLength = {pl:.1f}f;",
        "",
        "\t// Which link a cylinder pin is on. Linkage: the rod eye is the bucket",
        "\t// linkage joint, in the arm frame, and RodPin is unused.",
        "\tenum class ELink : uint8 {{ Swing, Boom, Arm, Bucket, Linkage }};",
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
    lines = [l.format(gp=vec(GUIDE_PIN), lp=vec(LINK_PIN), gl=GUIDE_LENGTH, pl=PUSH_LENGTH)
             if any(k in l for k in ("{gp}", "{lp}", "{gl", "{pl", "{{")) else l for l in lines]
    for name, (bl, a, rl, b, _, _) in CYLINDERS.items():
        lines.append("\t\t{{ TEXT(\"{n}\"), ELink::{bl}, {a}, ELink::{rl}, {b}, "
                     "TEXT(\"/Game/Excavator/Machine/SM_{n}Barrel.SM_{n}Barrel\"), "
                     "TEXT(\"/Game/Excavator/Machine/SM_{n}Rod.SM_{n}Rod\") }},".format(
                         n=name, bl=bl, rl=rl, a=vec(a), b=vec(b or (0.0, 0.0, 0.0))))
    lines += ["\t};", "}", ""]
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines))


def build_parts():
    parts = {}
    for name, fn in (("SM_Undercarriage", build_undercarriage), ("SM_Upper", build_upper),
                     ("SM_Boom", build_boom), ("SM_Arm", build_arm), ("SM_Bucket", build_bucket),
                     ("SM_GuideLink", build_guide_link), ("SM_PushLink", build_push_link)):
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
