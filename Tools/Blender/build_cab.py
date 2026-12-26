"""Builds the excavator operator cab as FBX meshes for Unreal.

Everything is generated from code, so dimensions can be changed here and
the meshes rebuilt. Run with Blender 4.2 or newer:

    blender --background --python Tools/Blender/build_cab.py -- --repo .

or with the `bpy` Python module (pip install bpy):

    python Tools/Blender/build_cab.py --repo .

Outputs (paths relative to --repo):
    Art/Cab/SM_CabInterior.fbx        frame, panels, seat, consoles, monitor
    Art/Cab/SM_CabGlass.fbx           window panes (separate so they can be hidden)
    Art/Cab/SM_JoystickLeft.fbx       moving joystick; mesh origin = pivot
    Art/Cab/SM_JoystickRight.fbx
    Art/Cab/SM_TravelLeverLeft.fbx    moving travel lever + pedal; origin = pivot
    Art/Cab/SM_TravelLeverRight.fbx
    Source/ExcaSimulator/CabLayout.h  pivots and eye point for the pawn
    Docs/images/cab_*.png             preview renders (with --preview)

Coordinates in this file are Unreal's: centimetres, X forward, Y right,
Z up, measured in the cab frame (origin at the centre of the cab floor).
They are converted to Blender's right-handed metres (Y left) when building.
The FBX files are exported X forward / Z up, which Unreal imports without
any rotation.
"""

import argparse
import math
import os
import sys

import bpy  # first: the bpy module provides bmesh and mathutils
import bmesh
from mathutils import Matrix, Vector

# ---------------------------------------------------------------------------
# Layout (Unreal cm, cab frame)
# ---------------------------------------------------------------------------

CAB_ORIGIN_IN_SWING = (39.0, -92.0, 20.0)  # cab floor centre (left side flush with the 1400 mm upper half width), in the pawn's SwingPivot frame

# Shell outlines are traced from a side photo of a Cat 320 cab (left side,
# roughly square on). Photo pixels were scaled so the cab is 180 cm from
# sill to roof top, which makes it 192 cm long. The pixel
# points are kept below so the outlines can be re-traced.
HALF_L = 96.0     # cab half length (X)
HALF_W = 48.0     # cab half width (Y)
HEIGHT = 172.0    # floor to the top of the side frames; the roof sits on top
SIDE_T = 6.0      # side frame thickness
POST = SIDE_T
FRONT_SPLIT_Z = 70.0
REAR_SILL_Z = 100.0
# The front pillars stand almost upright below the windshield split, then
# bend back above it (traced from the photos).
FRONT_LEAN_LOWER = 2.0   # lean over the lower pane, floor to the split
FRONT_LEAN_UPPER = 14.0  # lean over the upper pane, split to the top

# Seat: the centre of its base sits 3/5 of the floor length back from the
# front. The consoles, joysticks and eye point move with it.
SEAT_X = HALF_L - 0.6 * 2 * HALF_L
SEAT_BASE_STRETCH = 1.3  # seat base plates, front to back
BACK_RECLINE = 10.0  # extra backrest recline, degrees, about the cushion's rear edge

EYE = (SEAT_X - 12.0, 0.0, 121.0)
JOYSTICK_PIVOTS = {"Left": (SEAT_X + 28.0, -34.0, 62.0), "Right": (SEAT_X + 28.0, 34.0, 62.0)}
# Pedals and travel levers close to the lower windshield.
TRAVEL_PIVOTS = {"Left": (70.0, -8.0, 4.0), "Right": (70.0, 8.0, 4.0)}

# Photo pixel -> cab cm: x pixels run rear-ward from the front edge at 242,
# y pixels run down from the roof; 0.351 cm per pixel.
PHOTO_FRONT_PX, PHOTO_SILL_PY, PHOTO_CM_PER_PX = 242.0, 602.0, 0.351


def from_photo(px, py):
    return (HALF_L - (px - PHOTO_FRONT_PX) * PHOTO_CM_PER_PX, (PHOTO_SILL_PY - py) * PHOTO_CM_PER_PX)


def front_x(z):
    """X of the front face at height z: nearly upright up to the split,
    leaning back more above it."""
    if z <= FRONT_SPLIT_Z:
        return HALF_L - FRONT_LEAN_LOWER * z / FRONT_SPLIT_Z
    return HALF_L - FRONT_LEAN_LOWER - FRONT_LEAN_UPPER * (z - FRONT_SPLIT_Z) / (HEIGHT - FRONT_SPLIT_Z)


def front_pitch(z):
    """Pitch in degrees of the front face at height z (the split bar takes
    the mean of the two panes)."""
    lower = math.degrees(math.atan2(FRONT_LEAN_LOWER, FRONT_SPLIT_Z))
    upper = math.degrees(math.atan2(FRONT_LEAN_UPPER, HEIGHT - FRONT_SPLIT_Z))
    if abs(z - FRONT_SPLIT_Z) < 1e-6:
        return (lower + upper) / 2
    return lower if z < FRONT_SPLIT_Z else upper


# Window outlines in the side plane (X, Z), traced from the photo.
DOOR_UPPER = [from_photo(*p) for p in ((570, 140), (335, 140), (302, 380), (570, 380))]
DOOR_LOWER = [from_photo(*p) for p in ((572, 395), (287, 395), (287, 590), (572, 590))]
QUARTER = [from_photo(*p) for p in ((605, 125), (710, 135), (740, 185), (745, 235), (730, 285),
                                     (700, 360), (665, 460), (640, 560), (635, 590), (605, 590))]
DOOR_FRONT_X = from_photo(282, 0)[0]
DOOR_REAR_X = from_photo(600, 0)[0]
B_POST_X = (from_photo(572, 0)[0], from_photo(605, 0)[0])

# Look follows photos of a current 20 t class cab (Cat 320 review images):
# gloss black frame and roof, light grey interior panels, dark consoles and
# seat, yellow seat adjustment handles. No logos.
# name: (base colour (linear), metallic, roughness, alpha)
MATERIALS = {
    "M_CabFrame":      ((0.012, 0.012, 0.014), 0.0, 0.28, 1.0),
    "M_InteriorPanel": ((0.40, 0.41, 0.42), 0.0, 0.60, 1.0),
    "M_CabTrim":       ((0.030, 0.031, 0.034), 0.0, 0.65, 1.0),
    "M_Rubber":        ((0.010, 0.010, 0.010), 0.0, 0.90, 1.0),
    "M_FloorMat":      ((0.035, 0.036, 0.038), 0.0, 0.85, 1.0),
    "M_SeatFabric":    ((0.030, 0.032, 0.036), 0.0, 0.95, 1.0),
    "M_SeatBolster":   ((0.012, 0.012, 0.014), 0.0, 0.70, 1.0),
    "M_Carpet":        ((0.015, 0.015, 0.016), 0.0, 1.00, 1.0),
    "M_Accent":        ((0.80, 0.50, 0.02), 0.0, 0.45, 1.0),
    "M_Metal":         ((0.55, 0.56, 0.58), 1.0, 0.35, 1.0),
    "M_Screen":        ((0.01, 0.03, 0.05), 0.0, 0.15, 1.0),
    "M_Button":        ((0.60, 0.06, 0.03), 0.0, 0.40, 1.0),
    "M_Glass":         ((0.45, 0.52, 0.52), 0.0, 0.05, 0.18),
}


MIRROR = Matrix.Diagonal((1.0, -1.0, 1.0))


def ue_point(p):
    return Vector((p[0] / 100.0, -p[1] / 100.0, p[2] / 100.0))


def ue_rotation_ue(pitch=0.0, yaw=0.0, roll=0.0):
    """Unreal FRotator (degrees) as a 3x3 rotation in Unreal's axes."""
    p, y, r = (math.radians(a) for a in (pitch, yaw, roll))
    cp, sp, cy, sy, cr, sr = math.cos(p), math.sin(p), math.cos(y), math.sin(y), math.cos(r), math.sin(r)
    x_axis = (cp * cy, cp * sy, sp)
    y_axis = (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, -sr * cp)
    z_axis = (-(cr * sp * cy + sr * sy), cy * sr - cr * sp * sy, cr * cp)
    return Matrix((x_axis, y_axis, z_axis)).transposed()


def ue_rotation(pitch=0.0, yaw=0.0, roll=0.0):
    """Unreal FRotator (degrees) as a Blender 3x3 rotation."""
    return MIRROR @ ue_rotation_ue(pitch, yaw, roll) @ MIRROR


# ---------------------------------------------------------------------------
# Mesh building on one bmesh per output mesh
# ---------------------------------------------------------------------------

class Part:
    def __init__(self, name, origin=(0.0, 0.0, 0.0)):
        self.name = name
        self.bm = bmesh.new()
        self.materials = []
        # Where the object sits in the cab frame. Geometry passed to the
        # builders below is relative to it (the joint pivot for moving parts).
        self.origin = ue_point(origin)

    def _mat(self, name):
        if name not in self.materials:
            self.materials.append(name)
        return self.materials.index(name)

    def _finish(self, before, material, matrix, smooth):
        new_faces = [f for f in self.bm.faces if f not in before]
        verts = {v for f in new_faces for v in f.verts}
        bmesh.ops.transform(self.bm, matrix=matrix, verts=list(verts))
        index = self._mat(material)
        for f in new_faces:
            f.material_index = index
            f.smooth = smooth
        return new_faces

    def _place(self, center, rot):
        return Matrix.Translation(ue_point(center)) @ rot.to_4x4()

    def box(self, center, size, material, bevel=0.8, segments=2, rot=None, smooth=True):
        """Bevelled box. center/size in cm; bevel radius in cm."""
        before = set(self.bm.faces)
        scale = Matrix.Diagonal((size[0] / 100.0, size[1] / 100.0, size[2] / 100.0, 1.0))
        geom = bmesh.ops.create_cube(self.bm, size=1.0, matrix=scale)
        verts = geom["verts"]
        if bevel > 0.0:
            edges = list({e for v in verts for e in v.link_edges})
            limit = min(size) * 0.49
            bmesh.ops.bevel(self.bm, geom=verts + edges, offset=min(bevel, limit) / 100.0,
                            offset_type='OFFSET', segments=segments, profile=0.5,
                            affect='EDGES', clamp_overlap=True)
        return self._finish(before, material, self._place(center, rot or Matrix.Identity(3)), smooth)

    def cushion(self, center, size, material, rot=None):
        """Soft, well-rounded box for seat pads."""
        radius = min(size) * 0.42
        return self.box(center, size, material, bevel=radius, segments=5, rot=rot)

    def cylinder(self, a, b, radius, material, radius_b=None, segments=20, smooth=True):
        """Cylinder (or cone) from point a to point b, cm."""
        before = set(self.bm.faces)
        pa, pb = ue_point(a), ue_point(b)
        axis = pb - pa
        rot = axis.to_track_quat('Z', 'Y').to_matrix().to_4x4()
        matrix = Matrix.Translation((pa + pb) * 0.5) @ rot
        bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=segments,
                              radius1=radius / 100.0,
                              radius2=(radius if radius_b is None else radius_b) / 100.0,
                              depth=axis.length, matrix=Matrix.Identity(4))
        return self._finish(before, material, matrix, smooth)

    def ellipsoid(self, center, radii, material, rot=None, segments=24):
        before = set(self.bm.faces)
        bmesh.ops.create_uvsphere(self.bm, u_segments=segments, v_segments=segments // 2,
                                  radius=1.0, matrix=Matrix.Diagonal((radii[0] / 100.0, radii[1] / 100.0,
                                                                      radii[2] / 100.0, 1.0)))
        return self._finish(before, material, self._place(center, rot or Matrix.Identity(3)), True)

    def profile(self, loops, plane, offset, thickness, material, bevel=1.0, rot=None,
                pivot=(0.0, 0.0, 0.0), smooth=True):
        """Extrudes a 2D outline, with optional holes, into a slab.

        loops: list of point lists in cm, the first the outline and the rest
        holes. Use fillet() to round corners. plane picks the axes the 2D
        points map to, in Unreal terms:
            'XZ': (X, Z), extruded along Y (side views)
            'YZ': (Y, Z), extruded along X (front and rear views)
            'XY': (X, Y), extruded along Z (top views)
        offset is the slab's centre along the extrusion axis. rot (an
        ue_rotation) turns the slab about pivot before it is placed.
        """
        curve = bpy.data.curves.new("ProfileCurve", type='CURVE')
        curve.dimensions = '2D'
        curve.fill_mode = 'BOTH'
        curve.extrude = max(thickness / 2.0 - bevel, 0.01)
        curve.bevel_depth = bevel
        curve.bevel_resolution = 2 if bevel > 0 else 0
        curve.offset = 0.0
        for loop in loops:
            spline = curve.splines.new('POLY')
            spline.points.add(len(loop) - 1)
            for point, (u, v) in zip(spline.points, loop):
                point.co = (u, v, 0.0, 1.0)
            spline.use_cyclic_u = True
        obj = bpy.data.objects.new("ProfileTmp", curve)
        bpy.context.scene.collection.objects.link(obj)
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        bpy.data.objects.remove(obj)
        bpy.data.curves.remove(curve)

        # Curve space (cm) -> Blender metres, per plane. All proper rotations.
        if plane == 'XZ':
            axes = Matrix(((1, 0, 0), (0, 0, -1), (0, 1, 0)))
            shift = Vector((0, -offset, 0))
        elif plane == 'YZ':
            axes = Matrix(((0, 0, -1), (-1, 0, 0), (0, 1, 0)))
            shift = Vector((offset, 0, 0))
        elif plane == 'XY':
            axes = Matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))
            shift = Vector((0, 0, offset))
        else:
            raise ValueError(plane)
        to_blender = Matrix.Translation(shift / 100.0) @ (axes * 0.01).to_4x4()
        if rot is not None:
            pv = ue_point(pivot)
            to_blender = Matrix.Translation(pv) @ rot.to_4x4() @ Matrix.Translation(-pv) @ to_blender

        before = set(self.bm.faces)
        self.bm.from_mesh(mesh)
        bpy.data.meshes.remove(mesh)
        return self._finish(before, material, to_blender, smooth)

    def to_object(self, materials):
        mesh = bpy.data.meshes.new(self.name)
        bmesh.ops.remove_doubles(self.bm, verts=self.bm.verts, dist=1e-6)
        self.bm.normal_update()
        self.bm.to_mesh(mesh)
        self.bm.free()
        for name in self.materials:
            mesh.materials.append(materials[name])
        box_project_uvs(mesh)
        mesh.set_sharp_from_angle(angle=math.radians(35.0))
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        return obj


def fillet(points, radii, segments=6):
    """Rounds the corners of a closed polygon. radii: one per point, or a
    single value; 0 keeps a sharp corner."""
    if not isinstance(radii, (list, tuple)):
        radii = [radii] * len(points)
    out = []
    n = len(points)
    for i in range(n):
        p = Vector(points[i])
        r = radii[i]
        if r <= 0:
            out.append((p.x, p.y))
            continue
        a = Vector(points[i - 1]) - p
        b = Vector(points[(i + 1) % n]) - p
        la, lb = a.length, b.length
        a.normalize()
        b.normalize()
        angle = a.angle(b)
        if angle < 1e-3 or angle > math.pi - 1e-3:
            out.append((p.x, p.y))
            continue
        d = min(r / math.tan(angle / 2.0), la * 0.49, lb * 0.49)
        r = d * math.tan(angle / 2.0)
        start, end = p + a * d, p + b * d
        bis = (a + b).normalized()
        center = p + bis * (r / math.sin(angle / 2.0))
        v0, v1 = start - center, end - center
        sweep = math.atan2(v0.x * v1.y - v0.y * v1.x, v0.dot(v1))
        base = math.atan2(v0.y, v0.x)
        for k in range(segments + 1):
            t = base + sweep * k / segments
            out.append((center.x + r * math.cos(t), center.y + r * math.sin(t)))
    return out


def box_project_uvs(mesh, metres_per_tile=1.0):
    """World-scale box projection so tiling PBR materials line up."""
    uv = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        n = poly.normal
        ax = max(range(3), key=lambda i: abs(n[i]))
        u_axis, v_axis = [(1, 2), (0, 2), (0, 1)][ax]
        for li in poly.loop_indices:
            co = mesh.vertices[mesh.loops[li].vertex_index].co
            uv.data[li].uv = (co[u_axis] / metres_per_tile, co[v_axis] / metres_per_tile)


def make_materials():
    result = {}
    for name, (color, metallic, roughness, alpha) in MATERIALS.items():
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Alpha"].default_value = alpha
        mat.diffuse_color = (*color, alpha)
        result[name] = mat
    return result


# ---------------------------------------------------------------------------
# Cab
# ---------------------------------------------------------------------------

def side_outline():
    """Side silhouette of one side frame: rounded front-top corner, the
    front leaning back, a tighter rear-top corner."""
    return fillet([(-HALF_L, 0.0), (HALF_L, 0.0), (front_x(FRONT_SPLIT_Z), FRONT_SPLIT_Z),
                   (front_x(HEIGHT), HEIGHT), (-HALF_L, HEIGHT)],
                  [2.0, 2.0, 12.0, 18.0, 10.0])


def window_loops(side):
    """Window openings for the left or right side frame (X, Z)."""
    quarter = fillet(QUARTER, [5, 10, 8, 0, 0, 0, 0, 0, 3, 3], segments=4)
    if side == "Left":
        upper = fillet(DOOR_UPPER, [4, 24, 3, 3])
        lower = fillet(DOOR_LOWER, [3, 3, 6, 3])
        return [upper, lower, quarter]
    # Right side: one tall pane reaching nearly to the floor, same quarter.
    top_z, bottom_z = DOOR_UPPER[0][1], DOOR_LOWER[2][1]
    pane = fillet([(B_POST_X[0], top_z), (DOOR_UPPER[1][0] + 2, top_z),
                   (front_x(bottom_z) - 14, bottom_z), (B_POST_X[0], bottom_z)], [4, 22, 3, 3])
    return [pane, quarter]


def build_frame(cab):
    frame, panel, trim = "M_CabFrame", "M_InteriorPanel", "M_CabTrim"
    y_side = HALF_W - SIDE_T / 2

    # Floor with a ribbed rubber mat.
    cab.box((0, 0, -2), (2 * HALF_L, 2 * HALF_W, 4), trim, bevel=0.5)
    cab.box((26, 0, 0.5), (124, 2 * HALF_W - 16, 1.0), "M_FloorMat", bevel=0.4)
    for i in range(9):
        cab.box((36, -32 + 8 * i, 1.3), (64, 3.2, 0.8), "M_FloorMat", bevel=0.35, segments=1)

    # Side frames: the traced silhouette with the windows cut out.
    for side, sy in (("Left", -1), ("Right", 1)):
        cab.profile([side_outline()] + window_loops(side), 'XZ', sy * y_side, SIDE_T, frame, bevel=1.6)

    # Interior trim on the wide rear pillar, light grey like the photos.
    pillar_inner = [(-HALF_L + 4, 2.0)] + [(x - 1.5, z) for x, z in reversed(QUARTER[1:-1])] + \
                   [(-HALF_L + 4, HEIGHT - 6)]
    radii = [4] + [0] * (len(pillar_inner) - 2) + [4]
    for sy in (-1, 1):
        cab.profile([fillet(pillar_inner, radii)], 'XZ', sy * (HALF_W - SIDE_T - 1.0), 2.0, panel, bevel=0.6)

    # Front: sill, the 70/30 split bar and the header, leaning with the face.
    span = 2 * HALF_W - 2 * SIDE_T + 1
    for z, h in ((3.0, 6.0), (FRONT_SPLIT_Z, 4.0), (HEIGHT - 6.0, 12.0)):
        cab.box((front_x(z) - 3, 0, z), (6, span, h), frame, bevel=1.5, segments=2,
                rot=ue_rotation(pitch=front_pitch(z)))

    # Rear wall with the rear window.
    rear_window = fillet([(-HALF_W + 12, REAR_SILL_Z), (HALF_W - 12, REAR_SILL_Z),
                          (HALF_W - 12, HEIGHT - 10), (-HALF_W + 12, HEIGHT - 10)], 8)
    rear_outline = [(-HALF_W + SIDE_T - 0.5, 0), (HALF_W - SIDE_T + 0.5, 0),
                    (HALF_W - SIDE_T + 0.5, HEIGHT), (-HALF_W + SIDE_T - 0.5, HEIGHT)]
    cab.profile([rear_outline, rear_window], 'YZ', -HALF_L + 2, 4, frame, bevel=1.0)

    # Roof: rounded plate over the frames, a visor at the front, skylight frame.
    roof = fillet([(-HALF_L - 1, -HALF_W - 2), (front_x(HEIGHT) + 2, -HALF_W - 2),
                   (front_x(HEIGHT) + 2, HALF_W + 2), (-HALF_L - 1, HALF_W + 2)], 14)
    skylight = fillet([(-10, -HALF_W + 16), (60, -HALF_W + 16), (60, HALF_W - 16), (-10, HALF_W - 16)], 6)
    cab.profile([roof, skylight], 'XY', HEIGHT + 4, 8, frame, bevel=3.0)
    cab.profile([fillet([(front_x(HEIGHT) - 22, -HALF_W + 2), (front_x(HEIGHT) + 6, -HALF_W + 2),
                         (front_x(HEIGHT) + 6, HALF_W - 2), (front_x(HEIGHT) - 22, HALF_W - 2)], [0, 8, 8, 0])],
                'XY', HEIGHT + 9, 3, frame, bevel=1.2)
    headliner = fillet([(-HALF_L + 4, -HALF_W + SIDE_T + 1), (front_x(HEIGHT) - 6, -HALF_W + SIDE_T + 1),
                        (front_x(HEIGHT) - 6, HALF_W - SIDE_T - 1), (-HALF_L + 4, HALF_W - SIDE_T - 1)], 4)
    cab.profile([headliner, skylight], 'XY', HEIGHT - 1, 2, panel, bevel=0.5)

    # Door details: hinges on the B post, outside latch, inside grab bar.
    y0 = -y_side
    for z in (from_photo(0, 190)[1], from_photo(0, 470)[1]):
        cab.box((DOOR_REAR_X + 2, y0 - 3.5, z), (4, 2, 14), frame, bevel=0.8)
    cab.box((from_photo(300, 0)[0], y0 - 3.5, 15), (8, 2, 5), trim, bevel=0.8)
    cab.cylinder((DOOR_REAR_X + 6, y0 + 5, 70), (DOOR_REAR_X + 6, y0 + 5, 150), 1.2, "M_Rubber")
    for z in (70, 150):
        cab.box((DOOR_REAR_X + 6, y0 + 4, z), (3, 3, 3), trim, bevel=0.6)

    build_rear_wall(cab)

    # Wiper on the upper windshield.
    wx = front_x(76) + 1.5
    cab.cylinder((wx, 30, 76), (front_x(150) + 1.5, 4, 150), 0.6, "M_Metal", segments=8)
    cab.box((wx, 31, 75), (3, 4, 4), "M_Rubber", bevel=0.8)


def build_rear_wall(cab):
    """Light grey rear panel: window above, vents and speakers either side,
    a carpeted storage bay with a net in the middle."""
    panel = "M_InteriorPanel"
    x0 = -HALF_L + 4
    inner = 2 * HALF_W - 2 * SIDE_T - 2
    bay_w, bay_z0, bay_z1 = 46.0, 12.0, 88.0
    side_w = (inner - bay_w) / 2
    wall_x = x0 + 6

    for sy in (-1, 1):
        cab.box((wall_x, sy * (bay_w / 2 + side_w / 2), (2 + REAR_SILL_Z) / 2), (4, side_w, REAR_SILL_Z - 2), panel, bevel=1.2)
    cab.box((wall_x, 0, (bay_z1 + REAR_SILL_Z) / 2), (4, bay_w, REAR_SILL_Z - bay_z1), panel, bevel=1.2)
    cab.box((wall_x, 0, bay_z0 / 2 + 1), (4, bay_w, bay_z0), panel, bevel=1.2)
    cab.box((x0, 0, (bay_z0 + bay_z1) / 2), (1.5, bay_w, bay_z1 - bay_z0), "M_Carpet", bevel=0.5)
    for sy in (-1, 1):
        cab.box((x0 + 3, sy * bay_w / 2, (bay_z0 + bay_z1) / 2), (6, 1.5, bay_z1 - bay_z0), "M_Carpet", bevel=0.3)
    cab.box((x0 + 3, 0, bay_z0 + 0.5), (6, bay_w, 1.5), "M_CabTrim", bevel=0.3)
    cab.box((x0 + 3, 0, bay_z1 - 0.5), (6, bay_w, 1.5), "M_Carpet", bevel=0.3)
    for i in range(6):
        cab.box((wall_x + 2.5, 0, bay_z0 + 4 + 4.5 * i), (0.4, bay_w - 4, 0.4), "M_Rubber", bevel=0.0)
    for i in range(11):
        cab.box((wall_x + 2.5, -bay_w / 2 + 3 + 4 * i, bay_z0 + 15), (0.4, 0.4, 24), "M_Rubber", bevel=0.0)

    for sy in (-1, 1):
        y = sy * (bay_w / 2 + side_w / 2)
        cab.cylinder((wall_x + 2, y, REAR_SILL_Z - 8), (wall_x + 4, y, REAR_SILL_Z - 8), 5.0, "M_CabTrim", segments=28)
        cab.cylinder((wall_x + 4, y, REAR_SILL_Z - 8), (wall_x + 4.6, y, REAR_SILL_Z - 8), 3.5, "M_Rubber", segments=20)
        cab.box((wall_x + 2.4, y, REAR_SILL_Z - 20), (1.2, side_w - 8, 4), "M_CabTrim", bevel=0.5)
        for row in range(5):
            for col in range(5):
                cab.box((wall_x + 2.1, y - 6 + 3 * col, REAR_SILL_Z - 30 - 3 * row), (0.4, 1.2, 1.2), "M_Rubber", bevel=0.0)
        cab.box((wall_x + 2.3, y, 30), (0.8, side_w - 6, 30), panel, bevel=0.6)
        cab.box((wall_x + 2.8, y, 44), (0.8, 4, 1.5), "M_CabTrim", bevel=0.3)


def build_seat_and_consoles(cab):
    trim, fabric, bolster = "M_CabTrim", "M_SeatFabric", "M_SeatBolster"
    sx = SEAT_X  # seat reference

    def recline(points):
        """Tilts backrest points back by BACK_RECLINE about the cushion's rear edge."""
        a = math.radians(BACK_RECLINE)
        ox, oz = sx - 20.0, 46.0
        return [(ox + (x - ox) * math.cos(a) - (z - oz) * math.sin(a),
                 oz + (x - ox) * math.sin(a) + (z - oz) * math.cos(a)) for x, z in points]

    # Suspension: bellows rings on a base, yellow handles in front.
    # Base plates and bellows are SEAT_BASE_STRETCH longer front to back.
    k = SEAT_BASE_STRETCH
    cab.box((sx, 0, 3), (40 * k, 44, 4), trim, bevel=1.0)
    for i in range(5):
        cab.box((sx, 0, 7 + 4 * i), ((36 - i % 2 * 3) * k, 40 - i % 2 * 3, 3.6), "M_Rubber", bevel=1.6, segments=3)
    cab.box((sx, 0, 29), (44 * k, 46, 4), trim, bevel=1.0)
    front = 22 * k
    cab.box((sx + front + 2, 0, 31), (6, 30, 3), "M_Accent", bevel=1.2, segments=3)
    for y in (-8.0, 8.0):
        cab.box((sx + front + 1, y, 35), (3, 6, 4), "M_Accent", bevel=1.0)
    cab.cylinder((sx + 10, -24, 28), (sx + 10, -27, 28), 3.0, "M_Accent", segments=10)

    # Cushion: side profile with a raised front edge, extruded across.
    cushion = fillet([(sx - 24, 31), (sx + 26, 31), (sx + 27, 41), (sx + 22, 46), (sx, 44),
                      (sx - 24, 45)], [3, 4, 5, 6, 8, 4])
    cab.profile([cushion], 'XZ', 0, 40, fabric, bevel=4.0)
    bolster_cushion = fillet([(sx - 24, 33), (sx + 24, 33), (sx + 24, 44), (sx + 18, 49), (sx - 24, 49)],
                             [3, 4, 5, 6, 4])
    for y in (-21.5, 21.5):
        cab.profile([bolster_cushion], 'XZ', y, 9, bolster, bevel=3.5)

    # Backrest: lumbar curve at the front, slight recline.
    back = recline(fillet([(sx - 22, 46), (sx - 12, 47), (sx - 9, 60), (sx - 10, 80), (sx - 14, 100),
                   (sx - 17, 112), (sx - 29, 112), (sx - 30, 80), (sx - 27, 48)],
                  [3, 3, 8, 10, 8, 6, 6, 10, 3]))
    cab.profile([back], 'XZ', 0, 40, fabric, bevel=4.0)
    back_bolster = [(x + 1.5, z) for x, z in back]
    for y in (-21.5, 21.5):
        cab.profile([back_bolster], 'XZ', y, 9, bolster, bevel=3.5)
    head = recline(fillet([(sx - 18, 116), (sx - 17, 130), (sx - 29, 131), (sx - 29, 116)], 4))
    cab.profile([head], 'XZ', 0, 28, fabric, bevel=3.0)
    for y in (-9.0, 9.0):
        (x0, z0), (x1, z1) = recline([(sx - 22, 110), (sx - 22.5, 117)])
        cab.cylinder((x0, y, z0), (x1, y, z1), 0.9, "M_Metal", segments=10)
    for y in (-24.0, 24.0):
        cab.box((sx - 12, y, 45), (8, 3, 3), "M_Rubber", bevel=0.8)

    # Consoles: one side profile, sloping up to the joystick at the front.
    jx, _, jz = JOYSTICK_PIVOTS["Left"]
    console = fillet([(sx - 26, 20), (jx + 12, 20), (jx + 13, jz - 12), (jx + 8, jz), (jx - 8, jz),
                      (jx - 16, jz - 7), (sx - 26, jz - 7)], [3, 4, 6, 5, 6, 6, 4])
    arm = fillet([(sx - 26, jz - 7), (jx - 18, jz - 7), (jx - 18, jz - 1), (sx - 26, jz - 1)], 3)
    for side, sy in (("Left", -1), ("Right", 1)):
        y = 34.0 * sy
        px, py, pz = JOYSTICK_PIVOTS[side]
        cab.profile([console], 'XZ', y, 15, trim, bevel=2.5)
        cab.profile([arm], 'XZ', y, 13, "M_SeatBolster", bevel=2.5)
        for i in range(4):
            r = 5.2 - 0.6 * i
            cab.cylinder((px, py, pz - 1 + 2.2 * i), (px, py, pz + 1 + 2.2 * i), r, "M_Rubber", segments=24)
        if sy > 0:
            for i in range(10):
                cab.box((px - 12 - 3.4 * (i % 5), y + 3.5 * (1 if i < 5 else -1), jz - 6.4),
                        (2.6, 2.6, 1.6), "M_Button" if i == 0 else "M_Rubber", bevel=0.5)
            cab.cylinder((px - 32, y, jz - 7), (px - 32, y, jz - 4), 3.2, "M_CabTrim", segments=24)
            cab.cylinder((px - 32, y, jz - 4), (px - 32, y, jz - 3), 2.4, "M_Metal", segments=24)

    build_right_front(cab)


def build_right_front(cab):
    """Air duct column on the front-right pillar with a round vent, the
    monitor above it, and the control panel and duct along the right
    window (from the review and product photos)."""
    trim, panel = "M_CabTrim", "M_InteriorPanel"
    y_in = HALF_W - SIDE_T          # inner face of the right side frame

    def vent(center, radius, facing_yaw):
        """Round directional air vent: bezel, recessed louvres, nozzle hub."""
        d = ue_rotation_ue(yaw=facing_yaw) @ Vector((1.0, 0.0, 0.0))
        c = Vector(center)
        cab.cylinder(c - d * 1.0, c + d * 1.2, radius, trim, segments=28)
        cab.cylinder(c + d * 1.2, c + d * 1.6, radius * 0.82, "M_Rubber", segments=28)
        for i in range(3):
            z = (i - 1) * radius * 0.45
            cab.box(tuple(c + d * 1.3 + Vector((0, 0, z))), (0.6, radius * 1.5, 0.5), trim, bevel=0.15,
                    segments=1, rot=ue_rotation(yaw=facing_yaw))
        cab.cylinder(c + d * 1.3, c + d * 2.2, radius * 0.25, trim, segments=16)

    # Duct column in the front-right corner, from the floor up the pillar.
    col_x, col_y = HALF_L - 16.0, y_in - 7.0
    col_top = 96.0
    column = fillet([(col_x - 7, 2), (col_x + 6, 2), (col_x + 6, col_top - 4), (col_x + 2, col_top),
                     (col_x - 7, col_top)], [2, 2, 3, 3, 4])
    cab.profile([column], 'XZ', col_y, 13, panel, bevel=2.0)
    # The vent at the top of the column faces the operator.
    vent((col_x - 7.5, col_y, col_top - 9), 5.0, 180.0 - 20.0)
    # A second, lower vent aimed at the floor and legs.
    vent((col_x - 7.5, col_y, 24.0), 4.0, 180.0 - 30.0)

    # Monitor above the duct, on a short bracket off the pillar.
    yaw, pitch = 180.0 - 25.0, 8.0
    mon_center = Vector((col_x - 4, col_y - 1, col_top + 18))
    mon_rot_ue = ue_rotation_ue(yaw=yaw, pitch=pitch)
    mon_rot = ue_rotation(yaw=yaw, pitch=pitch)
    cab.box(tuple(mon_center), (3, 17, 26), trim, bevel=1.5, segments=3, rot=mon_rot)
    cab.box(tuple(mon_center + mon_rot_ue @ Vector((1.6, 0.0, 0.0))), (0.5, 14, 22), "M_Screen",
            bevel=0.3, segments=1, rot=mon_rot)
    cab.box((col_x - 1, col_y, col_top + 2), (6, 6, 5), trim, bevel=1.2)
    cab.cylinder((col_x - 1, col_y, col_top + 4), tuple(mon_center + mon_rot_ue @ Vector((-2.0, 0.0, -6.0))),
                 1.4, "M_Metal", segments=12)

    # Control panel along the right window, ahead of the right console:
    # a housing with a sloped switch face toward the seat.
    jx, _, jz = JOYSTICK_PIVOTS["Right"]
    x0, x1 = jx + 14.0, col_x - 8.0
    py = y_in - 6.0
    housing = fillet([(x0, 2), (x1, 2), (x1, 50), (x1 - 4, 58), (x0 + 4, 66), (x0, 66)], [2, 2, 3, 4, 4, 2])
    cab.profile([housing], 'XZ', py, 12, trim, bevel=1.8)
    slope = math.degrees(math.atan2(66 - 58, (x1 - 4) - (x0 + 4)))
    face_rot = ue_rotation(pitch=-slope)
    for i in range(6):
        t = (i + 0.5) / 6
        x = x0 + 4 + t * ((x1 - 4) - (x0 + 4))
        z = 66 + t * (58 - 66) + 1.0
        for j, yy in enumerate((-3.0, 1.0)):
            mat = "M_Button" if (i, j) == (0, 0) else ("M_Accent" if (i, j) == (3, 1) else "M_Rubber")
            cab.box((x, py + yy, z), (3.0, 3.0, 1.4), mat, bevel=0.5, rot=face_rot)
    # Two rotary knobs and a key switch at the rear of the panel.
    for i, y in enumerate((-3.5, 1.5)):
        cab.cylinder((x0 + 3, py + y, 66), (x0 + 3, py + y, 68.5), 1.5, "M_CabTrim", segments=16)
    cab.cylinder((x0 + 9, py - 1, 64), (x0 + 9, py - 1, 66.5), 1.0, "M_Metal", segments=12)

    # Duct along the right side wall under the window, with a round vent
    # facing across the cab.
    duct = fillet([(x0 - 6, 70), (x1, 70), (x1, 78), (x0 - 6, 78)], 3)
    cab.profile([duct], 'XZ', y_in - 3.0, 6, panel, bevel=1.5)
    vent(((x0 + x1) / 2, y_in - 6.2, 74), 3.2, -90.0)


def build_glass(glass):
    g, y_side = "M_Glass", HALF_W - SIDE_T / 2
    for side, sy in (("Left", -1), ("Right", 1)):
        for loop in window_loops(side):
            glass.profile([loop], 'XZ', sy * y_side, 0.6, g, bevel=0.0, smooth=False)
    span = 2 * HALF_W - 2 * SIDE_T
    for z0, z1 in ((6.0, FRONT_SPLIT_Z - 2), (FRONT_SPLIT_Z + 2, HEIGHT - 12)):
        zc = (z0 + z1) / 2
        glass.box((front_x(zc) - 3, 0, zc), (0.6, span, z1 - z0), g, bevel=0,
                  rot=ue_rotation(pitch=front_pitch(zc)), smooth=False)
    rear_window = fillet([(-HALF_W + 12, REAR_SILL_Z), (HALF_W - 12, REAR_SILL_Z),
                          (HALF_W - 12, HEIGHT - 10), (-HALF_W + 12, HEIGHT - 10)], 8)
    glass.profile([rear_window], 'YZ', -HALF_L + 2, 0.6, g, bevel=0.0, smooth=False)
    skylight = fillet([(-10, -HALF_W + 16), (60, -HALF_W + 16), (60, HALF_W - 16), (-10, HALF_W - 16)], 6)
    glass.profile([skylight], 'XY', HEIGHT + 6, 0.6, g, bevel=0.0, smooth=False)


def build_joystick(part, side):
    """Joystick shaft and grip. Geometry is relative to the pivot."""
    sy = -1.0 if side == "Left" else 1.0
    part.cylinder((0, 0, 0), (0, 0, 10), 1.1, "M_Metal", segments=14)
    grip_rot = ue_rotation(pitch=-6.0, roll=5.0 * -sy)
    part.ellipsoid((0.5, 0, 19), (3.4, 3.0, 9.5), "M_CabTrim", rot=grip_rot)
    part.ellipsoid((1.2, 0, 15.5), (3.6, 3.3, 5.0), "M_Rubber", rot=grip_rot)
    part.ellipsoid((-0.4, 0, 27.5), (3.0, 3.4, 2.6), "M_CabTrim", rot=grip_rot)   # head
    part.cylinder((-0.6, -1.3, 29.2), (-0.6, -1.3, 30.4), 0.8, "M_Button", segments=12)
    part.cylinder((-0.6, 1.3, 29.2), (-0.6, 1.3, 30.4), 0.8, "M_Rubber", segments=12)
    part.cylinder((-3.0, 0, 27.0), (-4.0, 0, 27.0), 0.9, "M_Rubber", segments=12)  # rocker on the back
    part.box((3.6, 0, 22.0), (1.6, 2.0, 3.0), "M_Rubber", bevel=0.6, rot=ue_rotation(pitch=-6.0))


def build_travel_lever(part, side):
    """Straight travel lever with a T handle, and its pedal. Relative to the pivot."""
    part.box((0, 0, 1), (8, 7, 4), "M_Rubber", bevel=1.2, segments=2)
    top = (-6.0, 0.0, 66.0)
    part.cylinder((0, 0, 0), top, 1.3, "M_CabTrim", segments=14)
    part.cylinder((top[0], -6.5, top[2] + 1.5), (top[0], 6.5, top[2] + 1.5), 1.8, "M_Rubber", segments=18)
    part.box((top[0], 0, top[2]), (3.2, 3.2, 4), "M_CabTrim", bevel=1.0)
    # Pedal hinged with the lever.
    part.box((6, 0, 3), (20, 10, 2.2), "M_FloorMat", bevel=0.8, rot=ue_rotation(pitch=12.0))
    for i in range(4):
        part.box((0 + 4 * i, 0, 4.2 + 0.85 * i), (1.2, 9, 0.6), "M_Rubber", bevel=0.2, rot=ue_rotation(pitch=12.0))


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

def export_fbx(obj, path):
    for o in bpy.context.scene.objects:
        o.select_set(o == obj)
    bpy.context.view_layer.objects.active = obj
    saved = obj.location.copy()
    obj.location = (0.0, 0.0, 0.0)
    bpy.ops.export_scene.fbx(filepath=path, use_selection=True, object_types={'MESH'},
                             axis_forward='X', axis_up='Z', apply_unit_scale=True,
                             apply_scale_options='FBX_SCALE_NONE', mesh_smooth_type='FACE',
                             use_mesh_modifiers=False, add_leaf_bones=False, bake_anim=False,
                             path_mode='STRIP', embed_textures=False)
    obj.location = saved


def write_header(path):
    def vec(p):
        return "FVector({:.1f}f, {:.1f}f, {:.1f}f)".format(*p)

    lines = [
        "#pragma once",
        "",
        "#include \"CoreMinimal.h\"",
        "",
        "// Generated by Tools/Blender/build_cab.py. Edit the script and rebuild,",
        "// not this file. Positions in cm; cab-frame values are relative to the",
        "// cab floor centre (X forward, Y right, Z up).",
        "namespace ExcaCab",
        "{",
        "\t// Cab frame origin in the pawn's SwingPivot frame.",
        "\tinline const FVector OriginInSwing = {};".format(vec(CAB_ORIGIN_IN_SWING)),
        "",
        "\t// Operator eye point, cab frame.",
        "\tinline const FVector EyeLocation = {};".format(vec(EYE)),
        "",
        "\t// Joint pivots, cab frame. The matching meshes have their origin there.",
        "\tinline const FVector JoystickLeftPivot = {};".format(vec(JOYSTICK_PIVOTS["Left"])),
        "\tinline const FVector JoystickRightPivot = {};".format(vec(JOYSTICK_PIVOTS["Right"])),
        "\tinline const FVector TravelLeverLeftPivot = {};".format(vec(TRAVEL_PIVOTS["Left"])),
        "\tinline const FVector TravelLeverRightPivot = {};".format(vec(TRAVEL_PIVOTS["Right"])),
        "",
        "\t// Where Tools/UE/import_cab.py puts the meshes.",
        "\tinline const TCHAR* const InteriorPath = TEXT(\"/Game/Excavator/Cab/SM_CabInterior.SM_CabInterior\");",
        "\tinline const TCHAR* const GlassPath = TEXT(\"/Game/Excavator/Cab/SM_CabGlass.SM_CabGlass\");",
        "\tinline const TCHAR* const JoystickLeftPath = TEXT(\"/Game/Excavator/Cab/SM_JoystickLeft.SM_JoystickLeft\");",
        "\tinline const TCHAR* const JoystickRightPath = TEXT(\"/Game/Excavator/Cab/SM_JoystickRight.SM_JoystickRight\");",
        "\tinline const TCHAR* const TravelLeverLeftPath = TEXT(\"/Game/Excavator/Cab/SM_TravelLeverLeft.SM_TravelLeverLeft\");",
        "\tinline const TCHAR* const TravelLeverRightPath = TEXT(\"/Game/Excavator/Cab/SM_TravelLeverRight.SM_TravelLeverRight\");",
        "}",
        "",
    ]
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines))


def count_tris(obj):
    return sum(len(p.vertices) - 2 for p in obj.data.polygons)


def render_previews(objects, out_dir):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = 'PNG'
    scene.view_settings.view_transform = 'AgX'

    world = bpy.data.worlds.new("World")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.55, 0.65, 0.8, 1.0)
    world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.9
    scene.world = world

    sun = bpy.data.objects.new("Sun", bpy.data.lights.new("Sun", 'SUN'))
    sun.data.energy = 3.5
    sun.data.angle = math.radians(2.0)
    sun.rotation_euler = (math.radians(50), 0.0, math.radians(140))
    scene.collection.objects.link(sun)

    ground_mesh = bpy.data.meshes.new("Ground")
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=30.0)
    bm.to_mesh(ground_mesh)
    bm.free()
    ground = bpy.data.objects.new("Ground", ground_mesh)
    ground.location = (0, 0, -1.0)
    mat = bpy.data.materials.new("Ground")
    mat.use_nodes = True
    mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.18, 0.12, 0.07, 1)
    ground_mesh.materials.append(mat)
    scene.collection.objects.link(ground)

    cam = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
    scene.collection.objects.link(cam)
    scene.camera = cam

    def shoot(name, location_ue, target_ue, lens):
        cam.data.lens = lens
        cam.location = ue_point(location_ue)
        direction = ue_point(target_ue) - cam.location
        cam.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
        scene.render.filepath = os.path.join(out_dir, name)
        bpy.ops.render.render(write_still=True)
        print("wrote", scene.render.filepath)

    glass = objects.get("SM_CabGlass")
    if glass:
        glass.hide_render = True
    shoot("cab_operator_view.png", EYE, (80, 0, 95), 14)
    shoot("cab_rear_view.png", (86, 0, 112), (-70, 0, 62), 17)
    shoot("cab_controls.png", (-30, -20, 125), (0, 8, 55), 16)
    shoot("cab_joystick.png", (12, 8, 92), (-12, 34, 72), 28)
    if glass:
        glass.hide_render = False
    # Stand-ins for the upper structure around the cab, as the pawn has them.
    deck_mat = bpy.data.materials.new("Deck")
    deck_mat.use_nodes = True
    deck_mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.8, 0.5, 0.02, 1)
    ox, oy, oz = CAB_ORIGIN_IN_SWING
    for name, center, size in (("Deck", (-20, 0, 10), (300, 250, 20)),
                               ("EngineHouse", (-115, 0, 70), (110, 250, 100))):
        obj = bpy.data.objects.new(name, bpy.data.meshes.new(name))
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((size[0] / 100, size[1] / 100, size[2] / 100, 1.0)))
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.materials.append(deck_mat)
        obj.location = ue_point((center[0] - ox, center[1] - oy, center[2] - oz))
        scene.collection.objects.link(obj)
    shoot("cab_outside.png", (0, -470, 90), (0, 0, 88), 30)

def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", default=".")
    parser.add_argument("--preview", action="store_true", help="also render PNG previews (slow)")
    args = parser.parse_args(argv)
    repo = os.path.abspath(args.repo)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    materials = make_materials()

    cab = Part("SM_CabInterior")
    build_frame(cab)
    build_seat_and_consoles(cab)
    glass = Part("SM_CabGlass")
    build_glass(glass)
    parts = [cab, glass]
    for side in ("Left", "Right"):
        joy = Part("SM_Joystick" + side, origin=JOYSTICK_PIVOTS[side])
        build_joystick(joy, side)
        lever = Part("SM_TravelLever" + side, origin=TRAVEL_PIVOTS[side])
        build_travel_lever(lever, side)
        parts += [joy, lever]

    objects = {}
    for part in parts:
        obj = part.to_object(materials)
        obj.location = part.origin
        objects[part.name] = obj

    art_dir = os.path.join(repo, "Art", "Cab")
    os.makedirs(art_dir, exist_ok=True)
    for name, obj in objects.items():
        export_fbx(obj, os.path.join(art_dir, name + ".fbx"))
        print("{:24s} {:7d} tris".format(name, count_tris(obj)))

    write_header(os.path.join(repo, "Source", "ExcaSimulator", "CabLayout.h"))

    if args.preview:
        image_dir = os.path.join(repo, "Docs", "images")
        os.makedirs(image_dir, exist_ok=True)
        render_previews(objects, image_dir)


if __name__ == "__main__":
    main()
