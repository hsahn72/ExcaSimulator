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

CAB_ORIGIN_IN_SWING = (55.0, -77.0, 20.0)  # cab floor centre, in the pawn's SwingPivot frame

HALF_L = 80.0     # cab half length (X)
HALF_W = 48.0     # cab half width (Y)
HEIGHT = 185.0    # floor to roof underside
POST = 7.0        # pillar section
BELT_Z = 70.0     # top of the side panels
FRONT_SPLIT_Z = 76.0
REAR_SILL_Z = 105.0
DOOR_REAR = -36.0      # rear edge of the left door
REAR_PILLAR_W = 22.0   # the wide, rounded rear pillars

EYE = (-40.0, 0.0, 122.0)
JOYSTICK_PIVOTS = {"Left": (-12.0, -34.0, 63.0), "Right": (-12.0, 34.0, 63.0)}
TRAVEL_PIVOTS = {"Left": (48.0, -8.0, 4.0), "Right": (48.0, 8.0, 4.0)}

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

def build_frame(cab):
    frame, panel, trim = "M_CabFrame", "M_InteriorPanel", "M_CabTrim"
    x0, x1 = -HALF_L + POST / 2, HALF_L - POST / 2
    y0, y1 = -HALF_W + POST / 2, HALF_W - POST / 2
    door_rear = DOOR_REAR
    door_bar_z = 88.0   # bar between the door's lower and upper glass

    # Floor with a ribbed rubber mat.
    cab.box((0, 0, -2), (2 * HALF_L, 2 * HALF_W, 4), trim, bevel=0.5)
    cab.box((10, 0, 0.5), (2 * HALF_L - 30, 2 * HALF_W - 16, 1.0), "M_FloorMat", bevel=0.4)
    for i in range(9):
        y = -32 + 8 * i
        cab.box((24, y, 1.3), (64, 3.2, 0.8), "M_FloorMat", bevel=0.35, segments=1)
    for i in range(6):
        cab.box((62 + (i % 2) * 4, -28 + 11 * i, 1.4), (3, 3, 0.8), "M_FloorMat", bevel=0.6, segments=1)

    # Roof: rounded black shell, rain shield at the front, tinted skylight.
    cab.box((-1, 0, HEIGHT + 4), (2 * HALF_L + 6, 2 * HALF_W + 6, 8), frame, bevel=4.0, segments=4)
    cab.box((HALF_L + 2, 0, HEIGHT + 1), (8, 2 * HALF_W, 4), frame, bevel=1.8, segments=3)
    cab.box((15, 0, HEIGHT - 1.5), (2 * HALF_L - 2 * POST, 2 * HALF_W - 2 * POST, 2), panel, bevel=0.8)
    cab.box((-HALF_L + 18, 0, HEIGHT - 3), (32, 2 * HALF_W - 2 * POST, 4), panel, bevel=1.5)  # rear headliner box

    # Pillars. The rear ones are wide and rounded, the front ones slim.
    for y in (y0, y1):
        cab.box((x1, y, HEIGHT / 2 + 1), (POST, POST, HEIGHT + 2), frame, bevel=2.0, segments=3)
        cab.box((-HALF_L + REAR_PILLAR_W / 2, y, HEIGHT / 2 + 1), (REAR_PILLAR_W, POST, HEIGHT + 2), frame, bevel=4.0, segments=4)
    cab.box((door_rear, y0, HEIGHT / 2 + 1), (5, POST, HEIGHT + 2), frame, bevel=1.5, segments=3)
    cab.box((door_rear, y1, (BELT_Z + HEIGHT) / 2), (5, POST, HEIGHT - BELT_Z), frame, bevel=1.5, segments=3)

    # Sills, roof rails, door glass bar, front glass split, rear sill.
    for y in (y0, y1):
        cab.box((0, y, 3), (2 * HALF_L, POST, 6), frame, bevel=1.2)
        cab.box((0, y, HEIGHT - 3), (2 * HALF_L, POST, 6), frame, bevel=1.5)
    cab.box(((door_rear + x1) / 2, y0, door_bar_z), (x1 - door_rear - POST, 4, 4), frame, bevel=1.2)
    q0 = -HALF_L + REAR_PILLAR_W
    for y in (y0, y1):
        cab.box(((q0 + door_rear) / 2, y, BELT_Z), (door_rear - q0, 4, 4), frame, bevel=1.2)
    cab.box((x1, 0, FRONT_SPLIT_Z), (4, 2 * HALF_W - POST, 4), frame, bevel=1.2)
    cab.box((x1, 0, 3), (5, 2 * HALF_W, 6), frame, bevel=1.0)
    cab.box((x1, 0, HEIGHT - 3), (5, 2 * HALF_W, 6), frame, bevel=1.5)
    cab.box((x0, 0, REAR_SILL_Z), (5, 2 * HALF_W - POST, 5), frame, bevel=1.2)

    # Lower panels behind the door (left) and behind the tall glass (right):
    # black outside, light grey inside.
    for y, sign in ((y0, 1), (y1, -1)):
        cab.box(((q0 + door_rear) / 2, y - sign * 1.0, BELT_Z / 2 + 2), (door_rear - q0, 2, BELT_Z - 4), frame, bevel=0.6)
        cab.box(((q0 + door_rear) / 2, y + sign * 1.8, BELT_Z / 2 + 2), (door_rear - q0 - 2, 1.5, BELT_Z - 8), panel, bevel=0.6)
    # Interior side trim along the pillars.
    for y, sign in ((y0, 1), (y1, -1)):
        cab.box((-HALF_L + REAR_PILLAR_W / 2 + 1, y + sign * 4.5, HEIGHT / 2), (REAR_PILLAR_W - 4, 2, HEIGHT - 10), panel, bevel=0.8)
        cab.box((x1 - 1, y + sign * 4.0, HEIGHT / 2 + 20), (3, 2, HEIGHT - 50), panel, bevel=0.6)

    # Door handles: vertical grab bar inside the left door frame, exterior latch.
    cab.cylinder((door_rear + 5, y0 + 5, 70), (door_rear + 5, y0 + 5, 150), 1.2, "M_Rubber")
    cab.box((door_rear + 5, y0 + 4, 70), (3, 3, 3), trim, bevel=0.6)
    cab.box((door_rear + 5, y0 + 4, 150), (3, 3, 3), trim, bevel=0.6)
    cab.box((60, y0 - 2.5, 22), (8, 1.5, 4), trim, bevel=0.6)

    build_rear_wall(cab)

    # Wiper on the upper windshield.
    cab.cylinder((x1 + 3.5, 30, 82), (x1 + 3.5, 4, 150), 0.6, "M_Metal", segments=8)
    cab.box((x1 + 3.5, 31, 81), (3, 4, 4), "M_Rubber", bevel=0.8)


def build_rear_wall(cab):
    """Light grey rear panel: window above, vents and speakers either side,
    a carpeted storage bay with a net in the middle."""
    panel, x0 = "M_InteriorPanel", -HALF_L + POST / 2
    inner = 2 * HALF_W - 2 * POST
    bay_w, bay_z0, bay_z1 = 46.0, 12.0, 92.0
    side_w = (inner - bay_w) / 2
    wall_x = x0 + 6

    # Outer skin and the panel frame around the bay.
    cab.box((x0 - 1.5, 0, REAR_SILL_Z / 2), (2, inner, REAR_SILL_Z), "M_CabFrame", bevel=0.5)
    for sy in (-1, 1):
        cab.box((wall_x, sy * (bay_w / 2 + side_w / 2), (2 + REAR_SILL_Z) / 2), (4, side_w, REAR_SILL_Z - 2), panel, bevel=1.2)
    cab.box((wall_x, 0, (bay_z1 + REAR_SILL_Z) / 2), (4, bay_w, REAR_SILL_Z - bay_z1), panel, bevel=1.2)
    cab.box((wall_x, 0, bay_z0 / 2 + 1), (4, bay_w, bay_z0), panel, bevel=1.2)
    # Recessed bay.
    cab.box((x0, 0, (bay_z0 + bay_z1) / 2), (1.5, bay_w, bay_z1 - bay_z0), "M_Carpet", bevel=0.5)
    for sy in (-1, 1):
        cab.box((x0 + 3, sy * bay_w / 2, (bay_z0 + bay_z1) / 2), (6, 1.5, bay_z1 - bay_z0), "M_Carpet", bevel=0.3)
    cab.box((x0 + 3, 0, bay_z0 + 0.5), (6, bay_w, 1.5), "M_CabTrim", bevel=0.3)
    cab.box((x0 + 3, 0, bay_z1 - 0.5), (6, bay_w, 1.5), "M_Carpet", bevel=0.3)
    # Net across the lower part of the bay.
    for i in range(6):
        cab.box((wall_x + 2.5, 0, bay_z0 + 4 + 4.5 * i), (0.4, bay_w - 4, 0.4), "M_Rubber", bevel=0.0)
    for i in range(11):
        cab.box((wall_x + 2.5, -bay_w / 2 + 3 + 4 * i, bay_z0 + 15), (0.4, 0.4, 24), "M_Rubber", bevel=0.0)

    for sy in (-1, 1):
        y = sy * (bay_w / 2 + side_w / 2)
        # Round vent at the top corner, slot vent, perforated speaker, cover.
        cab.cylinder((wall_x + 2, y, REAR_SILL_Z - 8), (wall_x + 4, y, REAR_SILL_Z - 8), 5.0, "M_CabTrim", segments=28)
        cab.cylinder((wall_x + 4, y, REAR_SILL_Z - 8), (wall_x + 4.6, y, REAR_SILL_Z - 8), 3.5, "M_Rubber", segments=20)
        cab.box((wall_x + 2.4, y, REAR_SILL_Z - 20), (1.2, side_w - 8, 4), "M_CabTrim", bevel=0.5)
        for row in range(5):
            for col in range(5):
                cab.box((wall_x + 2.1, y - 6 + 3 * col, REAR_SILL_Z - 30 - 3 * row), (0.4, 1.2, 1.2), "M_Rubber", bevel=0.0)
        cab.box((wall_x + 2.3, y, 32), (0.8, side_w - 6, 34), panel, bevel=0.6)
        cab.box((wall_x + 2.8, y, 48), (0.8, 4, 1.5), "M_CabTrim", bevel=0.3)


def build_seat_and_consoles(cab):
    trim, fabric, bolster = "M_CabTrim", "M_SeatFabric", "M_SeatBolster"

    # Suspension: a stack of bellows rings on a base, yellow handles in front.
    cab.box((-40, 0, 3), (40, 44, 4), trim, bevel=1.0)
    for i in range(5):
        cab.box((-40, 0, 7 + 4 * i), (36 - i % 2 * 3, 40 - i % 2 * 3, 3.6), "M_Rubber", bevel=1.6, segments=3)
    cab.box((-40, 0, 29), (44, 46, 4), trim, bevel=1.0)
    cab.box((-16, 0, 31), (6, 30, 3), "M_Accent", bevel=1.2, segments=3)
    for y in (-8.0, 8.0):
        cab.box((-17, y, 35), (3, 6, 4), "M_Accent", bevel=1.0)
    cab.cylinder((-30, -24, 28), (-30, -27, 28), 3.0, "M_Accent", segments=10)

    # Cushion with bolsters, tall backrest with side bolsters, headrest.
    cab.cushion((-38, 0, 39), (50, 52, 11), fabric)
    for y in (-21.0, 21.0):
        cab.cushion((-38, y, 43), (46, 10, 7), bolster)
    back_rot = ue_rotation(pitch=-10.0)
    cab.cushion((-62, 0, 78), (12, 52, 64), fabric, rot=back_rot)
    for y in (-21.5, 21.5):
        cab.cushion((-59.5, y, 80), (10, 10, 58), bolster, rot=back_rot)
    cab.cushion((-67, 0, 122), (11, 30, 17), fabric, rot=back_rot)
    for y in (-9.0, 9.0):
        cab.cylinder((-65, y, 109), (-67, y, 115), 0.9, "M_Metal", segments=10)
    for y in (-24.0, 24.0):
        cab.box((-52, y, 45), (8, 3, 3), "M_Rubber", bevel=0.8)

    # Consoles beside the seat. Each has a raised front for the joystick and
    # a ribbed bellows boot; the right one carries the button bank and dial.
    for side, sy in (("Left", -1), ("Right", 1)):
        y = 34.0 * sy
        px, py, pz = JOYSTICK_PIVOTS[side]
        cab.box((-38, y, 36), (54, 15, 36), trim, bevel=2.5, segments=3)
        cab.box((px, y, pz - 9), (16, 15, 18), trim, bevel=2.5, segments=3)
        cab.cushion((-50, y, 57), (32, 13, 7), "M_SeatBolster")
        for i in range(4):
            r = 5.2 - 0.6 * i
            cab.cylinder((px, py, pz - 1 + 2.2 * i), (px, py, pz + 1 + 2.2 * i), r, "M_Rubber", segments=24)
        if sy > 0:
            for i in range(10):
                cab.box((-24 - 3.4 * (i % 5), y + 3.5 * (1 if i < 5 else -1), 54.6),
                        (2.6, 2.6, 1.6), "M_Button" if i == 0 else "M_Rubber", bevel=0.5)
            cab.cylinder((-36, y, 54), (-36, y, 57), 3.2, "M_CabTrim", segments=24)
            cab.cylinder((-36, y, 57), (-36, y, 58), 2.4, "M_Metal", segments=24)

    # Monitor: portrait touch screen on an arm at the right front.
    mon_rot = ue_rotation(yaw=-25.0, pitch=-10.0)
    mon_center = (56, 33, 104)
    cab.box(mon_center, (3, 17, 26), trim, bevel=1.5, segments=3, rot=mon_rot)
    screen_center = Vector(mon_center) + ue_rotation_ue(yaw=-25.0, pitch=-10.0) @ Vector((-1.6, 0.0, 0.0))
    cab.box(screen_center, (0.5, 14, 22), "M_Screen", bevel=0.3, segments=1, rot=mon_rot)
    cab.cylinder((58, 34, 90), (58, 34, 72), 1.8, "M_Metal", segments=12)
    cab.box((60, 36, 66), (14, 14, 12), trim, bevel=2.0, segments=3)


def build_glass(glass):
    g, t = "M_Glass", 0.6
    x0, x1 = -HALF_L + POST / 2, HALF_L - POST / 2
    y0, y1 = -HALF_W + POST / 2, HALF_W - POST / 2
    door_rear, door_bar_z, top = DOOR_REAR, 88.0, HEIGHT - 6
    q0 = -HALF_L + REAR_PILLAR_W
    # Left door: lower and upper glass. Left quarter window behind the door.
    glass.box(((door_rear + x1) / 2, y0, (6 + door_bar_z) / 2), (x1 - door_rear - POST, t, door_bar_z - 10), g, bevel=0)
    glass.box(((door_rear + x1) / 2, y0, (door_bar_z + top) / 2), (x1 - door_rear - POST, t, top - door_bar_z - 2), g, bevel=0)
    glass.box(((q0 + door_rear) / 2, y0, (BELT_Z + top) / 2), (door_rear - q0 - 4, t, top - BELT_Z - 2), g, bevel=0)
    # Right side: one tall pane reaching almost to the floor, rear quarter above the belt.
    glass.box(((door_rear + x1) / 2, y1, (6 + top) / 2), (x1 - door_rear - POST, t, top - 8), g, bevel=0)
    glass.box(((q0 + door_rear) / 2, y1, (BELT_Z + top) / 2), (door_rear - q0 - 4, t, top - BELT_Z - 2), g, bevel=0)
    # Front 70/30 split, rear window, skylight.
    glass.box((x1, 0, (FRONT_SPLIT_Z + top) / 2), (t, 2 * HALF_W - 2 * POST, top - FRONT_SPLIT_Z - 4), g, bevel=0)
    glass.box((x1, 0, (6 + FRONT_SPLIT_Z) / 2), (t, 2 * HALF_W - 2 * POST, FRONT_SPLIT_Z - 12), g, bevel=0)
    glass.box((x0, 0, (REAR_SILL_Z + top) / 2), (t, 2 * HALF_W - 2 * POST - 6, top - REAR_SILL_Z - 6), g, bevel=0)
    glass.box((25, 0, HEIGHT + 8.2), (60, 2 * HALF_W - 26, t), g, bevel=0)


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
    shoot("cab_rear_view.png", (72, 0, 112), (-60, 0, 62), 17)
    shoot("cab_controls.png", (-30, -20, 125), (0, 8, 55), 16)
    shoot("cab_joystick.png", (12, 8, 92), (-12, 34, 72), 28)
    if glass:
        glass.hide_render = False
    deck = bpy.data.objects.new("Deck", bpy.data.meshes.new("Deck"))
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((3.2, 2.6, 0.2, 1.0)))
    bm.to_mesh(deck.data)
    bm.free()
    deck_mat = bpy.data.materials.new("Deck")
    deck_mat.use_nodes = True
    deck_mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.8, 0.5, 0.02, 1)
    deck.data.materials.append(deck_mat)
    deck.location = (-0.6, -0.77, -0.11)
    scene.collection.objects.link(deck)
    shoot("cab_outside.png", (30, -430, 110), (0, 0, 95), 32)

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
