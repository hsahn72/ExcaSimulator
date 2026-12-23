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

EYE = (-42.0, 0.0, 122.0)
JOYSTICK_PIVOTS = {"Left": (-14.0, -35.0, 61.0), "Right": (-14.0, 35.0, 61.0)}
TRAVEL_PIVOTS = {"Left": (30.0, -11.0, 22.0), "Right": (30.0, 11.0, 22.0)}

# name: (base colour (linear), metallic, roughness, alpha)
MATERIALS = {
    "M_CabPaint": ((0.80, 0.45, 0.02), 0.0, 0.45, 1.0),
    "M_CabTrim":  ((0.035, 0.037, 0.04), 0.0, 0.70, 1.0),
    "M_Rubber":   ((0.012, 0.012, 0.012), 0.0, 0.90, 1.0),
    "M_SeatFabric": ((0.025, 0.027, 0.032), 0.0, 0.95, 1.0),
    "M_Metal":    ((0.55, 0.56, 0.58), 1.0, 0.35, 1.0),
    "M_Screen":   ((0.01, 0.03, 0.05), 0.0, 0.15, 1.0),
    "M_Button":   ((0.60, 0.06, 0.03), 0.0, 0.40, 1.0),
    "M_Glass":    ((0.55, 0.65, 0.65), 0.0, 0.05, 0.15),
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
    paint, trim = "M_CabPaint", "M_CabTrim"
    x0, x1 = -HALF_L + POST / 2, HALF_L - POST / 2
    y0, y1 = -HALF_W + POST / 2, HALF_W - POST / 2

    # Floor and mat.
    cab.box((0, 0, -2), (2 * HALF_L, 2 * HALF_W, 4), trim, bevel=0.5)
    mat = cab.box((8, 0, 0.6), (2 * HALF_L - 26, 2 * HALF_W - 14, 1.2), "M_Rubber", bevel=0.4)

    # Roof: outer shell with a lip, and the headliner inside.
    cab.box((0, 0, HEIGHT + 4), (2 * HALF_L + 8, 2 * HALF_W + 6, 7), paint, bevel=2.5, segments=3)
    cab.box((-HALF_L + 30, 0, HEIGHT + 8.5), (50, 2 * HALF_W - 20, 3), paint, bevel=1.2)
    cab.box((0, 0, HEIGHT - 1.5), (2 * HALF_L - 2 * POST, 2 * HALF_W - 2 * POST, 2), trim, bevel=0.6)

    # Pillars: corners, the left door's rear post, the right side's middle post.
    for x in (x0, x1):
        for y in (y0, y1):
            cab.box((x, y, HEIGHT / 2 + 1), (POST, POST, HEIGHT + 2), paint, bevel=1.5, segments=3)
    cab.box((-8, y0, HEIGHT / 2), (POST, POST - 1, HEIGHT), paint, bevel=1.5, segments=3)
    cab.box((-8, y1, HEIGHT / 2), (POST, POST - 1, HEIGHT), paint, bevel=1.5, segments=3)

    # Rails: sills, belt line, front split bar, rear sill, roof rails.
    for y in (y0, y1):
        cab.box((0, y, 3), (2 * HALF_L, 5, 6), paint, bevel=1.0)
        cab.box((0, y, BELT_Z), (2 * HALF_L - POST, 5, 5), paint, bevel=1.2)
        cab.box((0, y, HEIGHT - 3), (2 * HALF_L, 5, 6), paint, bevel=1.2)
    cab.box((x1, 0, FRONT_SPLIT_Z), (5, 2 * HALF_W - POST, 6), paint, bevel=1.2)
    cab.box((x1, 0, 3), (5, 2 * HALF_W, 6), paint, bevel=1.0)
    cab.box((x1, 0, HEIGHT - 3), (5, 2 * HALF_W, 6), paint, bevel=1.2)
    cab.box((x0, 0, REAR_SILL_Z), (5, 2 * HALF_W - POST, 6), paint, bevel=1.2)
    cab.box((x0, 0, HEIGHT - 3), (5, 2 * HALF_W, 6), paint, bevel=1.2)

    # Lower side panels (outer skin) with interior trim.
    for y, sign in ((y0, -1), (y1, 1)):
        cab.box((0, y + sign * 1.5, (6 + BELT_Z) / 2), (2 * HALF_L - POST, 2, BELT_Z - 6), paint, bevel=0.5)
        cab.box((0, y - sign * 2.5, (8 + BELT_Z - 4) / 2), (2 * HALF_L - 2 * POST, 1.5, BELT_Z - 12), trim, bevel=0.5)
    # Door seam and handle on the left door.
    cab.box((-8 + POST / 2 + 0.6, y0 - 2.6, BELT_Z / 2), (0.6, 0.5, BELT_Z - 10), trim, bevel=0.0)
    cab.cylinder((30, y0 + 4.5, 98), (52, y0 + 4.5, 98), 1.3, "M_Metal")
    cab.box((30, y0 + 2.5, 98), (3, 4, 3), "M_Metal", bevel=0.6)
    cab.box((52, y0 + 2.5, 98), (3, 4, 3), "M_Metal", bevel=0.6)
    # Grab handle on the left front pillar.
    cab.cylinder((x1 - 5, y0 + 5, 95), (x1 - 5, y0 + 5, 140), 1.4, "M_Rubber")

    # Rear wall below the rear window, with trim and a speaker grille.
    cab.box((x0 - 1.5, 0, REAR_SILL_Z / 2), (2, 2 * HALF_W - POST, REAR_SILL_Z), paint, bevel=0.5)
    cab.box((x0 + 2.5, 0, REAR_SILL_Z / 2 + 2), (1.5, 2 * HALF_W - 2 * POST, REAR_SILL_Z - 10), trim, bevel=0.5)
    for y in (-26.0, 26.0):
        cab.cylinder((x0 + 3, y, 92), (x0 + 4.5, y, 92), 6.0, "M_Rubber", segments=28)

    # Dash ledge under the front glass split.
    cab.box((x1 - 8, 0, FRONT_SPLIT_Z - 4), (12, 2 * HALF_W - 2 * POST, 3), trim, bevel=1.0)

    # Wiper on the upper windshield.
    cab.cylinder((x1 + 3.5, 20, 84), (x1 + 3.5, -4, 140), 0.6, "M_Metal", segments=8)
    cab.box((x1 + 3.5, 21, 83), (3, 4, 4), "M_Rubber", bevel=0.8)
    return mat


def build_seat_and_consoles(cab):
    trim, fabric = "M_CabTrim", "M_SeatFabric"

    # Suspension base with bellows.
    cab.box((-40, 0, 9), (46, 50, 14), "M_Rubber", bevel=2.0, segments=3)
    cab.box((-40, 0, 25), (42, 46, 18), trim, bevel=1.5, segments=2)

    # Cushion, backrest, headrest (tilted back 12 degrees).
    cab.cushion((-37, 0, 41), (52, 50, 12), fabric)
    cab.cushion((-35, 0, 46), (40, 40, 4), fabric)      # raised centre panel
    back_rot = ue_rotation(pitch=-12.0)
    cab.cushion((-61, 0, 78), (13, 50, 60), fabric, rot=back_rot)
    cab.cushion((-56.5, 0, 80), (5, 38, 46), fabric, rot=back_rot)   # lumbar panel
    cab.cushion((-68, 0, 120), (11, 30, 18), fabric, rot=back_rot)
    cab.cylinder((-66, -9, 104), (-68, -9, 114), 0.9, "M_Metal", segments=10)
    cab.cylinder((-66, 9, 104), (-68, 9, 114), 0.9, "M_Metal", segments=10)
    # Lap belt buckles.
    for y in (-24.0, 24.0):
        cab.box((-52, y, 47), (8, 3, 3), "M_Rubber", bevel=0.8)

    # Side consoles with armrests; the joystick boots sit at the front.
    for side, sy in (("Left", -1), ("Right", 1)):
        y = 36.0 * sy
        cab.box((-38, y, 27), (58, 18, 54), trim, bevel=2.0, segments=3)
        # Front of the console rises toward the joystick.
        cab.box((-17, y, 56), (18, 18, 10), trim, bevel=2.5, segments=3, rot=ue_rotation(pitch=8.0))
        cab.cushion((-50, y, 59), (34, 14, 7), fabric)
        px, py, pz = JOYSTICK_PIVOTS[side]
        cab.cylinder((px, py, pz - 3), (px, py, pz + 3), 6.5, "M_Rubber", radius_b=3.2, segments=24)
        # Switch row on the console behind the joystick.
        for i in range(3):
            cab.box((-28 - 4.5 * i, y + 5 * sy, 59.5), (3, 3, 2), "M_Button" if i == 0 else "M_Rubber", bevel=0.6)

    # Travel lever housing and pedal brackets.
    cab.box((30, 0, 10), (16, 40, 20), trim, bevel=2.0, segments=3)
    cab.box((30, 0, 21), (12, 34, 2), "M_Rubber", bevel=0.8)

    # Monitor on the right front pillar, turned toward the operator.
    mon_rot = ue_rotation(yaw=-18.0, pitch=-8.0)
    mon_center = (60, 34, 108)
    cab.box(mon_center, (5, 24, 16), trim, bevel=1.5, segments=3, rot=mon_rot)
    screen_center = Vector(mon_center) + ue_rotation_ue(yaw=-18.0, pitch=-8.0) @ Vector((-2.6, 0.0, 0.0))
    cab.box(screen_center, (0.6, 20, 12), "M_Screen", bevel=0.3, segments=1, rot=mon_rot)
    cab.cylinder((64, 38, 100), (HALF_L - POST / 2, HALF_W - POST / 2, 96), 1.6, "M_Metal", segments=12)

    # Key panel on the right console front face.
    cab.box((-8, 40, 40), (2, 10, 14), trim, bevel=0.6)
    cab.cylinder((-9.5, 40, 44), (-11, 40, 44), 1.3, "M_Metal", segments=12)


def build_glass(glass):
    g = "M_Glass"
    t = 0.6
    x0, x1 = -HALF_L + POST / 2, HALF_L - POST / 2
    y0, y1 = -HALF_W + POST / 2, HALF_W - POST / 2
    top = HEIGHT - 6
    for y in (y0, y1):
        glass.box(((x0 + (-8)) / 2, y, (BELT_Z + top) / 2), (-8 - x0 - POST, t, top - BELT_Z - 2), g, bevel=0)
        glass.box(((-8 + x1) / 2, y, (BELT_Z + top) / 2), (x1 - (-8) - POST, t, top - BELT_Z - 2), g, bevel=0)
    glass.box((x1, 0, (FRONT_SPLIT_Z + top) / 2), (t, 2 * HALF_W - 2 * POST, top - FRONT_SPLIT_Z - 4), g, bevel=0)
    glass.box((x1, 0, (6 + FRONT_SPLIT_Z) / 2), (t, 2 * HALF_W - 2 * POST, FRONT_SPLIT_Z - 12), g, bevel=0)
    glass.box((x0, 0, (REAR_SILL_Z + top) / 2), (t, 2 * HALF_W - 2 * POST, top - REAR_SILL_Z - 4), g, bevel=0)
    glass.box((-HALF_L + 30, 0, HEIGHT + 7.8), (40, 2 * HALF_W - 30, t), g, bevel=0)


def build_joystick(part, side):
    """Joystick shaft and grip. Geometry is relative to the pivot."""
    sy = -1.0 if side == "Left" else 1.0
    part.cylinder((0, 0, 0), (0, 0, 9), 1.1, "M_Metal", segments=14)
    part.cylinder((0, 0, 2), (0, 0, 4), 3.0, "M_Rubber", radius_b=1.4, segments=20)
    grip_rot = ue_rotation(pitch=-8.0, roll=6.0 * -sy)
    part.ellipsoid((0.8, 0, 16.5), (4.2, 3.6, 8.5), "M_CabTrim", rot=grip_rot)
    part.ellipsoid((1.6, 0, 14.0), (3.8, 3.4, 5.5), "M_Rubber", rot=grip_rot)   # palm wrap
    # Thumb buttons on top, one on the inner face, trigger in front.
    part.cylinder((1.2, -1.2, 24.2), (1.4, -1.2, 25.6), 0.9, "M_Button", segments=12)
    part.cylinder((1.2, 1.2, 24.2), (1.4, 1.2, 25.6), 0.9, "M_Rubber", segments=12)
    part.cylinder((0.8, -3.6 * sy, 19.5), (0.8, -4.6 * sy, 19.5), 0.8, "M_Rubber", segments=12)
    part.box((4.4, 0, 18.0), (1.6, 2.2, 3.2), "M_Rubber", bevel=0.6, rot=ue_rotation(pitch=-8.0))


def build_travel_lever(part, side):
    """Travel lever with its pedal. Geometry is relative to the pivot."""
    part.box((0, 0, 0), (5, 5, 5), "M_Metal", bevel=1.0)
    top = (-7.0, 0.0, 52.0)
    part.cylinder((0, 0, 0), top, 1.2, "M_Metal", segments=14)
    part.cylinder((top[0] + 0.5, top[1], top[2] - 4), (top[0] - 0.6, top[1], top[2] + 9), 1.9, "M_Rubber", segments=18)
    part.ellipsoid((top[0] - 0.7, top[1], top[2] + 9.5), (2.0, 2.0, 1.2), "M_Rubber", segments=16)
    # Pedal linked to the lever.
    part.cylinder((0, 0, 0), (13, 0, -12), 1.0, "M_Metal", segments=10)
    part.box((16, 0, -13), (16, 11, 2.2), "M_Rubber", bevel=0.8, rot=ue_rotation(pitch=18.0))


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
    ground.location = (0, 0, -1.2)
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

    shoot("cab_operator_view.png", EYE, (80, 0, 95), 14)
    shoot("cab_controls.png", (-30, -20, 125), (0, 8, 55), 16)
    shoot("cab_joystick.png", (10, 5, 95), (-14, 35, 70), 28)
    glass = objects.get("SM_CabGlass")
    if glass:
        glass.hide_render = True
    shoot("cab_outside.png", (260, -230, 210), (0, 0, 90), 30)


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
