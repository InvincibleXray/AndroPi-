"""Shared Blender 5.2/5.3 helpers for the :remote clay asset set.

All geometry builders use Blender's Data API and ``bmesh`` directly
(no ``bpy.ops`` mesh operators). All shader node lookups use ``node.type``
and Blender 4.0+/5.x Principled BSDF socket names. No deprecated 4.x/3.x
APIs such as ``material.use_nodes``, ``world.use_nodes``, ``scene.node_tree``,
or ``BLENDER_EEVEE_NEXT`` are used.
"""

from __future__ import annotations

import math
import shutil
import subprocess
from pathlib import Path
from typing import Iterable, Sequence

import bmesh
import bpy
from mathutils import Matrix, Vector

# Shared studio palette (sRGB hex, derived from design/site/ + TASK3_LOOK.md).
PALETTE_HEX: dict[str, str] = {
    "cream": "#F8EEE6",
    "cream_soft": "#EAD7CD",
    "red": "#E02B2C",
    "red_dark": "#A5191C",
    "obsidian": "#1C1513",
    "eye_gloss": "#100C0B",
    "white_catchlight": "#FFFFFF",
    "blush": "#F29A91",
    "screen_dark": "#1F2A44",
    "peach_accent": "#E8A88D",
}

# Shared studio camera & 3-point soft light constants (documented in README.md).
STUDIO_CAM_DIST = 5.2
STUDIO_CAM_LENS_MM = 85.0
STUDIO_CAM_AZIMUTH_DEG = 13.0   # +X, -Y (front-right 3/4 view looking toward origin)
STUDIO_CAM_ELEVATION_DEG = 15.0

STUDIO_LIGHTS = (
    # (name, offset_xyz, area_size, energy_watts, color_hex)
    ("Key_Area", (-3.2, -3.4, 3.6), 3.4, 290.0, "#FFF5EC"),
    ("Fill_Area", (3.8, -3.0, 1.0), 4.6, 85.0, "#EDF3FF"),
    ("Rim_Area", (1.6, 3.6, 3.4), 2.6, 180.0, "#FFFBF7"),
)

STUDIO_WORLD_HEX = "#F6EDE6"
STUDIO_WORLD_STRENGTH = 0.20


def _srgb_channel_to_linear(channel: float) -> float:
    """Convert a single sRGB channel in [0, 1] to linear light."""
    if channel <= 0.04045:
        return channel / 12.92
    return ((channel + 0.055) / 1.055) ** 2.4


def srgb_to_linear(hex_color: str, alpha: float = 1.0) -> tuple[float, float, float, float]:
    """Convert an sRGB hex string (e.g. ``'#F8EEE6'``) to linear RGBA."""
    clean = hex_color.strip().lstrip("#")
    if len(clean) != 6:
        raise ValueError(f"Expected 6-digit hex color, got {hex_color!r}")
    r = _srgb_channel_to_linear(int(clean[0:2], 16) / 255.0)
    g = _srgb_channel_to_linear(int(clean[2:4], 16) / 255.0)
    b = _srgb_channel_to_linear(int(clean[4:6], 16) / 255.0)
    return (r, g, b, alpha)


def reset_scene() -> bpy.types.Scene:
    """Clear existing scene objects and orphan datablocks for a fresh headless build."""
    scene = bpy.context.scene
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for col in list(bpy.data.collections):
        bpy.data.collections.remove(col, do_unlink=True)
    for mesh in list(bpy.data.meshes):
        bpy.data.meshes.remove(mesh, do_unlink=True)
    for mat in list(bpy.data.materials):
        bpy.data.materials.remove(mat, do_unlink=True)
    for light in list(bpy.data.lights):
        bpy.data.lights.remove(light, do_unlink=True)
    for cam in list(bpy.data.cameras):
        bpy.data.cameras.remove(cam, do_unlink=True)
    for world in list(bpy.data.worlds):
        bpy.data.worlds.remove(world, do_unlink=True)
    scene.camera = None
    return scene


def _build_clay_material(
    name: str,
    hex_color: str,
    roughness: float,
    *,
    roughness_var: float = 0.04,
    noise_scale: float = 14.0,
    subsurface_weight: float = 0.0,
    subsurface_scale: float = 0.025,
    coat_weight: float = 0.0,
    coat_roughness: float = 0.14,
    specular_ior_level: float = 0.5,
    emission_strength: float = 0.0,
    emission_hex: str | None = None,
) -> bpy.types.Material:
    """Create a Principled BSDF clay material using Blender 5.x node APIs."""
    mat = bpy.data.materials.new(name=name)
    # New Blender 5.x materials already include a node tree with Principled + Output.
    nt = mat.node_tree
    bsdf = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    output = next((n for n in nt.nodes if n.type == "OUTPUT_MATERIAL"), None)
    if bsdf is None:
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    if output is None:
        output = nt.nodes.new("ShaderNodeOutputMaterial")
    if not output.inputs["Surface"].is_linked:
        nt.links.new(bsdf.outputs["BSDF"], output.inputs["Surface"])

    base_rgba = srgb_to_linear(hex_color)
    bsdf.inputs["Base Color"].default_value = base_rgba
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["IOR"].default_value = 1.5
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = specular_ior_level
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = subsurface_weight
    if "Subsurface Scale" in bsdf.inputs and subsurface_weight > 0.0:
        bsdf.inputs["Subsurface Scale"].default_value = subsurface_scale
    if "Subsurface Radius" in bsdf.inputs and subsurface_weight > 0.0:
        bsdf.inputs["Subsurface Radius"].default_value = (1.0, 0.48, 0.32)
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat_weight
    if "Coat Roughness" in bsdf.inputs and coat_weight > 0.0:
        bsdf.inputs["Coat Roughness"].default_value = coat_roughness
    if "Emission Color" in bsdf.inputs and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = srgb_to_linear(emission_hex or hex_color)
    if "Emission Strength" in bsdf.inputs:
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    # Subtle object-space procedural roughness variation so surfaces read as soft clay.
    if roughness_var > 0.0:
        tex_coord = nt.nodes.new("ShaderNodeTexCoord")
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = noise_scale
        noise.inputs["Detail"].default_value = 3.0
        noise.inputs["Roughness"].default_value = 0.55

        map_range = nt.nodes.new("ShaderNodeMapRange")
        map_range.clamp = True
        map_range.inputs["From Min"].default_value = 0.25
        map_range.inputs["From Max"].default_value = 0.75
        map_range.inputs["To Min"].default_value = max(0.02, roughness - roughness_var)
        map_range.inputs["To Max"].default_value = min(0.98, roughness + roughness_var)

        nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])
        nt.links.new(noise.outputs["Fac"], map_range.inputs["Value"])
        nt.links.new(map_range.outputs["Result"], bsdf.inputs["Roughness"])
    else:
        bsdf.inputs["Roughness"].default_value = roughness

    return mat


def make_clay_materials() -> dict[str, bpy.types.Material]:
    """Build the shared clay material library for all rover poses and icons."""
    return {
        "cream": _build_clay_material(
            "M_Clay_Cream",
            PALETTE_HEX["cream"],
            roughness=0.68,
            roughness_var=0.045,
            noise_scale=12.0,
            subsurface_weight=0.08,
            subsurface_scale=0.03,
        ),
        "cream_soft": _build_clay_material(
            "M_Clay_CreamSoft",
            PALETTE_HEX["cream_soft"],
            roughness=0.72,
            roughness_var=0.04,
            noise_scale=13.0,
            subsurface_weight=0.06,
            subsurface_scale=0.025,
        ),
        "red": _build_clay_material(
            "M_Clay_Red",
            PALETTE_HEX["red"],
            roughness=0.56,
            roughness_var=0.045,
            noise_scale=14.0,
            subsurface_weight=0.06,
            subsurface_scale=0.025,
        ),
        "red_dark": _build_clay_material(
            "M_Clay_RedDark",
            PALETTE_HEX["red_dark"],
            roughness=0.58,
            roughness_var=0.04,
            noise_scale=15.0,
            subsurface_weight=0.04,
            subsurface_scale=0.02,
        ),
        "red_beacon": _build_clay_material(
            "M_Clay_RedBeacon",
            PALETTE_HEX["red"],
            roughness=0.38,
            roughness_var=0.02,
            subsurface_weight=0.08,
            coat_weight=0.25,
            coat_roughness=0.12,
            emission_strength=2.2,
            emission_hex="#FF4748",
        ),
        "obsidian": _build_clay_material(
            "M_Clay_Obsidian",
            PALETTE_HEX["obsidian"],
            roughness=0.36,
            roughness_var=0.035,
            noise_scale=16.0,
            coat_weight=0.15,
            coat_roughness=0.18,
        ),
        "eye_gloss": _build_clay_material(
            "M_Clay_EyeGloss",
            PALETTE_HEX["eye_gloss"],
            roughness=0.06,
            roughness_var=0.0,
            coat_weight=0.60,
            coat_roughness=0.04,
            specular_ior_level=0.55,
        ),
        "white_catchlight": _build_clay_material(
            "M_Clay_Catchlight",
            PALETTE_HEX["white_catchlight"],
            roughness=0.15,
            roughness_var=0.0,
            emission_strength=0.35,
            emission_hex="#FFFFFF",
        ),
        "blush": _build_clay_material(
            "M_Clay_Blush",
            PALETTE_HEX["blush"],
            roughness=0.76,
            roughness_var=0.03,
            noise_scale=16.0,
            subsurface_weight=0.08,
            subsurface_scale=0.025,
        ),
        "screen_dark": _build_clay_material(
            "M_Clay_ScreenDark",
            PALETTE_HEX["screen_dark"],
            roughness=0.18,
            roughness_var=0.015,
            noise_scale=18.0,
            coat_weight=0.35,
            coat_roughness=0.10,
        ),
        "peach_accent": _build_clay_material(
            "M_Clay_PeachAccent",
            PALETTE_HEX["peach_accent"],
            roughness=0.70,
            roughness_var=0.04,
            noise_scale=14.0,
            subsurface_weight=0.07,
            subsurface_scale=0.025,
        ),
    }


def ensure_collection(name: str, parent: bpy.types.Collection | None = None) -> bpy.types.Collection:
    """Get or create a collection linked under ``parent`` (or the scene root)."""
    col = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    target_parent = parent or bpy.context.scene.collection
    if col.name not in target_parent.children:
        target_parent.children.link(col)
    return col


def make_empty(
    name: str,
    col: bpy.types.Collection,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create an Empty object used as a clean transform pivot."""
    empty = bpy.data.objects.new(name, None)
    empty.location = Vector(location)
    empty.rotation_euler = rotation
    col.objects.link(empty)
    if parent is not None:
        empty.parent = parent
    return empty


def smooth_mesh(mesh: bpy.types.Mesh) -> None:
    """Mark every polygon smooth via ``foreach_set``."""
    count = len(mesh.polygons)
    if count:
        mesh.polygons.foreach_set("use_smooth", [True] * count)


def make_mesh_object(
    name: str,
    bm: bmesh.types.BMesh,
    mat: bpy.types.Material | None,
    col: bpy.types.Collection,
    *,
    smooth: bool = True,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    scale: Sequence[float] = (1.0, 1.0, 1.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Finalize a ``BMesh`` into a Blender mesh object linked to ``col``."""
    if bm.faces:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    if smooth:
        smooth_mesh(mesh)
    mesh.update()
    ob = bpy.data.objects.new(name, mesh)
    if mat is not None:
        ob.data.materials.append(mat)
    ob.location = Vector(location)
    ob.rotation_euler = rotation
    ob.scale = Vector(scale)
    col.objects.link(ob)
    if parent is not None:
        ob.parent = parent
    return ob


def _axis_matrix(axis: str) -> Matrix:
    """Return a rotation matrix mapping local +Z onto ``axis`` ('X', 'Y', or 'Z')."""
    if axis == "Z":
        return Matrix.Identity(4)
    if axis == "X":
        return Matrix.Rotation(math.pi * 0.5, 4, "Y")
    if axis == "Y":
        return Matrix.Rotation(-math.pi * 0.5, 4, "X")
    raise ValueError(f"Unsupported axis {axis!r}; expected 'X', 'Y', or 'Z'")


def rounded_box(
    name: str,
    size: Sequence[float],
    radius: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    segments: int = 5,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a beveled rounded box centered at ``location``."""
    sx, sy, sz = (float(size[0]), float(size[1]), float(size[2]))
    r = min(float(radius), min(sx, sy, sz) * 0.46)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((sx, sy, sz, 1.0)))
    if r > 1e-5:
        bmesh.ops.bevel(
            bm,
            geom=bm.edges[:],
            offset=r,
            segments=segments,
            affect="EDGES",
            clamp_overlap=True,
            profile=0.5,
        )
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5)
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def _rounded_rect_loop_2d(width: float, height: float, corner_r: float, corner_segs: int) -> list[tuple[float, float]]:
    """Return a CCW 2D rounded-rectangle perimeter centered at (0, 0)."""
    r = min(max(corner_r, 0.001), width * 0.495, height * 0.495)
    hx = width * 0.5 - r
    hy = height * 0.5 - r
    corners = (
        (hx, hy, 0.0),
        (-hx, hy, math.pi * 0.5),
        (-hx, -hy, math.pi),
        (hx, -hy, math.pi * 1.5),
    )
    pts: list[tuple[float, float]] = []
    for cx, cy, start_a in corners:
        for i in range(corner_segs + 1):
            ang = start_a + (math.pi * 0.5) * (i / corner_segs)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def _build_stepped_slab_bmesh(
    rings_2d_with_y: list[tuple[list[tuple[float, float]], float]],
) -> bmesh.types.BMesh:
    """Loft a sequence of equal-length 2D (x, z) rings along Y and cap both ends."""
    bm = bmesh.new()
    vert_rings: list[list[bmesh.types.BMVert]] = []
    for ring_pts, y_pos in rings_2d_with_y:
        vert_rings.append([bm.verts.new((px, y_pos, pz)) for (px, pz) in ring_pts])

    n_pts = len(vert_rings[0])
    for r_idx in range(len(vert_rings) - 1):
        r0 = vert_rings[r_idx]
        r1 = vert_rings[r_idx + 1]
        for i in range(n_pts):
            j = (i + 1) % n_pts
            bm.faces.new((r0[i], r0[j], r1[j], r1[i]))

    # Cap front (first ring) and back (last ring) with clean centroid fans to avoid n-gon artifacts.
    front_y = rings_2d_with_y[0][1]
    back_y = rings_2d_with_y[-1][1]
    c_front = bm.verts.new((0.0, front_y, 0.0))
    c_back = bm.verts.new((0.0, back_y, 0.0))
    first = vert_rings[0]
    last = vert_rings[-1]
    for i in range(n_pts):
        j = (i + 1) % n_pts
        bm.faces.new((c_front, first[j], first[i]))
        bm.faces.new((c_back, last[i], last[j]))

    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def rounded_slab(
    name: str,
    width: float,
    height: float,
    depth: float,
    corner_r: float,
    bevel: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    corner_segs: int = 8,
    bevel_segs: int = 4,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a plump rounded-rectangle slab facing -Y (width=X, depth=Y, height=Z)."""
    b = min(bevel, corner_r * 0.85, depth * 0.46)
    half_d = depth * 0.5
    layers: list[tuple[list[tuple[float, float]], float]] = []

    # Front dome bevel rings (-half_d -> -half_d + b).
    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.sin(theta))
        y_pos = -half_d + b * (1.0 - math.cos(theta))
        pts = _rounded_rect_loop_2d(width - 2.0 * inset, height - 2.0 * inset, corner_r - inset, corner_segs)
        layers.append((pts, y_pos))

    # Back dome bevel rings (+half_d - b -> +half_d).
    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.cos(theta))
        y_pos = (half_d - b) + b * math.sin(theta)
        pts = _rounded_rect_loop_2d(width - 2.0 * inset, height - 2.0 * inset, corner_r - inset, corner_segs)
        layers.append((pts, y_pos))

    bm = _build_stepped_slab_bmesh(layers)
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def _rounded_ngon_loop_2d(sides: int, outer_r: float, corner_r: float, corner_segs: int, phase: float) -> list[tuple[float, float]]:
    """Return a CCW rounded regular polygon loop centered at (0, 0)."""
    half_step = math.pi / sides
    max_cr = outer_r * math.sin(half_step) * 0.85
    cr = min(max(corner_r, 0.002), max_cr)
    # Distance from origin to corner arc center.
    center_dist = outer_r - cr / math.cos(half_step)
    center_dist = max(center_dist, 0.01)
    pts: list[tuple[float, float]] = []
    for k in range(sides):
        ang = phase + (2.0 * math.pi * k) / sides
        cx = center_dist * math.cos(ang)
        cy = center_dist * math.sin(ang)
        start_a = ang - half_step
        end_a = ang + half_step
        for i in range(corner_segs + 1):
            a = start_a + (end_a - start_a) * (i / corner_segs)
            pts.append((cx + cr * math.cos(a), cy + cr * math.sin(a)))
    return pts


def rounded_polygon_slab(
    name: str,
    sides: int,
    outer_r: float,
    depth: float,
    corner_r: float,
    bevel: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    phase_deg: float = 0.0,
    corner_segs: int = 6,
    bevel_segs: int = 4,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a plump rounded regular polygon slab (triangle, octagon, etc.) facing -Y."""
    phase = math.radians(phase_deg)
    inradius = outer_r * math.cos(math.pi / sides)
    b = min(bevel, inradius * 0.35, depth * 0.46)
    half_d = depth * 0.5
    layers: list[tuple[list[tuple[float, float]], float]] = []

    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.sin(theta))
        y_pos = -half_d + b * (1.0 - math.cos(theta))
        scale_r = max(0.05, (inradius - inset) / inradius)
        pts = _rounded_ngon_loop_2d(sides, outer_r * scale_r, corner_r * scale_r, corner_segs, phase)
        layers.append((pts, y_pos))

    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.cos(theta))
        y_pos = (half_d - b) + b * math.sin(theta)
        scale_r = max(0.05, (inradius - inset) / inradius)
        pts = _rounded_ngon_loop_2d(sides, outer_r * scale_r, corner_r * scale_r, corner_segs, phase)
        layers.append((pts, y_pos))

    bm = _build_stepped_slab_bmesh(layers)
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def revolve_profile(
    name: str,
    profile_rz: Sequence[tuple[float, float]],
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    segs: int = 48,
    axis: str = "Z",
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Revolve an ``(r, z)`` meridian profile cleanly around ``axis``.

    Start and end points with ``r <= 1e-6`` collapse into single manifold pole vertices.
    """
    bm = bmesh.new()
    rings: list[tuple[bmesh.types.BMVert | None, list[bmesh.types.BMVert] | None]] = []
    for r_raw, z_pos in profile_rz:
        r = float(r_raw)
        z = float(z_pos)
        if r <= 1e-5:
            rings.append((bm.verts.new((0.0, 0.0, z)), None))
        else:
            verts = [
                bm.verts.new((r * math.cos(2.0 * math.pi * s / segs), r * math.sin(2.0 * math.pi * s / segs), z))
                for s in range(segs)
            ]
            rings.append((None, verts))

    for idx in range(len(rings) - 1):
        p0, r0 = rings[idx]
        p1, r1 = rings[idx + 1]
        if p0 is not None and r1 is not None:
            for s in range(segs):
                sn = (s + 1) % segs
                bm.faces.new((p0, r1[sn], r1[s]))
        elif r0 is not None and p1 is not None:
            for s in range(segs):
                sn = (s + 1) % segs
                bm.faces.new((r0[s], r0[sn], p1))
        elif r0 is not None and r1 is not None:
            for s in range(segs):
                sn = (s + 1) % segs
                bm.faces.new((r0[s], r0[sn], r1[sn], r1[s]))

    rot_mat = _axis_matrix(axis)
    if axis != "Z":
        bmesh.ops.transform(bm, matrix=rot_mat, verts=bm.verts[:])
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def rounded_cylinder(
    name: str,
    radius: float,
    depth: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    bevel: float = 0.03,
    segs: int = 48,
    bevel_segs: int = 4,
    axis: str = "Z",
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a watertight rounded-edge clay cylinder via ``revolve_profile``."""
    b = min(bevel, radius * 0.45, depth * 0.45)
    hd = depth * 0.5
    profile: list[tuple[float, float]] = [(0.0, -hd)]
    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        profile.append(((radius - b) + b * math.sin(theta), (-hd + b) - b * math.cos(theta)))
    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        profile.append(((radius - b) + b * math.cos(theta), (hd - b) + b * math.sin(theta)))
    profile.append((0.0, hd))
    return revolve_profile(name, profile, mat, col, segs=segs, axis=axis, location=location, rotation=rotation, parent=parent)


def capsule(
    name: str,
    radius: float,
    total_length: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    segs: int = 32,
    cap_rings: int = 8,
    axis: str = "Z",
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a smooth watertight clay capsule centered at ``location``."""
    half_body = max(0.0, (total_length - 2.0 * radius) * 0.5)
    profile: list[tuple[float, float]] = []
    for i in range(cap_rings + 1):
        phi = -math.pi * 0.5 + (math.pi * 0.5) * (i / cap_rings)
        profile.append((radius * math.cos(phi), -half_body + radius * math.sin(phi)))
    for i in range(cap_rings + 1):
        phi = (math.pi * 0.5) * (i / cap_rings)
        profile.append((radius * math.cos(phi), half_body + radius * math.sin(phi)))
    return revolve_profile(name, profile, mat, col, segs=segs, axis=axis, location=location, rotation=rotation, parent=parent)


def ellipsoid(
    name: str,
    radii: Sequence[float],
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    u_segments: int = 36,
    v_segments: int = 20,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a smooth clay sphere or ellipsoid."""
    rx, ry, rz = (float(radii[0]), float(radii[1]), float(radii[2]))
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(
        bm,
        u_segments=u_segments,
        v_segments=v_segments,
        radius=1.0,
        matrix=Matrix.Diagonal((rx, ry, rz, 1.0)),
    )
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def _catmull_rom_resample(points: list[Vector], steps_per_seg: int) -> list[Vector]:
    """Subdivide control points with a uniform Catmull-Rom spline."""
    if len(points) < 3 or steps_per_seg <= 1:
        return list(points)
    padded = [points[0] * 2.0 - points[1]] + list(points) + [points[-1] * 2.0 - points[-2]]
    out: list[Vector] = []
    for i in range(1, len(padded) - 2):
        p0, p1, p2, p3 = padded[i - 1], padded[i], padded[i + 1], padded[i + 2]
        for s in range(steps_per_seg):
            t = s / steps_per_seg
            t2 = t * t
            t3 = t2 * t
            pos = 0.5 * (
                (p1 * 2.0)
                + (-p0 + p2) * t
                + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2
                + (-p0 + p1 * 3.0 - p2 * 3.0 + p3) * t3
            )
            out.append(pos)
    out.append(points[-1])
    return out


def tube_along_points(
    name: str,
    points: Sequence[Sequence[float]],
    radii: float | Sequence[float],
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    radial_segs: int = 20,
    cap_rings: int = 4,
    smooth_steps: int = 0,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Sweep a rounded-cap clay tube along 3D points using parallel-transport frames."""
    raw_pts = [Vector(p) for p in points]
    dedup: list[Vector] = [raw_pts[0]]
    for p in raw_pts[1:]:
        if (p - dedup[-1]).length > 1e-6:
            dedup.append(p)
    if len(dedup) < 2:
        raise ValueError(f"tube_along_points({name!r}) needs at least 2 distinct points")

    pts = _catmull_rom_resample(dedup, smooth_steps) if smooth_steps > 1 else dedup
    n = len(pts)

    if isinstance(radii, (int, float)):
        r_vals = [float(radii)] * n
    else:
        r_in = [float(v) for v in radii]
        if len(r_in) == n:
            r_vals = r_in
        else:
            r_vals = []
            for i in range(n):
                u = (i / (n - 1)) * (len(r_in) - 1)
                idx = min(int(math.floor(u)), len(r_in) - 2)
                frac = u - idx
                r_vals.append(r_in[idx] * (1.0 - frac) + r_in[idx + 1] * frac)

    tangents: list[Vector] = []
    for i in range(n):
        if i == 0:
            t = pts[1] - pts[0]
        elif i == n - 1:
            t = pts[-1] - pts[-2]
        else:
            t = pts[i + 1] - pts[i - 1]
        tangents.append(t.normalized() if t.length > 1e-8 else Vector((0.0, 0.0, 1.0)))

    # Initial Bishop frame.
    t0 = tangents[0]
    ref = Vector((0.0, 0.0, 1.0)) if abs(t0.z) < 0.9 else Vector((1.0, 0.0, 0.0))
    normal = t0.cross(ref).normalized()
    binormal = t0.cross(normal).normalized()
    frames: list[tuple[Vector, Vector, Vector]] = [(t0, normal, binormal)]
    for i in range(1, n):
        ti = tangents[i]
        q = frames[-1][0].rotation_difference(ti)
        ni = q @ frames[-1][1]
        ni = ni - ti * ni.dot(ti)
        if ni.length < 1e-6:
            fallback = Vector((0.0, 0.0, 1.0)) if abs(ti.z) < 0.9 else Vector((1.0, 0.0, 0.0))
            ni = ti.cross(fallback)
        ni.normalize()
        bi = ti.cross(ni).normalized()
        frames.append((ti, ni, bi))

    bm = bmesh.new()
    rings: list[list[bmesh.types.BMVert]] = []

    def _add_ring(center: Vector, n_vec: Vector, b_vec: Vector, rad: float) -> list[bmesh.types.BMVert]:
        return [
            bm.verts.new(
                center
                + n_vec * (rad * math.cos(2.0 * math.pi * s / radial_segs))
                + b_vec * (rad * math.sin(2.0 * math.pi * s / radial_segs))
            )
            for s in range(radial_segs)
        ]

    # Start hemispherical dome cap (excluding pole).
    t_start, n_start, b_start = frames[0]
    r_start = r_vals[0]
    start_pole = bm.verts.new(pts[0] - t_start * r_start)
    for c in range(cap_rings - 1, 0, -1):
        phi = (math.pi * 0.5) * (c / cap_rings)
        rings.append(_add_ring(pts[0] - t_start * (r_start * math.sin(phi)), n_start, b_start, r_start * math.cos(phi)))

    # Body rings.
    for i in range(n):
        _, ni, bi = frames[i]
        rings.append(_add_ring(pts[i], ni, bi, r_vals[i]))

    # End hemispherical dome cap (excluding pole).
    t_end, n_end, b_end = frames[-1]
    r_end = r_vals[-1]
    for c in range(1, cap_rings):
        phi = (math.pi * 0.5) * (c / cap_rings)
        rings.append(_add_ring(pts[-1] + t_end * (r_end * math.sin(phi)), n_end, b_end, r_end * math.cos(phi)))
    end_pole = bm.verts.new(pts[-1] + t_end * r_end)

    for s in range(radial_segs):
        sn = (s + 1) % radial_segs
        bm.faces.new((start_pole, rings[0][sn], rings[0][s]))
    for r_idx in range(len(rings) - 1):
        ra = rings[r_idx]
        rb = rings[r_idx + 1]
        for s in range(radial_segs):
            sn = (s + 1) % radial_segs
            bm.faces.new((ra[s], ra[sn], rb[sn], rb[s]))
    for s in range(radial_segs):
        sn = (s + 1) % radial_segs
        bm.faces.new((rings[-1][s], rings[-1][sn], end_pole))

    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def arc_tube(
    name: str,
    center: Sequence[float],
    radius: float,
    start_deg: float,
    end_deg: float,
    tube_r: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    steps: int = 24,
    radial_segs: int = 18,
    plane: str = "XZ",
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a plump curved tube arc centered on ``center`` in plane ``XZ``, ``XY``, or ``YZ``."""
    cx, cy, cz = (float(center[0]), float(center[1]), float(center[2]))
    pts: list[tuple[float, float, float]] = []
    for i in range(steps + 1):
        ang = math.radians(start_deg + (end_deg - start_deg) * (i / steps))
        ca = radius * math.cos(ang)
        sa = radius * math.sin(ang)
        if plane == "XZ":
            pts.append((cx + ca, cy, cz + sa))
        elif plane == "XY":
            pts.append((cx + ca, cy + sa, cz))
        elif plane == "YZ":
            pts.append((cx, cy + ca, cz + sa))
        else:
            raise ValueError(f"Unsupported arc plane {plane!r}")
    return tube_along_points(
        name,
        pts,
        tube_r,
        mat,
        col,
        radial_segs=radial_segs,
        cap_rings=4,
        location=location,
        rotation=rotation,
        parent=parent,
    )


def _gear_contour_2d(
    teeth: int,
    outer_r: float,
    root_r: float,
    samples_per_tooth: int = 12,
) -> list[tuple[float, float]]:
    """Return a smooth chunky clay gear perimeter in 2D (x, z)."""
    pts: list[tuple[float, float]] = []
    total = teeth * samples_per_tooth
    for i in range(total):
        ang = (2.0 * math.pi * i) / total
        phase = (i % samples_per_tooth) / samples_per_tooth
        # Flat-topped trapezoid smoothed via cosine ramp for plump matte gear teeth.
        wave = math.cos(2.0 * math.pi * phase)
        t = max(0.0, min(1.0, (wave + 0.35) / 0.70))
        smooth_t = t * t * (3.0 - 2.0 * t)
        r = root_r + (outer_r - root_r) * smooth_t
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    return pts


def gear_slab(
    name: str,
    teeth: int,
    outer_r: float,
    root_r: float,
    depth: float,
    bevel: float,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
    *,
    bevel_segs: int = 3,
    location: Sequence[float] = (0.0, 0.0, 0.0),
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Create a chunky matte clay gear slab facing -Y with stepped bevel rims."""
    base_pts = _gear_contour_2d(teeth, outer_r, root_r, samples_per_tooth=12)
    b = min(bevel, root_r * 0.14, depth * 0.44)
    half_d = depth * 0.5
    layers: list[tuple[list[tuple[float, float]], float]] = []

    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.sin(theta))
        y_pos = -half_d + b * (1.0 - math.cos(theta))
        scale_r = max(0.2, (root_r - inset) / root_r)
        layers.append(([(px * scale_r, pz * scale_r) for (px, pz) in base_pts], y_pos))

    for i in range(bevel_segs + 1):
        theta = (math.pi * 0.5) * (i / bevel_segs)
        inset = b * (1.0 - math.cos(theta))
        y_pos = (half_d - b) + b * math.sin(theta)
        scale_r = max(0.2, (root_r - inset) / root_r)
        layers.append(([(px * scale_r, pz * scale_r) for (px, pz) in base_pts], y_pos))

    bm = _build_stepped_slab_bmesh(layers)
    return make_mesh_object(name, bm, mat, col, location=location, rotation=rotation, parent=parent)


def _aim_object_at(obj: bpy.types.Object, target: Vector) -> None:
    """Orient a camera or light so its local -Z axis aims at ``target``."""
    direction = target - obj.location
    obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()


def setup_studio(
    scene: bpy.types.Scene,
    target_center: Sequence[float] = (0.0, 0.0, 0.0),
    cam_dist: float = STUDIO_CAM_DIST,
    lens_mm: float = STUDIO_CAM_LENS_MM,
) -> dict[str, bpy.types.Object]:
    """Create the single shared 85 mm camera, soft 3-point Area rig, and warm world."""
    studio_col = ensure_collection("Studio")
    target = Vector(target_center)

    az = math.radians(STUDIO_CAM_AZIMUTH_DEG)
    el = math.radians(STUDIO_CAM_ELEVATION_DEG)
    cam_offset = Vector((
        cam_dist * math.cos(el) * math.sin(az),
        -cam_dist * math.cos(el) * math.cos(az),
        cam_dist * math.sin(el),
    ))
    cam_data = bpy.data.cameras.new("Studio_Camera")
    cam_data.type = "PERSP"
    cam_data.lens = lens_mm
    cam_data.sensor_fit = "AUTO"
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 0.1
    cam_data.clip_end = 50.0
    cam_obj = bpy.data.objects.new("Studio_Camera", cam_data)
    cam_obj.location = target + cam_offset
    _aim_object_at(cam_obj, target)
    studio_col.objects.link(cam_obj)
    scene.camera = cam_obj

    created: dict[str, bpy.types.Object] = {"camera": cam_obj}
    for name, offset, size, energy, hex_col in STUDIO_LIGHTS:
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.shape = "SQUARE"
        ldata.size = size
        ldata.energy = energy
        ldata.color = srgb_to_linear(hex_col)[:3]
        lobj = bpy.data.objects.new(name, ldata)
        lobj.location = target + Vector(offset)
        _aim_object_at(lobj, target)
        studio_col.objects.link(lobj)
        created[name] = lobj

    world = bpy.data.worlds.new("ClayStudioWorld")
    # Blender 5.x worlds already include Background + World Output nodes.
    wnt = world.node_tree
    bg = next((n for n in wnt.nodes if n.type == "BACKGROUND"), None)
    wout = next((n for n in wnt.nodes if n.type == "OUTPUT_WORLD"), None)
    if bg is None:
        bg = wnt.nodes.new("ShaderNodeBackground")
    if wout is None:
        wout = wnt.nodes.new("ShaderNodeOutputWorld")
    if not wout.inputs["Surface"].is_linked:
        wnt.links.new(bg.outputs["Background"], wout.inputs["Surface"])
    bg.inputs["Color"].default_value = srgb_to_linear(STUDIO_WORLD_HEX)
    bg.inputs["Strength"].default_value = STUDIO_WORLD_STRENGTH
    scene.world = world

    return created


def configure_render(
    scene: bpy.types.Scene,
    preset: str = "final",
    size: int = 512,
) -> dict[str, str]:
    """Configure Cycles transparent RGBA rendering under Khronos PBR Neutral."""
    if preset not in ("preview", "final"):
        raise ValueError(f"Unknown preset {preset!r}; expected 'preview' or 'final'")

    scene.render.engine = "CYCLES"
    device_label = "CPU"

    prefs = bpy.context.preferences.addons.get("cycles")
    if prefs is not None:
        cprefs = prefs.preferences
        chosen = None
        for backend in ("OPTIX", "CUDA", "HIP", "METAL", "ONEAPI"):
            try:
                cprefs.compute_device_type = backend
                cprefs.get_devices()
                matches = [d for d in cprefs.devices if d.type == backend]
                if matches:
                    for dev in cprefs.devices:
                        dev.use = (dev.type == backend)
                    chosen = backend
                    break
            except (TypeError, AttributeError, RuntimeError):
                continue
        if chosen is not None:
            scene.cycles.device = "GPU"
            device_label = f"GPU:{chosen}"
        else:
            scene.cycles.device = "CPU"
    else:
        scene.cycles.device = "CPU"

    if preset == "preview":
        scene.cycles.samples = 32
        scene.cycles.adaptive_threshold = 0.05
    else:
        scene.cycles.samples = 128
        scene.cycles.adaptive_threshold = 0.015

    scene.cycles.use_adaptive_sampling = True
    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 4
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 4
    scene.cycles.transparent_max_bounces = 8
    scene.cycles.sample_clamp_indirect = 8.0
    scene.cycles.blur_glossy = 0.5

    denoiser_label = "off"
    try:
        scene.cycles.use_denoising = True
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
        scene.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        denoiser_label = "OPENIMAGEDENOISE"
    except (TypeError, AttributeError):
        try:
            scene.cycles.use_denoising = True
            denoiser_label = "default"
        except (TypeError, AttributeError):
            pass

    scene.render.film_transparent = True
    scene.display_settings.display_device = "sRGB"

    view_transform_used = scene.view_settings.view_transform
    for candidate in ("Khronos PBR Neutral", "Standard", "AgX"):
        try:
            scene.view_settings.view_transform = candidate
            view_transform_used = candidate
            break
        except TypeError:
            continue
    try:
        scene.view_settings.look = "None"
    except TypeError:
        pass
    scene.view_settings.exposure = 0.22
    scene.view_settings.gamma = 1.0

    scene.render.resolution_x = size
    scene.render.resolution_y = size
    scene.render.resolution_percentage = 100
    scene.render.image_settings.media_type = "IMAGE"
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 15

    return {
        "engine": scene.render.engine,
        "device": device_label,
        "denoiser": denoiser_label,
        "view_transform": view_transform_used,
    }


def collection_bounds(col: bpy.types.Collection) -> tuple[Vector, Vector]:
    """Return world-space (min, max) bounds for all mesh objects in ``col``."""
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    for obj in col.objects:
        if obj.type != "MESH":
            continue
        eo = obj.evaluated_get(dg)
        tmp = eo.to_mesh()
        mw = eo.matrix_world
        for v in tmp.vertices:
            wc = mw @ v.co
            xs.append(wc.x)
            ys.append(wc.y)
            zs.append(wc.z)
        eo.to_mesh_clear()
    if not xs:
        return (Vector((0.0, 0.0, 0.0)), Vector((0.0, 0.0, 0.0)))
    return (Vector((min(xs), min(ys), min(zs))), Vector((max(xs), max(ys), max(zs))))


def normalize_collection(
    col: bpy.types.Collection,
    target_max_dim: float = 1.48,
    center: Sequence[float] = (0.0, 0.0, 0.0),
) -> bpy.types.Object:
    """Scale and translate top-level objects in ``col`` to fit ``target_max_dim``."""
    lo, hi = collection_bounds(col)
    dims = hi - lo
    max_dim = max(dims.x, dims.y, dims.z)
    scale_factor = (target_max_dim / max_dim) if max_dim > 1e-6 else 1.0
    mid = (lo + hi) * 0.5
    root = make_empty("NormRoot", col)
    top_level = [o for o in col.objects if o is not root and o.parent is None]
    for obj in top_level:
        obj.parent = root
    root.scale = Vector((scale_factor, scale_factor, scale_factor))
    root.location = Vector(center) - mid * scale_factor
    bpy.context.view_layer.update()
    return root


def measure_collection(col: bpy.types.Collection) -> dict[str, object]:
    """Measure evaluated triangle count, object count, and world bounding dimensions."""
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    mesh_objs = [o for o in col.objects if o.type == "MESH"]
    total_tris = 0
    for obj in mesh_objs:
        eo = obj.evaluated_get(dg)
        tmp = eo.to_mesh()
        tmp.calc_loop_triangles()
        total_tris += len(tmp.loop_triangles)
        eo.to_mesh_clear()
    lo, hi = collection_bounds(col)
    dims = hi - lo
    return {
        "objects": len(mesh_objs),
        "tris": total_tris,
        "dimensions": [round(dims.x, 4), round(dims.y, 4), round(dims.z, 4)],
    }


def save_webp_256(png_path: Path | str, webp_path: Path | str, quality: int = 92) -> tuple[str, int | None]:
    """Downsample a rendered 512x512 RGBA PNG to 256x256 transparent WebP.

    Uses Pillow (with premultiplied-alpha Lanczos when NumPy is available to
    prevent dark fringe halos), falls back to ``cwebp``, and otherwise leaves
    the PNG untouched with a clear message.
    """
    src = Path(png_path)
    dst = Path(webp_path)
    dst.parent.mkdir(parents=True, exist_ok=True)

    # 1) Try Pillow.
    try:
        from PIL import Image

        resample = Image.Resampling.LANCZOS if hasattr(Image, "Resampling") else Image.LANCZOS
        with Image.open(src) as img:
            rgba = img.convert("RGBA")
            resized = None
            try:
                import numpy as np

                arr = np.asarray(rgba, dtype=np.float32) / 255.0
                alpha = arr[..., 3:4]
                premul = np.concatenate([arr[..., :3] * alpha, alpha], axis=-1)
                chans = []
                for c in range(4):
                    ch_img = Image.fromarray(np.clip(premul[..., c] * 255.0, 0.0, 255.0).astype(np.uint8), mode="L")
                    ch_rs = np.asarray(ch_img.resize((256, 256), resample=resample), dtype=np.float32) / 255.0
                    chans.append(ch_rs)
                a_out = chans[3]
                rgb_out = np.zeros((256, 256, 3), dtype=np.float32)
                mask = a_out > 1e-4
                for c in range(3):
                    rgb_out[..., c][mask] = np.clip(chans[c][mask] / a_out[mask], 0.0, 1.0)
                out_u8 = np.clip(np.dstack([rgb_out, a_out]) * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)
                resized = Image.fromarray(out_u8, mode="RGBA")
            except ImportError:
                resized = rgba.resize((256, 256), resample=resample)
            resized.save(dst, format="WEBP", quality=quality, method=6, lossless=False)
        return ("pillow", dst.stat().st_size)
    except ImportError:
        pass
    except Exception as exc:
        print(f"[warn] Pillow WebP conversion failed ({exc}); trying cwebp fallback.")

    # 2) Try cwebp CLI.
    cwebp_exe = shutil.which("cwebp")
    if cwebp_exe is not None:
        cmd = [
            cwebp_exe,
            "-q",
            str(quality),
            "-alpha_q",
            "100",
            "-m",
            "6",
            "-resize",
            "256",
            "256",
            str(src),
            "-o",
            str(dst),
        ]
        try:
            subprocess.run(cmd, check=True, capture_output=True, text=True)
            return ("cwebp", dst.stat().st_size)
        except subprocess.CalledProcessError as exc:
            print(f"[warn] cwebp conversion failed ({exc.stderr.strip()}); keeping PNG.")

    # 3) Graceful fallback: keep the 512x512 RGBA PNG.
    print(
        f"[warn] Neither Pillow nor cwebp is available to convert {src.name} -> {dst.name}. "
        "Leaving the 512x512 RGBA PNG in place. Install Pillow into Blender's Python or install cwebp."
    )
    return ("png_only", None)
