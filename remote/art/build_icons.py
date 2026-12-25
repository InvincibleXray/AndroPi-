"""10 chunky matte clay icons for :remote (same family as design/site/icons/).

Every icon is built facing ``-Y``, gently tilted/turned for dimensional clay
charm, and normalized inside the shared studio frame so all 10 share one
camera, lens, and soft 3-point lighting rig.

Important UX rule from ``TASK3_LOOK.md``:
- ``start`` is obsidian/ink on cream (NOT red), keeping red reserved for STOP/E-STOP.
"""

from __future__ import annotations

import math

import bpy

from scene_common import (
    arc_tube,
    capsule,
    ellipsoid,
    ensure_collection,
    gear_slab,
    make_empty,
    normalize_collection,
    rounded_box,
    rounded_cylinder,
    rounded_polygon_slab,
    rounded_slab,
    tube_along_points,
)

ICON_NAMES: tuple[str, ...] = (
    "start",
    "stop",
    "home",
    "manual",
    "autonomous",
    "camera",
    "map",
    "battery",
    "connection",
    "settings",
)


def _slab_with_skirt(
    name: str,
    width: float,
    height: float,
    depth: float,
    corner_r: float,
    bevel: float,
    top_mat: bpy.types.Material,
    skirt_mat: bpy.types.Material,
    col: bpy.types.Collection,
    parent: bpy.types.Object,
) -> None:
    """Create a thick rounded clay slab with a slightly offset lower edge lip."""
    rounded_slab(
        f"{name}_Top",
        width=width,
        height=height,
        depth=depth,
        corner_r=corner_r,
        bevel=bevel,
        mat=top_mat,
        col=col,
        location=(0.0, -0.025, 0.025),
        parent=parent,
    )
    rounded_slab(
        f"{name}_Skirt",
        width=width * 0.99,
        height=height * 0.99,
        depth=depth * 0.85,
        corner_r=corner_r,
        bevel=bevel * 0.8,
        mat=skirt_mat,
        col=col,
        location=(0.0, 0.04, -0.045),
        parent=parent,
    )


def _build_start(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Cream clay slab with bold obsidian play triangle (NOT red)."""
    _slab_with_skirt("Start_Slab", 1.24, 1.24, 0.28, 0.30, 0.055, mats["cream"], mats["cream_soft"], col, root)
    # Equilateral triangle pointing right (+X -> phase 0 deg).
    rounded_polygon_slab(
        "Start_Play",
        sides=3,
        outer_r=0.39,
        depth=0.17,
        corner_r=0.075,
        bevel=0.036,
        phase_deg=0.0,
        mat=mats["obsidian"],
        col=col,
        location=(0.045, -0.185, 0.025),
        parent=root,
    )


def _build_stop(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Bold red rounded octagon slab with crisp cream center square."""
    rounded_polygon_slab(
        "Stop_Octagon",
        sides=8,
        outer_r=0.68,
        depth=0.29,
        corner_r=0.09,
        bevel=0.052,
        phase_deg=22.5,
        mat=mats["red"],
        col=col,
        location=(0.0, -0.02, 0.02),
        parent=root,
    )
    rounded_polygon_slab(
        "Stop_Skirt",
        sides=8,
        outer_r=0.67,
        depth=0.22,
        corner_r=0.09,
        bevel=0.042,
        phase_deg=22.5,
        mat=mats["red_dark"],
        col=col,
        location=(0.0, 0.045, -0.042),
        parent=root,
    )
    rounded_slab(
        "Stop_Square",
        width=0.50,
        height=0.50,
        depth=0.15,
        corner_r=0.085,
        bevel=0.032,
        mat=mats["cream"],
        col=col,
        location=(0.0, -0.175, 0.02),
        parent=root,
    )


def _build_home(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Cozy cream house cube, red pitched roof, chimney, obsidian door & window."""
    rounded_box(
        "Home_Walls",
        size=(0.94, 0.72, 0.62),
        radius=0.09,
        segments=4,
        mat=mats["cream"],
        col=col,
        location=(0.0, 0.0, -0.22),
        parent=root,
    )
    # Soft cream base plinth.
    rounded_box(
        "Home_Base",
        size=(1.02, 0.78, 0.14),
        radius=0.05,
        segments=4,
        mat=mats["cream_soft"],
        col=col,
        location=(0.0, 0.0, -0.51),
        parent=root,
    )
    # Overhanging pitched red gable roof (two thick rounded slopes + ridge cap).
    for side in (-1, 1):
        rounded_box(
            f"Home_Roof_{'L' if side < 0 else 'R'}",
            size=(0.76, 0.90, 0.16),
            radius=0.055,
            segments=4,
            mat=mats["red"],
            col=col,
            location=(side * 0.285, 0.0, 0.24),
            rotation=(0.0, side * 0.66, 0.0),
            parent=root,
        )
    capsule(
        "Home_Ridge",
        radius=0.082,
        total_length=0.92,
        axis="Y",
        mat=mats["red"],
        col=col,
        location=(0.0, 0.0, 0.44),
        parent=root,
    )
    # Cute chimney stub.
    rounded_box(
        "Home_Chimney",
        size=(0.20, 0.20, 0.34),
        radius=0.045,
        segments=4,
        mat=mats["red_dark"],
        col=col,
        location=(0.28, 0.10, 0.38),
        parent=root,
    )
    # Chunky dark rounded door + cream knob dot.
    rounded_slab(
        "Home_Door",
        width=0.28,
        height=0.40,
        depth=0.09,
        corner_r=0.095,
        bevel=0.024,
        mat=mats["obsidian"],
        col=col,
        location=(0.0, -0.355, -0.31),
        parent=root,
    )
    ellipsoid(
        "Home_Knob",
        radii=(0.032, 0.024, 0.032),
        mat=mats["cream"],
        col=col,
        u_segments=18,
        v_segments=12,
        location=(0.08, -0.408, -0.32),
        parent=root,
    )
    # Tiny round attic window.
    rounded_cylinder(
        "Home_Window_Ring",
        radius=0.115,
        depth=0.08,
        bevel=0.022,
        axis="Y",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, -0.345, 0.08),
        parent=root,
    )
    rounded_cylinder(
        "Home_Window_Glass",
        radius=0.072,
        depth=0.09,
        bevel=0.014,
        axis="Y",
        mat=mats["screen_dark"],
        col=col,
        location=(0.0, -0.352, 0.08),
        parent=root,
    )


def _build_manual(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Chunky cream/obsidian arcade joystick base with red clay ball knob."""
    rounded_slab(
        "Joy_Base",
        width=1.20,
        height=0.92,
        depth=0.26,
        corner_r=0.24,
        bevel=0.055,
        mat=mats["cream"],
        col=col,
        location=(0.0, 0.0, -0.36),
        rotation=(math.pi * 0.5, 0.0, 0.0),
        parent=root,
    )
    rounded_slab(
        "Joy_Skirt",
        width=1.18,
        height=0.90,
        depth=0.16,
        corner_r=0.23,
        bevel=0.04,
        mat=mats["cream_soft"],
        col=col,
        location=(0.0, 0.0, -0.47),
        rotation=(math.pi * 0.5, 0.0, 0.0),
        parent=root,
    )
    # Obsidian dome dust-washer collar.
    rounded_cylinder(
        "Joy_Collar",
        radius=0.26,
        depth=0.16,
        bevel=0.05,
        segs=40,
        bevel_segs=5,
        axis="Z",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.0, -0.19),
        parent=root,
    )
    # Subtle tilted joystick shaft + plump red ball top.
    stick_pivot = make_empty("Joy_StickPivot", col, location=(0.0, 0.0, -0.18), rotation=(-0.10, 0.16, 0.0), parent=root)
    capsule(
        "Joy_Shaft",
        radius=0.068,
        total_length=0.60,
        axis="Z",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.0, 0.28),
        parent=stick_pivot,
    )
    ellipsoid(
        "Joy_Knob",
        radii=(0.255, 0.255, 0.255),
        mat=mats["red"],
        col=col,
        u_segments=38,
        v_segments=24,
        location=(0.0, 0.0, 0.60),
        parent=stick_pivot,
    )
    # Small directional arrow/dot nubs on front/left/right of base.
    for nx, ny, mat_name in ((-0.40, 0.0, "obsidian"), (0.40, 0.0, "obsidian"), (0.0, -0.32, "peach_accent")):
        ellipsoid(
            f"Joy_Dot_{nx:.2f}_{ny:.2f}",
            radii=(0.055, 0.055, 0.032),
            mat=mats[mat_name],
            col=col,
            u_segments=18,
            v_segments=12,
            location=(nx, ny, -0.225),
            parent=root,
        )


def _build_autonomous(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Rounded cream compass puck with obsidian bezel ring and red/obsidian needle."""
    rounded_cylinder(
        "Compass_Body",
        radius=0.64,
        depth=0.28,
        bevel=0.065,
        segs=56,
        bevel_segs=5,
        axis="Y",
        mat=mats["cream"],
        col=col,
        location=(0.0, 0.0, 0.0),
        parent=root,
    )
    # Obsidian outer rim ring.
    arc_tube(
        "Compass_Rim",
        center=(0.0, -0.105, 0.0),
        radius=0.535,
        start_deg=0.0,
        end_deg=358.0,
        tube_r=0.055,
        mat=mats["obsidian"],
        col=col,
        steps=48,
        radial_segs=18,
        plane="XZ",
        parent=root,
    )
    # Four cardinal tick nubs.
    for idx, ang_deg in enumerate((0.0, 90.0, 180.0, 270.0)):
        ang = math.radians(ang_deg)
        tx = 0.40 * math.cos(ang)
        tz = 0.40 * math.sin(ang)
        ellipsoid(
            f"Compass_Tick_{idx}",
            radii=(0.042, 0.025, 0.042),
            mat=mats["cream_soft"],
            col=col,
            u_segments=16,
            v_segments=12,
            location=(tx, -0.142, tz),
            parent=root,
        )
    # Two-tone diamond compass needle pointing upper-right (~42 deg).
    needle_pivot = make_empty("Compass_Needle", col, location=(0.0, -0.165, 0.0), rotation=(0.0, 0.72, 0.0), parent=root)
    rounded_polygon_slab(
        "Needle_North",
        sides=3,
        outer_r=0.285,
        depth=0.10,
        corner_r=0.045,
        bevel=0.024,
        phase_deg=90.0,
        mat=mats["red"],
        col=col,
        location=(0.0, 0.0, 0.145),
        parent=needle_pivot,
    )
    rounded_polygon_slab(
        "Needle_South",
        sides=3,
        outer_r=0.285,
        depth=0.10,
        corner_r=0.045,
        bevel=0.024,
        phase_deg=270.0,
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.0, -0.145),
        parent=needle_pivot,
    )
    ellipsoid(
        "Needle_Hub",
        radii=(0.082, 0.068, 0.082),
        mat=mats["cream"],
        col=col,
        u_segments=24,
        v_segments=16,
        location=(0.0, -0.025, 0.0),
        parent=needle_pivot,
    )


def _build_camera(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Chunky cream camera body, obsidian lens barrel, glossy glass, red shutter button."""
    rounded_slab(
        "Cam_Body",
        width=1.24,
        height=0.82,
        depth=0.52,
        corner_r=0.21,
        bevel=0.065,
        mat=mats["cream"],
        col=col,
        location=(0.0, 0.06, -0.05),
        parent=root,
    )
    # Soft cream viewfinder hump.
    rounded_slab(
        "Cam_Hump",
        width=0.46,
        height=0.24,
        depth=0.42,
        corner_r=0.09,
        bevel=0.042,
        mat=mats["cream_soft"],
        col=col,
        location=(-0.18, 0.06, 0.38),
        parent=root,
    )
    # Tiny dark flash window.
    rounded_slab(
        "Cam_Flash",
        width=0.18,
        height=0.11,
        depth=0.08,
        corner_r=0.04,
        bevel=0.016,
        mat=mats["obsidian"],
        col=col,
        location=(-0.38, -0.20, 0.21),
        parent=root,
    )
    # Red chunky shutter button on top-right.
    rounded_cylinder(
        "Cam_Shutter",
        radius=0.11,
        depth=0.15,
        bevel=0.036,
        segs=32,
        axis="Z",
        mat=mats["red"],
        col=col,
        location=(0.35, 0.02, 0.39),
        parent=root,
    )
    # Obsidian lens barrel.
    rounded_cylinder(
        "Cam_Barrel",
        radius=0.355,
        depth=0.32,
        bevel=0.055,
        segs=48,
        bevel_segs=5,
        axis="Y",
        mat=mats["obsidian"],
        col=col,
        location=(0.04, -0.26, -0.05),
        parent=root,
    )
    # Thin red-dark accent ring inside lens bezel.
    rounded_cylinder(
        "Cam_AccentRing",
        radius=0.272,
        depth=0.08,
        bevel=0.022,
        segs=44,
        axis="Y",
        mat=mats["red_dark"],
        col=col,
        location=(0.04, -0.395, -0.05),
        parent=root,
    )
    # Glossy dark curved glass element + catchlights.
    ellipsoid(
        "Cam_Glass",
        radii=(0.225, 0.068, 0.225),
        mat=mats["screen_dark"],
        col=col,
        u_segments=34,
        v_segments=18,
        location=(0.04, -0.40, -0.05),
        parent=root,
    )
    ellipsoid(
        "Cam_Catch_Big",
        radii=(0.062, 0.022, 0.062),
        mat=mats["white_catchlight"],
        col=col,
        u_segments=18,
        v_segments=12,
        location=(-0.035, -0.46, 0.025),
        parent=root,
    )
    ellipsoid(
        "Cam_Catch_Small",
        radii=(0.026, 0.014, 0.026),
        mat=mats["white_catchlight"],
        col=col,
        u_segments=14,
        v_segments=10,
        location=(0.115, -0.455, -0.11),
        parent=root,
    )


def _build_map(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Accordion-folded 3-panel cream map card with peach route bar and red clay pin."""
    panel_w = 0.42
    panel_h = 0.94
    panel_d = 0.13
    # Shared y=0.0 so alternating +/-0.34 rad yaw hinges meet edge-to-edge cleanly.
    folds = (
        (-0.38, 0.0, 0.34, "cream"),
        (0.0, 0.0, -0.34, "cream_soft"),
        (0.38, 0.0, 0.34, "cream"),
    )
    for idx, (px, py, yaw, mat_name) in enumerate(folds):
        rounded_slab(
            f"Map_Panel_{idx}",
            width=panel_w,
            height=panel_h,
            depth=panel_d,
            corner_r=0.085,
            bevel=0.028,
            mat=mats[mat_name],
            col=col,
            location=(px, py, -0.06),
            rotation=(0.0, 0.0, yaw),
            parent=root,
        )

    # Raised peach route line sweeping smoothly across the front face of the three folds.
    route_pts = [
        (-0.48, -0.115, -0.28),
        (-0.22, -0.045, -0.02),
        (0.04, -0.095, -0.18),
        (0.26, -0.125, 0.02),
    ]
    tube_along_points(
        "Map_Route",
        route_pts,
        0.044,
        mats["peach_accent"],
        col,
        radial_segs=16,
        cap_rings=4,
        smooth_steps=8,
        parent=root,
    )
    # Soft peach map bars echoing design/site/icons/merge.webp.
    for b_idx, (bx, by, bz, blen, rot_z) in enumerate((
        (-0.38, -0.082, 0.16, 0.22, 0.34),
        (-0.38, -0.082, 0.03, 0.18, 0.34),
        (0.0, -0.082, 0.18, 0.22, -0.34),
    )):
        capsule(
            f"Map_Bar_{b_idx}",
            radius=0.026,
            total_length=blen,
            axis="X",
            mat=mats["peach_accent"],
            col=col,
            location=(bx, by, bz),
            rotation=(0.0, 0.0, rot_z),
            parent=root,
        )

    # Chunky red teardrop clay map pin perched above the right panel.
    pin_pivot = make_empty("Map_Pin", col, location=(0.26, -0.16, 0.28), rotation=(-0.08, 0.08, 0.0), parent=root)
    ellipsoid(
        "Pin_Head",
        radii=(0.215, 0.15, 0.215),
        mat=mats["red"],
        col=col,
        u_segments=32,
        v_segments=22,
        location=(0.0, 0.0, 0.12),
        parent=pin_pivot,
    )
    tube_along_points(
        "Pin_Tail",
        [(0.0, 0.0, 0.04), (0.0, 0.0, -0.22)],
        [0.14, 0.028],
        mats["red"],
        col,
        radial_segs=22,
        cap_rings=4,
        parent=pin_pivot,
    )
    ellipsoid(
        "Pin_Dot",
        radii=(0.082, 0.065, 0.082),
        mat=mats["cream"],
        col=col,
        u_segments=22,
        v_segments=14,
        location=(0.0, -0.11, 0.12),
        parent=pin_pivot,
    )


def _build_battery(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Tilted cream/obsidian battery capsule with terminal cap and 3 warm charge bars."""
    tilt = make_empty("Battery_Tilt", col, rotation=(0.0, -0.14, 0.0), parent=root)

    # Obsidian chunky outer housing.
    rounded_slab(
        "Bat_Frame",
        width=1.18,
        height=0.72,
        depth=0.38,
        corner_r=0.17,
        bevel=0.055,
        mat=mats["obsidian"],
        col=col,
        location=(-0.04, 0.0, 0.0),
        parent=tilt,
    )
    # Recessed cream inner tray backing.
    rounded_slab(
        "Bat_Tray",
        width=0.98,
        height=0.52,
        depth=0.10,
        corner_r=0.10,
        bevel=0.022,
        mat=mats["cream"],
        col=col,
        location=(-0.04, -0.17, 0.0),
        parent=tilt,
    )
    # Positive terminal nub on +X end.
    rounded_box(
        "Bat_Cap",
        size=(0.18, 0.24, 0.30),
        radius=0.055,
        segments=4,
        mat=mats["obsidian"],
        col=col,
        location=(0.60, 0.0, 0.0),
        parent=tilt,
    )
    # 3 chunky charge bars: 2 bold red + 1 warm peach_accent.
    bars = (
        (-0.31, "red"),
        (-0.04, "red"),
        (0.23, "peach_accent"),
    )
    for idx, (bx, mat_name) in enumerate(bars):
        rounded_slab(
            f"Bat_Bar_{idx}",
            width=0.21,
            height=0.36,
            depth=0.11,
            corner_r=0.055,
            bevel=0.024,
            mat=mats[mat_name],
            col=col,
            location=(bx, -0.225, 0.0),
            parent=tilt,
        )


def _build_connection(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Rounded cream slab with 3 chunky obsidian signal arcs and red bottom dot."""
    _slab_with_skirt("Conn_Slab", 1.24, 1.10, 0.26, 0.28, 0.052, mats["cream"], mats["cream_soft"], col, root)

    dot_center = (0.0, -0.18, -0.27)
    ellipsoid(
        "Conn_Dot",
        radii=(0.115, 0.088, 0.115),
        mat=mats["red"],
        col=col,
        u_segments=26,
        v_segments=18,
        location=dot_center,
        parent=root,
    )
    for idx, radius in enumerate((0.27, 0.46, 0.65)):
        arc_tube(
            f"Conn_Arc_{idx}",
            center=(0.0, -0.18, -0.27),
            radius=radius,
            start_deg=44.0,
            end_deg=136.0,
            tube_r=0.058,
            mat=mats["obsidian"],
            col=col,
            steps=24,
            radial_segs=18,
            plane="XZ",
            parent=root,
        )


def _build_settings(mats: dict[str, bpy.types.Material], col: bpy.types.Collection, root: bpy.types.Object) -> None:
    """Chunky rounded 8-tooth cream gear with obsidian collar, red cap, and bolt dot."""
    gear_slab(
        "Gear_Body",
        teeth=8,
        outer_r=0.66,
        root_r=0.49,
        depth=0.28,
        bevel=0.042,
        bevel_segs=4,
        mat=mats["cream"],
        col=col,
        location=(0.0, -0.018, 0.018),
        parent=root,
    )
    gear_slab(
        "Gear_Skirt",
        teeth=8,
        outer_r=0.65,
        root_r=0.48,
        depth=0.22,
        bevel=0.036,
        bevel_segs=3,
        mat=mats["cream_soft"],
        col=col,
        location=(0.0, 0.05, -0.042),
        parent=root,
    )
    rounded_cylinder(
        "Gear_Collar",
        radius=0.31,
        depth=0.14,
        bevel=0.036,
        segs=40,
        bevel_segs=4,
        axis="Y",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, -0.16, 0.018),
        parent=root,
    )
    rounded_cylinder(
        "Gear_CenterRed",
        radius=0.195,
        depth=0.12,
        bevel=0.032,
        segs=36,
        bevel_segs=4,
        axis="Y",
        mat=mats["red"],
        col=col,
        location=(0.0, -0.21, 0.018),
        parent=root,
    )
    ellipsoid(
        "Gear_Bolt",
        radii=(0.064, 0.045, 0.064),
        mat=mats["cream"],
        col=col,
        u_segments=20,
        v_segments=14,
        location=(0.0, -0.268, 0.018),
        parent=root,
    )


_ICON_BUILDERS = {
    "start": (_build_start, (-0.06, 0.04, -0.22)),
    "stop": (_build_stop, (-0.06, -0.04, -0.20)),
    "home": (_build_home, (-0.04, 0.03, -0.24)),
    "manual": (_build_manual, (0.14, -0.05, -0.24)),
    "autonomous": (_build_autonomous, (-0.08, 0.04, -0.22)),
    "camera": (_build_camera, (-0.05, -0.05, -0.25)),
    "map": (_build_map, (-0.06, 0.05, -0.18)),
    "battery": (_build_battery, (-0.06, 0.03, -0.22)),
    "connection": (_build_connection, (-0.06, -0.04, -0.20)),
    "settings": (_build_settings, (-0.07, 0.04, -0.21)),
}


def build_icon(name: str, mats: dict[str, bpy.types.Material]) -> bpy.types.Collection:
    """Build and normalize one of the 10 clay icons inside the shared studio frame."""
    if name not in _ICON_BUILDERS:
        raise ValueError(f"Unknown icon {name!r}; expected one of {ICON_NAMES}")

    builder, tilt_euler = _ICON_BUILDERS[name]
    col = ensure_collection(f"Asset_icon_{name}")
    root = make_empty(f"IconRoot_{name}", col, rotation=tilt_euler)
    builder(mats, col, root)
    normalize_collection(col, target_max_dim=1.46, center=(0.0, 0.0, 0.0))
    return col
