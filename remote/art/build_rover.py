"""Clay rover character generator for :remote (6 state poses).

Character design follows the soft matte clay language from ``design/site/``
and ``TASK3_LOOK.md``: a small two-wheeled differential-drive cream rover
with a chunky tilted rounded-rectangle phone as its face. No PDF motifs.

Coordinate convention:
- Front faces ``-Y``, back is ``+Y``, viewer's left is ``-X``, up is ``+Z``.
- Positive X rotation pitches the front downward (driving lean).
- Negative X rotation tilts the front upward (looking warmly at camera).
- Positive Z rotation yaws the front toward ``+X`` (screen right).
"""

from __future__ import annotations

import math

import bpy

from scene_common import (
    arc_tube,
    capsule,
    ellipsoid,
    ensure_collection,
    make_empty,
    rounded_box,
    rounded_cylinder,
    rounded_polygon_slab,
    rounded_slab,
    tube_along_points,
)

ROVER_POSES: tuple[str, ...] = (
    "waiting",
    "driving",
    "turning",
    "held",
    "estop",
    "disconnected",
)


def _add_wheel(
    side: int,
    mats: dict[str, bpy.types.Material],
    col: bpy.types.Collection,
    parent: bpy.types.Object,
) -> None:
    """Build one chunky differential-drive wheel (rubber tire, red hub, bolt dot)."""
    tag = "L" if side < 0 else "R"
    wx = side * 0.56
    wy = -0.02
    wz = -0.46

    # Axle collar bridging chassis to tire.
    rounded_cylinder(
        f"Wheel_Axle_{tag}",
        radius=0.09,
        depth=0.14,
        bevel=0.02,
        segs=28,
        bevel_segs=3,
        axis="X",
        mat=mats["obsidian"],
        col=col,
        location=(side * 0.46, wy, wz),
        parent=parent,
    )
    # Chunky matte-satin rubber tire.
    rounded_cylinder(
        f"Wheel_Tire_{tag}",
        radius=0.30,
        depth=0.20,
        bevel=0.065,
        segs=48,
        bevel_segs=5,
        axis="X",
        mat=mats["obsidian"],
        col=col,
        location=(wx, wy, wz),
        parent=parent,
    )
    # Dark red recessed rim lip.
    rounded_cylinder(
        f"Wheel_Rim_{tag}",
        radius=0.195,
        depth=0.22,
        bevel=0.032,
        segs=40,
        bevel_segs=4,
        axis="X",
        mat=mats["red_dark"],
        col=col,
        location=(wx + side * 0.004, wy, wz),
        parent=parent,
    )
    # Bright red outer hub cap.
    rounded_cylinder(
        f"Wheel_Hub_{tag}",
        radius=0.132,
        depth=0.075,
        bevel=0.024,
        segs=36,
        bevel_segs=4,
        axis="X",
        mat=mats["red"],
        col=col,
        location=(wx + side * 0.095, wy, wz),
        parent=parent,
    )
    # Cream center axle nut dot.
    ellipsoid(
        f"Wheel_Bolt_{tag}",
        radii=(0.032, 0.044, 0.044),
        mat=mats["cream"],
        col=col,
        u_segments=20,
        v_segments=14,
        location=(wx + side * 0.132, wy, wz),
        parent=parent,
    )


def _add_arm(
    side: int,
    pose: str,
    mats: dict[str, bpy.types.Material],
    col: bpy.types.Collection,
    parent: bpy.types.Object,
) -> None:
    """Add plump obsidian tube arms with cream sphere mitten hands."""
    tag = "L" if side < 0 else "R"
    sx = float(side)

    if pose == "driving":
        pts = [(sx * 0.44, -0.02, -0.25), (sx * 0.66, 0.08, -0.17), (sx * 0.72, 0.24, -0.09)]
    elif pose == "turning" and side > 0:
        pts = [(sx * 0.44, -0.04, -0.24), (sx * 0.64, -0.12, -0.16), (sx * 0.73, -0.22, -0.08)]
    elif pose == "held" and side > 0:
        pts = [(sx * 0.44, -0.03, -0.24), (sx * 0.66, -0.08, -0.10), (sx * 0.72, -0.18, 0.09)]
    elif pose == "estop":
        pts = [(sx * 0.44, -0.02, -0.24), (sx * 0.67, -0.05, -0.11), (sx * 0.69, -0.18, 0.07)]
    elif pose == "disconnected":
        pts = [(sx * 0.44, 0.00, -0.26), (sx * 0.60, 0.02, -0.34), (sx * 0.64, -0.06, -0.44)]
    else:
        # Relaxed playful curve forward (inspired by design/site/idle.webp).
        pts = [(sx * 0.44, -0.02, -0.25), (sx * 0.66, -0.06, -0.19), (sx * 0.61, -0.22, -0.12)]

    tube_along_points(
        f"Arm_{tag}",
        pts,
        0.048,
        mats["obsidian"],
        col,
        radial_segs=18,
        cap_rings=4,
        smooth_steps=8,
        parent=parent,
    )
    hand_pos = pts[-1]
    ellipsoid(
        f"Hand_{tag}",
        radii=(0.072, 0.068, 0.068),
        mat=mats["cream"],
        col=col,
        u_segments=24,
        v_segments=16,
        location=hand_pos,
        parent=parent,
    )


def _add_face_features(
    pose: str,
    mats: dict[str, bpy.types.Material],
    col: bpy.types.Collection,
    head_pivot: bpy.types.Object,
) -> None:
    """Populate the phone screen face for each rover state."""
    face_y = -0.112
    eye_dx = 0.175
    eye_z = 0.042
    eye_shift_x = 0.045 if pose == "turning" else 0.0

    # Blush cheeks (softer/smaller on dark disconnected screen).
    blush_mat = mats["cream_soft"] if pose == "disconnected" else mats["blush"]
    blush_scale = (0.056, 0.014, 0.030) if pose == "disconnected" else (0.072, 0.018, 0.042)
    for side in (-1, 1):
        ellipsoid(
            f"Cheek_{'L' if side < 0 else 'R'}",
            radii=blush_scale,
            mat=blush_mat,
            col=col,
            u_segments=24,
            v_segments=14,
            location=(side * 0.258 + eye_shift_x * 0.4, face_y, -0.062),
            parent=head_pivot,
        )

    if pose == "disconnected":
        # Sleepy closed downward eyelids contrasting crisply against #1F2A44 screen.
        for side in (-1, 1):
            arc_tube(
                f"Eye_Closed_{'L' if side < 0 else 'R'}",
                center=(side * eye_dx, face_y - 0.008, 0.055),
                radius=0.072,
                start_deg=205.0,
                end_deg=335.0,
                tube_r=0.020,
                mat=mats["cream"],
                col=col,
                steps=16,
                radial_segs=14,
                plane="XZ",
                parent=head_pivot,
            )
        # Gentle flat sleepy mouth.
        tube_along_points(
            "Mouth_Sleepy",
            [(-0.072, face_y - 0.008, -0.072), (0.0, face_y - 0.010, -0.066), (0.072, face_y - 0.008, -0.072)],
            0.017,
            mats["cream_soft"],
            col,
            radial_segs=12,
            smooth_steps=6,
            parent=head_pivot,
        )
        return

    # Expressive glossy black eyes with upper-left + tiny lower-right catchlights.
    eye_rx, eye_ry, eye_rz = 0.082, 0.036, 0.105
    if pose == "estop":
        eye_rx, eye_rz = 0.094, 0.118
    elif pose == "held":
        eye_rx, eye_rz = 0.088, 0.110
    elif pose == "driving":
        eye_rz = 0.096

    for side in (-1, 1):
        ex = side * eye_dx + eye_shift_x
        tag = "L" if side < 0 else "R"
        ellipsoid(
            f"Eye_{tag}",
            radii=(eye_rx, eye_ry, eye_rz),
            mat=mats["eye_gloss"],
            col=col,
            u_segments=28,
            v_segments=18,
            location=(ex, face_y, eye_z),
            parent=head_pivot,
        )
        # Primary upper-left sparkle catchlight.
        ellipsoid(
            f"Catch_Big_{tag}",
            radii=(0.028, 0.012, 0.030),
            mat=mats["white_catchlight"],
            col=col,
            u_segments=18,
            v_segments=12,
            location=(ex - 0.026, face_y - 0.032, eye_z + 0.036),
            parent=head_pivot,
        )
        # Secondary tiny lower-right sparkle catchlight.
        ellipsoid(
            f"Catch_Small_{tag}",
            radii=(0.013, 0.008, 0.013),
            mat=mats["white_catchlight"],
            col=col,
            u_segments=14,
            v_segments=10,
            location=(ex + 0.024, face_y - 0.031, eye_z - 0.038),
            parent=head_pivot,
        )

    # Eyebrows matched to emotional state.
    if pose == "estop":
        # High alarmed angled brows.
        for side in (-1, 1):
            bx = side * eye_dx
            pts = [
                (bx - side * 0.068, face_y - 0.006, 0.212),
                (bx + side * 0.068, face_y - 0.006, 0.168),
            ]
            tube_along_points(f"Brow_{'L' if side < 0 else 'R'}", pts, 0.019, mats["obsidian"], col, radial_segs=12, parent=head_pivot)
    elif pose == "held":
        # Cautious flat slightly raised brows.
        for side in (-1, 1):
            bx = side * eye_dx
            pts = [
                (bx - 0.072, face_y - 0.006, 0.184),
                (bx, face_y - 0.008, 0.194),
                (bx + 0.072, face_y - 0.006, 0.184),
            ]
            tube_along_points(f"Brow_{'L' if side < 0 else 'R'}", pts, 0.018, mats["obsidian"], col, radial_segs=12, smooth_steps=5, parent=head_pivot)
    elif pose == "driving":
        # Focused eager brows dipping gently inward.
        for side in (-1, 1):
            bx = side * eye_dx
            pts = [
                (bx - side * 0.072, face_y - 0.006, 0.164),
                (bx + side * 0.068, face_y - 0.006, 0.194),
            ]
            tube_along_points(f"Brow_{'L' if side < 0 else 'R'}", pts, 0.019, mats["obsidian"], col, radial_segs=12, parent=head_pivot)
    else:
        # Relaxed cheerful arched brows (waiting / turning).
        for side in (-1, 1):
            bx = side * eye_dx + eye_shift_x * 0.65
            lift = 0.018 if (pose == "turning" and side > 0) else 0.0
            pts = [
                (bx - 0.072, face_y - 0.006, 0.172 + lift),
                (bx, face_y - 0.008, 0.198 + lift),
                (bx + 0.072, face_y - 0.006, 0.176 + lift),
            ]
            tube_along_points(f"Brow_{'L' if side < 0 else 'R'}", pts, 0.018, mats["obsidian"], col, radial_segs=12, smooth_steps=6, parent=head_pivot)

    # Mouth expression.
    if pose == "estop":
        # Startled open O mouth ring.
        arc_tube(
            "Mouth_O",
            center=(0.0, face_y - 0.010, -0.095),
            radius=0.056,
            start_deg=0.0,
            end_deg=355.0,
            tube_r=0.022,
            mat=mats["obsidian"],
            col=col,
            steps=24,
            radial_segs=14,
            plane="XZ",
            parent=head_pivot,
        )
    elif pose == "held":
        # Flat cautious line mouth.
        tube_along_points(
            "Mouth_Flat",
            [(-0.088, face_y - 0.010, -0.088), (0.088, face_y - 0.010, -0.088)],
            0.022,
            mats["obsidian"],
            col,
            radial_segs=14,
            parent=head_pivot,
        )
    elif pose == "turning":
        # Playful crooked sideways grin.
        pts = [
            (-0.070 + eye_shift_x * 0.3, face_y - 0.010, -0.076),
            (0.010 + eye_shift_x * 0.3, face_y - 0.012, -0.106),
            (0.098 + eye_shift_x * 0.3, face_y - 0.010, -0.062),
        ]
        tube_along_points("Mouth_Grin", pts, 0.022, mats["obsidian"], col, radial_segs=14, smooth_steps=8, parent=head_pivot)
    elif pose == "driving":
        # Confident cheerful smile.
        arc_tube(
            "Mouth_Drive",
            center=(0.0, face_y - 0.010, -0.032),
            radius=0.088,
            start_deg=218.0,
            end_deg=322.0,
            tube_r=0.022,
            mat=mats["obsidian"],
            col=col,
            steps=18,
            radial_segs=14,
            plane="XZ",
            parent=head_pivot,
        )
    else:
        # Warm relaxed clay smile (waiting).
        arc_tube(
            "Mouth_Smile",
            center=(0.0, face_y - 0.010, -0.024),
            radius=0.098,
            start_deg=214.0,
            end_deg=326.0,
            tube_r=0.023,
            mat=mats["obsidian"],
            col=col,
            steps=20,
            radial_segs=14,
            plane="XZ",
            parent=head_pivot,
        )


def _add_pose_accents(
    pose: str,
    mats: dict[str, bpy.types.Material],
    col: bpy.types.Collection,
    rover_root: bpy.types.Object,
) -> None:
    """Add compact silhouette accents unique to each rover pose."""
    if pose == "driving":
        # Two soft cream speed puff discs trailing behind the chassis.
        ellipsoid(
            "Puff_Big",
            radii=(0.14, 0.14, 0.115),
            mat=mats["cream_soft"],
            col=col,
            u_segments=22,
            v_segments=14,
            location=(-0.38, 0.62, -0.58),
            parent=rover_root,
        )
        ellipsoid(
            "Puff_Small",
            radii=(0.095, 0.095, 0.085),
            mat=mats["cream"],
            col=col,
            u_segments=20,
            v_segments=12,
            location=(0.24, 0.72, -0.49),
            parent=rover_root,
        )

    elif pose == "turning":
        # Floating red curved turn-direction clay arrow looping near the base front.
        arc_tube(
            "Turn_Arc",
            center=(0.0, 0.0, -0.60),
            radius=0.80,
            start_deg=-138.0,
            end_deg=-42.0,
            tube_r=0.044,
            mat=mats["red"],
            col=col,
            steps=24,
            radial_segs=16,
            plane="XY",
            parent=rover_root,
        )
        # Arrowhead pointing along tangent at end_deg = -42 deg.
        end_ang = math.radians(-42.0)
        ax = 0.80 * math.cos(end_ang)
        ay = 0.80 * math.sin(end_ang)
        rounded_polygon_slab(
            "Turn_ArrowHead",
            sides=3,
            outer_r=0.115,
            depth=0.095,
            corner_r=0.024,
            bevel=0.022,
            phase_deg=18.0,
            mat=mats["red"],
            col=col,
            location=(ax, ay, -0.60),
            rotation=(math.pi * 0.5, 0.0, end_ang + math.pi * 0.5),
            parent=rover_root,
        )

    elif pose == "held":
        # Floating white/cream pause slab with obsidian bars near raised right hand.
        badge = make_empty("Pause_Badge", col, location=(0.74, -0.30, 0.28), rotation=(-0.10, -0.06, -0.18), parent=rover_root)
        rounded_slab(
            "Pause_Slab",
            width=0.34,
            height=0.34,
            depth=0.09,
            corner_r=0.085,
            bevel=0.022,
            mat=mats["cream"],
            col=col,
            parent=badge,
        )
        for bx in (-0.062, 0.062):
            capsule(
                f"Pause_Bar_{'L' if bx < 0 else 'R'}",
                radius=0.032,
                total_length=0.175,
                segs=20,
                cap_rings=6,
                axis="Z",
                mat=mats["obsidian"],
                col=col,
                location=(bx, -0.055, 0.0),
                parent=badge,
            )

    elif pose == "estop":
        # Three floating red alert rays fanning around the glowing antenna beacon.
        for idx, ang_deg in enumerate((-48.0, 0.0, 48.0)):
            ang = math.radians(ang_deg)
            rx = 0.21 * math.sin(ang)
            rz = 0.78 + 0.14 * math.cos(ang)
            capsule(
                f"Alert_Ray_{idx}",
                radius=0.028,
                total_length=0.14,
                segs=16,
                cap_rings=5,
                axis="Z",
                mat=mats["red_beacon"],
                col=col,
                location=(rx, -0.02, rz),
                rotation=(0.0, ang, 0.0),
                parent=rover_root,
            )

    elif pose == "disconnected":
        # Floating cream offline badge with dark slashed signal arc beside the antenna.
        badge = make_empty("Offline_Badge", col, location=(0.68, -0.22, 0.36), rotation=(-0.08, 0.08, -0.16), parent=rover_root)
        rounded_slab(
            "Offline_Slab",
            width=0.34,
            height=0.34,
            depth=0.09,
            corner_r=0.09,
            bevel=0.022,
            mat=mats["cream"],
            col=col,
            parent=badge,
        )
        arc_tube(
            "Offline_Wave",
            center=(0.0, -0.058, -0.055),
            radius=0.105,
            start_deg=42.0,
            end_deg=138.0,
            tube_r=0.022,
            mat=mats["obsidian"],
            col=col,
            steps=14,
            radial_segs=12,
            plane="XZ",
            parent=badge,
        )
        ellipsoid(
            "Offline_Dot",
            radii=(0.028, 0.022, 0.028),
            mat=mats["screen_dark"],
            col=col,
            u_segments=16,
            v_segments=12,
            location=(0.0, -0.058, -0.055),
            parent=badge,
        )
        capsule(
            "Offline_Slash",
            radius=0.022,
            total_length=0.27,
            segs=16,
            cap_rings=5,
            axis="Z",
            mat=mats["red_dark"],
            col=col,
            location=(0.0, -0.072, 0.0),
            rotation=(0.0, 0.78, 0.0),
            parent=badge,
        )


def build_rover(pose: str, mats: dict[str, bpy.types.Material]) -> bpy.types.Collection:
    """Build the clay rover character in one of the 6 named poses."""
    if pose not in ROVER_POSES:
        raise ValueError(f"Unknown rover pose {pose!r}; expected one of {ROVER_POSES}")

    col = ensure_collection(f"Asset_rover_{pose}")

    # Whole-rover root stance transform per pose.
    root_loc = (0.0, 0.0, 0.0)
    root_rot = (0.0, 0.0, 0.0)
    head_rot = (-0.14, 0.0, 0.0)   # default tilts phone face gently upward toward camera

    if pose == "waiting":
        head_rot = (-0.14, 0.05, 0.0)
    elif pose == "driving":
        root_rot = (0.14, 0.0, 0.0)     # eager +8 deg forward pitch
        head_rot = (-0.22, 0.0, 0.0)    # head lifts slightly to look ahead
    elif pose == "turning":
        root_rot = (0.0, 0.0, 0.34)     # yawed ~20 deg right
        head_rot = (-0.13, 0.14, 0.10)  # curious tilt into the turn
    elif pose == "held":
        root_rot = (0.0, 0.0, 0.0)
        head_rot = (-0.12, 0.0, 0.0)
    elif pose == "estop":
        root_loc = (0.0, 0.04, -0.035)  # slight surprised squat back
        root_rot = (-0.09, 0.0, 0.0)
        head_rot = (-0.09, 0.0, 0.0)
    elif pose == "disconnected":
        root_loc = (0.0, 0.0, -0.015)
        head_rot = (0.08, -0.08, 0.0)   # sleepy slight droop

    rover_root = make_empty("RoverRoot", col, location=root_loc, rotation=root_rot)

    # 1) Rounded cream chassis + subtle cream_soft lower bumper trim.
    rounded_box(
        "Chassis_Body",
        size=(0.94, 0.72, 0.44),
        radius=0.14,
        segments=5,
        mat=mats["cream"],
        col=col,
        location=(0.0, 0.04, -0.36),
        parent=rover_root,
    )
    rounded_box(
        "Chassis_Trim",
        size=(0.90, 0.68, 0.12),
        radius=0.055,
        segments=4,
        mat=mats["cream_soft"],
        col=col,
        location=(0.0, 0.04, -0.53),
        parent=rover_root,
    )

    # Chest badge: subtle dark/red accent in normal states; bold raised STOP octagon in E-STOP.
    if pose == "estop":
        stop_badge = make_empty("Estop_ChestBadge", col, location=(0.0, -0.355, -0.36), parent=rover_root)
        rounded_polygon_slab(
            "Estop_Octagon",
            sides=8,
            outer_r=0.235,
            depth=0.10,
            corner_r=0.04,
            bevel=0.025,
            phase_deg=22.5,
            mat=mats["red"],
            col=col,
            parent=stop_badge,
        )
        rounded_slab(
            "Estop_Square",
            width=0.18,
            height=0.18,
            depth=0.06,
            corner_r=0.032,
            bevel=0.015,
            mat=mats["cream"],
            col=col,
            location=(0.0, -0.048, 0.0),
            parent=stop_badge,
        )
    else:
        rounded_slab(
            "Chest_Plate",
            width=0.28,
            height=0.13,
            depth=0.08,
            corner_r=0.06,
            bevel=0.022,
            mat=mats["obsidian"] if pose == "disconnected" else mats["red"],
            col=col,
            location=(0.0, -0.325, -0.355),
            parent=rover_root,
        )
        ellipsoid(
            "Chest_Dot",
            radii=(0.038, 0.022, 0.038),
            mat=mats["cream_soft"] if pose == "disconnected" else mats["cream"],
            col=col,
            u_segments=18,
            v_segments=12,
            location=(0.0, -0.368, -0.355),
            parent=rover_root,
        )

    # 2) Differential-drive wheels + rear stabilizer caster ball.
    _add_wheel(-1, mats, col, rover_root)
    _add_wheel(1, mats, col, rover_root)
    capsule(
        "Caster_Strut",
        radius=0.045,
        total_length=0.20,
        axis="Z",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.36, -0.56),
        parent=rover_root,
    )
    ellipsoid(
        "Caster_Ball",
        radii=(0.11, 0.11, 0.11),
        mat=mats["obsidian"],
        col=col,
        u_segments=26,
        v_segments=18,
        location=(0.0, 0.38, -0.65),
        parent=rover_root,
    )

    # 3) Side tube arms + cream mitten hands.
    _add_arm(-1, pose, mats, col, rover_root)
    _add_arm(1, pose, mats, col, rover_root)

    # 4) Neck column connecting chassis to tilted phone head.
    capsule(
        "Neck_Column",
        radius=0.095,
        total_length=0.30,
        axis="Z",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.0, -0.09),
        parent=rover_root,
    )

    # 5) Phone-as-face head assembly.
    head_pivot = make_empty("HeadPivot", col, location=(0.0, -0.02, 0.25), rotation=head_rot, parent=rover_root)

    rounded_slab(
        "Phone_Bezel",
        width=0.92,
        height=0.68,
        depth=0.19,
        corner_r=0.16,
        bevel=0.046,
        mat=mats["obsidian"],
        col=col,
        parent=head_pivot,
    )
    # Side power button nub (phone silhouette detail).
    capsule(
        "Phone_Button",
        radius=0.024,
        total_length=0.13,
        axis="Z",
        mat=mats["red_dark"] if pose == "disconnected" else mats["red"],
        col=col,
        location=(0.468, 0.0, 0.08),
        parent=head_pivot,
    )
    # Tiny top speaker slot pill.
    capsule(
        "Phone_Speaker",
        radius=0.015,
        total_length=0.14,
        axis="X",
        mat=mats["cream_soft"],
        col=col,
        location=(0.0, -0.096, 0.292),
        parent=head_pivot,
    )
    # Screen surface (dark sleepy blue-slate when disconnected, bright warm cream otherwise).
    rounded_slab(
        "Phone_Screen",
        width=0.77,
        height=0.54,
        depth=0.055,
        corner_r=0.115,
        bevel=0.018,
        mat=mats["screen_dark"] if pose == "disconnected" else mats["cream"],
        col=col,
        location=(0.0, -0.082, -0.006),
        parent=head_pivot,
    )

    _add_face_features(pose, mats, col, head_pivot)

    # 6) Top antenna + glowing/muted clay ball tip.
    rounded_cylinder(
        "Antenna_Base",
        radius=0.078,
        depth=0.07,
        bevel=0.02,
        segs=28,
        axis="Z",
        mat=mats["obsidian"],
        col=col,
        location=(0.0, 0.0, 0.34),
        parent=head_pivot,
    )
    if pose == "disconnected":
        # Drooping bent antenna.
        ant_pts = [(0.0, 0.0, 0.36), (0.04, 0.01, 0.49), (0.20, 0.02, 0.54), (0.31, 0.02, 0.46)]
        tip_mat = mats["red_dark"]
    elif pose == "estop":
        ant_pts = [(0.0, 0.0, 0.36), (0.0, 0.0, 0.55)]
        tip_mat = mats["red_beacon"]
    else:
        tilt_x = -0.05 if pose == "turning" else 0.02
        ant_pts = [(0.0, 0.0, 0.36), (tilt_x, 0.02, 0.47), (tilt_x * 1.4, 0.03, 0.56)]
        tip_mat = mats["red"]

    tube_along_points(
        "Antenna_Stem",
        ant_pts,
        [0.032, 0.022],
        mats["obsidian"],
        col,
        radial_segs=16,
        cap_rings=4,
        smooth_steps=6,
        parent=head_pivot,
    )
    ellipsoid(
        "Antenna_Tip",
        radii=(0.092, 0.092, 0.092),
        mat=tip_mat,
        col=col,
        u_segments=28,
        v_segments=18,
        location=ant_pts[-1],
        parent=head_pivot,
    )

    # 7) Pose-specific storytelling accents.
    _add_pose_accents(pose, mats, col, rover_root)

    bpy.context.view_layer.update()
    return col
