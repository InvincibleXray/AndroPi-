"""Headless batch renderer for all 16 :remote clay assets (6 rover poses + 10 icons).

Usage (Blender 5.2+ / 5.3):
    blender -b --factory-startup --python-exit-code 1 -P remote/art/render_all.py -- \\
        --out remote/art/out --preset final

Optional flags:
    --only rover_waiting,icon_start   Render only a comma-separated subset.
    --size 512                       PNG render size before 256x256 WebP downsample.
    --keep-png                       Keep intermediate 512x512 RGBA PNG files.
    --save-blend                     Save <out>/<asset>.blend beside each render.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import bpy

# Ensure sibling modules resolve regardless of cwd.
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from build_icons import ICON_NAMES, build_icon
from build_rover import ROVER_POSES, build_rover
from scene_common import (
    STUDIO_CAM_DIST,
    STUDIO_CAM_LENS_MM,
    configure_render,
    make_clay_materials,
    measure_collection,
    reset_scene,
    save_webp_256,
    setup_studio,
)


def _all_targets() -> list[tuple[str, str, str]]:
    """Return ordered list of ``(asset_filename_stem, category, key)`` tuples."""
    items: list[tuple[str, str, str]] = []
    for pose in ROVER_POSES:
        items.append((f"rover_{pose}", "rover", pose))
    for icon in ICON_NAMES:
        items.append((f"icon_{icon}", "icon", icon))
    return items


def _parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description="Render :remote clay mascot poses and icons.")
    parser.add_argument("--out", default="remote/art/out", help="Output directory for WebP/PNG/blend files.")
    parser.add_argument("--preset", choices=("preview", "final"), default="final", help="Cycles render quality preset.")
    parser.add_argument("--only", default="", help="Optional comma-separated asset stems (e.g. rover_waiting,icon_start).")
    parser.add_argument("--size", type=int, default=512, help="Square PNG render resolution before 256x256 WebP resize.")
    parser.add_argument("--keep-png", action="store_true", help="Keep intermediate RGBA PNG after WebP conversion.")
    parser.add_argument("--save-blend", action="store_true", help="Save a .blend scene file for each asset.")
    return parser.parse_args(argv)


def main() -> None:
    args = _parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    all_targets = _all_targets()
    valid_names = {stem for stem, _, _ in all_targets}
    if args.only.strip():
        requested = [tok.strip() for tok in args.only.split(",") if tok.strip()]
        unknown = [tok for tok in requested if tok not in valid_names]
        if unknown:
            raise ValueError(f"Unknown --only asset(s): {unknown}. Valid names: {sorted(valid_names)}")
        targets = [entry for entry in all_targets if entry[0] in set(requested)]
    else:
        targets = all_targets

    summary: dict[str, object] = {
        "preset": args.preset,
        "render_size": args.size,
        "camera_distance": STUDIO_CAM_DIST,
        "camera_lens_mm": STUDIO_CAM_LENS_MM,
        "output_dir": str(out_dir),
        "assets": [],
    }
    asset_reports: list[dict[str, object]] = []

    for stem, category, key in targets:
        scene = reset_scene()
        mats = make_clay_materials()

        if category == "rover":
            asset_col = build_rover(key, mats)
        else:
            asset_col = build_icon(key, mats)

        setup_studio(scene, target_center=(0.0, 0.0, 0.0), cam_dist=STUDIO_CAM_DIST, lens_mm=STUDIO_CAM_LENS_MM)
        render_info = configure_render(scene, preset=args.preset, size=args.size)
        stats = measure_collection(asset_col)

        png_path = out_dir / f"{stem}.png"
        webp_path = out_dir / f"{stem}.webp"
        scene.render.filepath = str(png_path.resolve())

        blend_path_str: str | None = None
        if args.save_blend:
            blend_path = out_dir / f"{stem}.blend"
            bpy.ops.wm.save_as_mainfile(filepath=str(blend_path.resolve()), copy=True)
            blend_path_str = str(blend_path)

        bpy.ops.render.render(write_still=True)

        png_bytes = png_path.stat().st_size if png_path.exists() else 0
        if png_bytes <= 0:
            raise RuntimeError(f"Rendered PNG missing or empty: {png_path}")

        converter, webp_bytes = save_webp_256(png_path, webp_path, quality=92)
        if not args.keep_png and converter != "png_only" and webp_bytes and webp_bytes > 0:
            png_path.unlink(missing_ok=True)

        report = {
            "name": stem,
            "category": category,
            "objects": stats["objects"],
            "tris": stats["tris"],
            "dimensions": stats["dimensions"],
            "render": render_info,
            "converter": converter,
            "png_path": str(png_path) if png_path.exists() else None,
            "png_bytes": png_path.stat().st_size if png_path.exists() else None,
            "webp_path": str(webp_path) if webp_path.exists() else None,
            "webp_bytes": webp_bytes,
            "blend_path": blend_path_str,
        }
        asset_reports.append(report)
        print(f"[ok] {stem}: tris={stats['tris']} dims={stats['dimensions']} converter={converter} webp_bytes={webp_bytes}")

    summary["assets"] = asset_reports
    print("@@JSON@@" + json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
