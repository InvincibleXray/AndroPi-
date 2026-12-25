# `:remote` Clay 3D Art Pipeline (`remote/art/`)

Procedural Blender 5.2 / 5.3 Python scripts (plus an optional Bob reference script) that generate all **16** transparent matte-clay assets for the `:remote` Android app: **6 rover state poses** and **10 UI icons**.

Design language: warm soft polymer clay (`#F8EEE6` cream, `#EAD7CD` soft cream, `#E02B2C` red, `#A5191C` dark red, `#1C1513` warm obsidian, `#F29A91` blush, `#E8A88D` peach accent, `#1F2A44` dark sleepy screen), rounded beveled silhouettes, no PDF motifs, and red reserved strictly for STOP / E-STOP (`icon_start` uses obsidian ink on cream).

> Rendered with Blender 5.3 on 2026-12-25 and looked at on day and night backgrounds. The WebP files in `drawable-nodpi` come from `to_webp.py`.

## Output Inventory (16 assets)

Every asset renders at **512 × 512 RGBA PNG** and downsamples to **256 × 256 transparent WebP** (lossy `quality=92`, `method=6`).

| Output Filename | Category | Description | Target Android Resource |
| --- | --- | --- | --- |
| `rover_waiting.webp` | Rover pose | Relaxed upright clay rover, warm upward tilt, bright eyes, smile | `remote/src/main/res/drawable-nodpi/rover_waiting.webp` |
| `rover_driving.webp` | Rover pose | Pitched forward ~8°, focused brows, rear cream speed puffs | `remote/src/main/res/drawable-nodpi/rover_driving.webp` |
| `rover_turning.webp` | Rover pose | Yawed ~20°, tilted phone head, shifted gaze, curved red turn arc | `remote/src/main/res/drawable-nodpi/rover_turning.webp` |
| `rover_held.webp` | Rover pose | Upright cautious wide eyes, flat mouth, floating cream/obsidian pause badge | `remote/src/main/res/drawable-nodpi/rover_held.webp` |
| `rover_estop.webp` | Rover pose | Squatted back, raised red STOP octagon badge on chest, alarmed eyes, O mouth, glowing red beacon + rays | `remote/src/main/res/drawable-nodpi/rover_estop.webp` |
| `rover_disconnected.webp` | Rover pose | Dark `#1F2A44` sleepy screen, closed eyelids, drooping antenna, floating slashed offline badge | `remote/src/main/res/drawable-nodpi/rover_disconnected.webp` |
| `icon_start.webp` | Icon | Rounded cream clay slab with bold **obsidian** play triangle (not red) | `remote/src/main/res/drawable-nodpi/icon_start.webp` |
| `icon_stop.webp` | Icon | Bold rounded red octagon slab with crisp cream center square | `remote/src/main/res/drawable-nodpi/icon_stop.webp` |
| `icon_home.webp` | Icon | Cream house cube, overhanging red pitched roof, chimney, dark door | `remote/src/main/res/drawable-nodpi/icon_home.webp` |
| `icon_manual.webp` | Icon | Cream/obsidian arcade joystick base with red clay ball knob | `remote/src/main/res/drawable-nodpi/icon_manual.webp` |
| `icon_autonomous.webp` | Icon | Cream compass puck, obsidian bezel ring, red/obsidian diamond needle | `remote/src/main/res/drawable-nodpi/icon_autonomous.webp` |
| `icon_camera.webp` | Icon | Cream camera body, obsidian lens barrel, dark glossy lens, catchlights, red shutter button | `remote/src/main/res/drawable-nodpi/icon_camera.webp` |
| `icon_map.webp` | Icon | 3-panel accordion-folded cream map card with peach raised route/bars and red pin | `remote/src/main/res/drawable-nodpi/icon_map.webp` |
| `icon_battery.webp` | Icon | Tilted obsidian/cream battery capsule with terminal cap and 2 red + 1 peach charge bars | `remote/src/main/res/drawable-nodpi/icon_battery.webp` |
| `icon_connection.webp` | Icon | Cream slab with 3 chunky obsidian signal arcs and red bottom dot beacon | `remote/src/main/res/drawable-nodpi/icon_connection.webp` |
| `icon_settings.webp` | Icon | Chunky rounded 8-tooth cream clay gear, obsidian collar, red center cap, cream bolt | `remote/src/main/res/drawable-nodpi/icon_settings.webp` |

## Shared Studio Camera & 3-Point Light Rig

All 16 assets share the **exact same** camera and soft 3-point Cycles Area light rig defined in `scene_common.py`:

- **Target:** `(0.0, 0.0, 0.0)`
- **Camera:** Perspective, `85 mm` focal length, `36 mm` sensor width (`sensor_fit='AUTO'`), `clip_start=0.1`, `clip_end=50.0`
  - Distance: `5.2 m`
  - Azimuth: `+13°` (front-right 3/4 view looking toward origin from `(+X, -Y, +Z)`)
  - Elevation: `+15°`
  - World position: `(+1.13, -4.89, +1.35)` approx. (computed from exact trig in `setup_studio`)
- **Lights (Square Area lights aimed at `(0, 0, 0)`):**
  - `Key_Area`: `(-3.2, -3.4, +3.6)`, size `3.4 m`, `290 W`, warm `#FFF5EC` (screen upper-left soft key)
  - `Fill_Area`: `(+3.8, -3.0, +1.0)`, size `4.6 m`, `85 W`, cool `#EDF3FF` (soft opposite fill)
  - `Rim_Area`: `(+1.6, +3.6, +3.4)`, size `2.6 m`, `180 W`, neutral `#FFFBF7` (rear silhouette rim)
- **World Background:** `#F6EDE6` at strength `0.20` (with `film_transparent = True`, so background alpha stays zero)
- **Color Management:** `display_device = 'sRGB'`, `view_transform = 'Khronos PBR Neutral'`, `look = 'None'`, `exposure = 0.0`, `gamma = 1.0`
- **Engine:** `CYCLES` (auto-selects `OPTIX > CUDA > HIP > METAL > ONEAPI`, else `CPU`), OIDN denoising (`RGB_ALBEDO_NORMAL`) when available
- **Presets:**
  - `preview`: `32 spp`, adaptive threshold `0.05`
  - `final`: `128 spp`, adaptive threshold `0.015`

## Files

- `scene_common.py` — sRGB→linear helper, shared clay PBR materials (no `use_nodes`, Blender 5.x socket names, object-space noise→MapRange roughness breakup), pure `bmesh` builders, studio camera/lights, render presets, measurement, and WebP downsampler.
- `build_rover.py` — builds all 6 rover poses (`rover_waiting` … `rover_disconnected`).
- `build_icons.py` — builds all 10 normalized clay icons (`icon_start` … `icon_settings`).
- `render_all.py` — headless CLI batch entry point emitting `@@JSON@@` metrics.
- `bob/rover_waiting.pipe` — optional Bob reference script for `rover_waiting`.

## Blender 5.2 / 5.3 CLI Commands

Run from the repository root:

**Fast preview of all 16 assets (32 spp):**
```bash
blender -b --factory-startup --python-exit-code 1 -P remote/art/render_all.py -- --out remote/art/out --preset preview
```

**Single-asset preview + inspectable `.blend` + keep 512×512 PNG:**
```bash
blender -b --factory-startup --python-exit-code 1 -P remote/art/render_all.py -- --out remote/art/out --preset preview --only rover_waiting,icon_start --keep-png --save-blend
```

**Final batch render of all 16 assets (128 spp -> 256×256 WebP):**
```bash
blender -b --factory-startup --python-exit-code 1 -P remote/art/render_all.py -- --out remote/art/out --preset final
```

## WebP Conversion Notes

`save_webp_256()` tries converters in order:
1. **Pillow** (`PIL.Image`): resizes 512×512 → 256×256 using `LANCZOS` (premultiplied-alpha when NumPy is importable inside Blender's Python to avoid dark halos around cream edges on peach backgrounds) and saves lossy RGBA WebP (`quality=92, method=6`).
2. **`cwebp` CLI**: if Pillow is absent from Blender's Python, invokes `cwebp -q 92 -alpha_q 100 -m 6 -resize 256 256`.
3. **Graceful fallback**: if neither is available, prints a warning and keeps the 512×512 RGBA PNG without deleting it or crashing.

If Blender's bundled Python lacks Pillow, either install `libwebp` (`cwebp` on `PATH`) or pass `--keep-png` and convert afterward with a Python venv containing Pillow.

## Optional Bob Script (`bob/rover_waiting.pipe`)

`bob/rover_waiting.pipe` is a standalone reference model of the waiting rover written using only primitives listed in `.agents/skills/bob/SKILL.md` and `scenes.md`. Because `bob spec` could **not** be run in the agent environment, validate it first before rendering:

```bash
bob eval remote/art/bob/rover_waiting.pipe
bob eval -q --preview --render remote/art/out/bob_rover_waiting_preview.png remote/art/bob/rover_waiting.pipe
```

Note that `bob/rover_waiting.pipe` does not tilt the phone head as a nested transform group (unverified without `bob spec`); the Blender scripts in `build_rover.py` are the canonical generator for all 16 app assets.

## Items to Double-Check on First Run

1. **Overall brightness:** Adjust `scene.view_settings.exposure` (`-0.2` to `+0.2`) if `#F8EEE6` cream looks slightly too hot or dim under your exact Blender build's `Khronos PBR Neutral`.
2. **Rover framing margin:** Verify `rover_estop` (alert rays) and `rover_driving` (speed puffs) sit comfortably inside the 256×256 frame without clipping; adjust `STUDIO_CAM_DIST` in `scene_common.py` if needed (keeps all 16 assets matched).
3. **`build_rover.py` face offsets:** Confirm eyes, catchlights, brows, cheeks, and mouths sit slightly proud of `Phone_Screen` without z-fighting or floating shadow gaps.
4. **Bob script coordinates:** Run `bob eval` on `bob/rover_waiting.pipe` to confirm `bezel`, `screen`, `chest_badge`, `eye_l/r`, and `antenna_tip` z-positions align cleanly (`z` origins differ slightly because `box(..., z0=...)` starts from bottom while `tube`/`revolve` use raw coordinates).
5. **WebP alpha edges:** Check rendered icons against both light peach (`#EEAB91`) and night (`#12275A`) backgrounds for crisp clean fringes.
6. **Blender 5.2/5.3 API smoke check:** Confirm `cprefs.get_devices()`, `scene.cycles.denoising_input_passes`, `scene.render.image_settings.media_type`, and `ShaderNodeBsdfPrincipled` socket links run cleanly with `--python-exit-code 1`.
