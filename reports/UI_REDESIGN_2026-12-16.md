# AndroPi UI redesign — 2026-12-16

**Kisne:** Claude Code · **Request:** "whole UI ko fine tune kardo, bahut messy ho gaya" (user ne poora redesign, sirf landscape, saari screens chuni)
**Design guide:** ui-ux-pro-max skill (robotics control dashboard, dark, dense) + Jetpack Compose rules: Material3 tokens, text kam se kam 12sp, touch target kam se kam 48dp, status sirf rang se nahi (icon + text bhi).

## Pehle kya problem thi
- Text bahut chhota tha: ~200 jagah 6–10sp.
- Har jagah monospace + ALL CAPS, isliye koi hierarchy nahi thi.
- ~200 hardcoded rang (25+ shades). Theme sirf naam ka tha.
- Buttons 34dp ke the (48dp chahiye).
- **Manual mode mein E-STOP button dikhta hi nahi tha** (sirf Autonomous card mein tha).
- Status teen jagah repeat hota tha: top badge, Safety card, bottom bar.
- `AndroPiScreen.kt` ek hi file mein 2022 lines ka tha.

## Ab kya hai
| Cheez | Naya |
|---|---|
| Navigation | Left **navigation rail** (icon + label): Drive · Camera · Sensors · Logs · Settings |
| Status | Upar **ek status strip**: AndroPi naam, Safety chip (E-STOP/Caution par filled), Rover link, Camera, IMU, Position, Server. Start/Stop button bhi yahin |
| **E-STOP** | **Har screen par, har mode mein** top-right par bada laal button. Latch hone par "E-STOP ON · Clear" dikhta hai. Navigator ka E-STOP latch Manual command ko bhi override karta hai (code check kiya: `AutonomousNavigator.kt` line 206) |
| Drive | Map left (60%), controls right. Mode: Manual/Autonomous segmented. Manual: speed Slow/Normal/Fast + 64dp D-pad. Autonomous: "map par tap karke goal" hint, goal/path, "Goal 1.5 m ahead" / "Clear goal". Status 2×2 tiles. "More details" se sheet: Localization, Perception, Free space, Motion |
| Map | Overlay buttons 48dp icon + label (Follow/Origin, Zoom, Camera, Reset). Legend padhne layak |
| Camera | Bada camera view + motion view. Boxes/Grid/Torch toggles 48dp. Fake "HD 720p" label hataya (wo asli resolution nahi tha) |
| Sensors | Left: rover sensors (ON/OFF), ESP32 link, rover readings, recent ESP32 lines. Right: safety check, phone IMU + "Calibrate level", phone battery/GPS. Purana "Future sensors: DISABLED" card hataya (P1 sensor card usko cover karta hai) |
| Settings | Left section list: Rover & camera · Perception · Server (optional) · Advanced · About. Fields mein label + helper text + error, number keyboard. About mein app version |
| Logs | Left filters (search, level, source, hide HTTP repeats, Export & share). Right readable log list |

## Design system (code mein)
- `ui/theme/Color.kt` — semantic tokens (`AppBackground`, `AppSurface`, `AppPrimary`, `AppSuccess`, `AppWarning`, `AppDanger`, `TextPrimary/Secondary/Muted`). TextMuted ab `#94A3B8` hai (contrast 4.5:1 se upar).
- `ui/theme/Type.kt` — Material3 type scale (min 12sp), `AppType.Numeric` sirf numbers ke liye monospace.
- `ui/theme/Dimens.kt` — spacing 4/8/12/16/24, radius, `TouchMin = 48.dp`.
- `ui/components/common/Common.kt` — AppCard, StatusChip (icon + text), MetricRow, MetricTile, Banner, Primary/Secondary/Danger buttons, EStopButton, SegmentedControl, SwitchRow.
- Screens alag files mein: `ui/screens/` (Drive, Camera, Sensors, Settings, Logs, StatusStrip). `AndroPiScreen.kt` ab sirf shell hai (~150 lines).

## Kya nahi badla
ViewModel functions, navigation/safety logic, protocol, controller, map drawing math, camera pipeline. Sirf UI layer badli. Tab enum ke labels badle (Drive/Camera/Sensors/Logs/Settings); enum names same hain.

## Verification (sach)
- `./gradlew testDebugUnitTest assembleDebug` → **481 pass / 0 fail**, build OK.
- Grep checks:
  - UI mein 12sp se chhota koi `fontSize` nahi bacha.
  - Raw `Color(0x…)` sirf `theme/` aur camera canvas drawing mein hai.
  - Emoji/arrow glyphs 0.
- **Phone par abhi test NAHI hua.** Mere paas emulator/phone nahi hai. Layout ka asli check user ke screenshot se hoga.
- APK: `releases/andropi-ui-1/AndroPi-debug.apk` (gitignored).

## Agla step (user)
1. APK install karo (Redmi Note 7 Pro / Mi 11X, landscape).
2. Har tab ka ek screenshot bhejo: Drive (Manual + Autonomous), Camera, Sensors, Logs, Settings.
3. E-STOP dabakar dekho, phir "Clear" karke dekho. Ye sirf rover uthakar (wheels hawa mein) karna hai.
4. Jo jagah kati hui / bhari hui lage, batao. Uske hisaab se fine-tune pass hoga.
