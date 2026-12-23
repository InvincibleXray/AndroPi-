# Rust (`robobrain`)

Rover ke dimaag ka hisaab Rust mein. Do hisse:

| Kotlin se darwaza | Rust file | Kya karta hai |
|---|---|---|
| `vision/NativeVision.kt` | `picture.rs`, `track.rs` | corners, grain, smoothing, chhoti tasveer, points follow karna |
| `rust/NativeBrain.kt` | `plan.rs` | poora raasta (A*) aur "jahan tak dikha wahan tak" |
| | `ways.rs` | agle kuch decimetre ki disha (`WayChooser`) |
| | `map.rs` | ek tasveer ko naksha mein daalna, rukawat ke "aar-paar dikhna" ginna |
| | `locate.rs` | farsh se chaal, nayi pose, landmarks, relocalization, tilt |

- Har function Kotlin wale ke **barabar** number deta hai. Kotlin wala code hataya nahi gaya hai.
- **Rust kuch yaad nahi rakhta.** Naksha, rukawatein, landmarks Kotlin mein hain; har call mein sab diya jaata hai. Isliye drive ke beech bhi Kotlin turant sambhal sakta hai (library mana kare, panic ho, ya koi value NaN ho).
- App pehli tasveer par khud dono ko ek hi banawati kaam par chalakar milati hai. Zara sa bhi farak ho, ya library na ho, to Kotlin hi chalta hai. Logcat tags: `NativeVision`, `NativeBrain`.
- **Kotlin mein hi hain:** `NavigationSafetyGate`, `CommandArbiter`, watchdog, `PathValidator` (Rust ke raaste ko alag se jaanchta hai), state machine, UI, sensors, network.
- Sirf `arm64-v8a` ke liye banta hai. 32-bit phone (jaise Redmi 6A) par Kotlin chalta hai.
- Kotlin ka koi hisaab badlo to Rust wala bhi badlo; warna test aur app ki jaanch farak pakad legi aur Rust band ho jaayega.

## Banana

```powershell
powershell -ExecutionPolicy Bypass -File rust\build.ps1
```

Phir hamesha ki tarah `gradlew assembleDebug`. `rust/jniLibs/` git mein nahi jaata, isliye GitHub par bana APK abhi Kotlin wala hai.

## Test

`NativeVisionTest` aur `NativeBrainTest` ko PC wali library ka path chahiye, warna test skip hote hain. `NativeBrainReplayTest` ko recorded drives ka folder bhi chahiye (`ANDROPI_SIM_REPLAY`).

```powershell
$env:ROBOBRAIN_LIBRARY = "$env:LOCALAPPDATA\RoboBrainBuild\rust-target\x86_64-pc-windows-gnu\release\robobrain.dll"; .\gradlew testDebugUnitTest --tests "*Native*Test*"
```
