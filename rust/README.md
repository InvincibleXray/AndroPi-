# Rust (`robobrain`)

Rover ke dimaag ka hisaab Rust mein. Do hisse:

| Kotlin se darwaza | Rust file | Kya karta hai |
|---|---|---|
| `vision/NativeVision.kt` | `picture.rs`, `track.rs` | corners, grain, smoothing, chhoti tasveer, tasveer kitni saaf hai (visibility), points follow karna |
| `rust/NativeBrain.kt` | `plan.rs` | poora raasta (A*) aur "jahan tak dikha wahan tak" |
| | `ways.rs` | agle kuch decimetre ki disha (`WayChooser`) |
| | `map.rs` | ek tasveer ko naksha mein daalna, rukawat ke "aar-paar dikhna" ginna |
| | `locate.rs` | farsh se chaal, nayi pose, landmarks, relocalization, tilt |
| `rust/NativeMemory.kt` | `memory.rs` | rukawaton ki yaad (`ObstacleMemory`) |
| `rust/NativeSplit.kt` | `split.rs` | farsh aur cheez alag karna (`splitFloor`, `Expansion`), poori tasveer ek call mein |
| `rust/NativeDecide.kt` | `decide.rs` | kab mudna, rukna, peeche hatna (`BackingOff`, `BlindStarts`, `RefusedWays`, `SteerInSteps`, `DifferentialDriveController`, `HoldStill`, `LosingSight`) |
| `rust/NativeDecide.kt` | `turns.rs` | chhote kadmon mein mudna (`TurnSteps`) aur raaste ke liye idhar-udhar dekhna (`LookAround`); naksha Kotlin mein hai, to Rust "raasta kis taraf" aur "wahan jagah hai?" poochh kar dobara bulaya jaata hai |
| `rust/NativeGate.kt` | `gate.rs` | `NavigationSafetyGate`, `CommandArbiter`, `BodyRoom`: **sirf doosri raay** |

- Har function Kotlin wale ke **barabar** number deta hai. Kotlin wala code hataya nahi gaya hai.
- **Rust sirf rukawaton ki yaad rakhta hai** (`memory.rs`); mana kare to poori yaad Kotlin mein wapas aati hai aur `clear()` tak wahin rehti hai. Naksha aur landmarks Kotlin mein hain; har call mein sab diya jaata hai. Isliye drive ke beech bhi Kotlin turant sambhal sakta hai (library mana kare, panic ho, ya koi value NaN ho).
- App pehli tasveer par khud dono ko ek hi banawati kaam par chalakar milati hai, apne alag thread par (`rust/RustComparison.kt`); tab tak Kotlin chalta hai, taaki 1-2 s ki jaanch kabhi navigation loop ko na roke. Zara sa bhi farak ho, ya library na ho, to Kotlin hi chalta hai. Logcat tags: `NativeVision`, `NativeBrain`, `NativeSplit`, `NativeMemory`, `NativeDecide`, `NativeGate`.
- **Safety gate aur arbiter:** faisla hamesha Kotlin karta hai. Rust alag se wahi hisaab karta hai aur use sirf zyada sakht bana sakta hai: jawab alag aaye to robot us pal khada rehta hai (ya Kotlin ka zyada sakht hukm chalta hai) aur Rust gate ke liye app dobara khulne tak band. E-STOP aur toota link Rust ka intezaar nahi karte. Jawab na aaye ya bekaar ho to Kotlin akela; 50 ms se der ho to us pal khada.
- **Kotlin mein hi hain:** watchdog, `PathValidator` (Rust ke raaste ko alag se jaanchta hai), state machine, UI, sensors, network, E-STOP lagana aur kholna.
- **Naap kar Rust mein nahi le gaye** (Redmi, asli camera, simpleperf, 2026-12-23): YOLO ke aage-peeche ke loops app ke kul kaam ka ~5 % hain; bachat ek core ka ~2 % hoti. Sabse bada hissa screen (~28 %) hai, wo Rust ka kaam nahi.
- Sirf `arm64-v8a` ke liye banta hai. 32-bit phone (jaise Redmi 6A) par Kotlin chalta hai.
- Kotlin ka koi hisaab badlo to Rust wala bhi badlo; warna test aur app ki jaanch farak pakad legi aur Rust band ho jaayega.

## Banana

```powershell
powershell -ExecutionPolicy Bypass -File rust\build.ps1
```

Phir hamesha ki tarah `gradlew assembleDebug`. `rust/jniLibs/` git mein nahi jaata. GitHub khud `rust/build.sh` se library banata hai, Rust ke test chalata hai, aur build **fail** karta hai agar APK mein library na ho ya Rust-Kotlin milaan wale test chhoot jaayein (`rust/check_tests.py`). Linux par bhi yahi script.

## Test

`Native*Test` (`Vision`, `Brain`, `Split`, `Memory`, `Decide`, `Gate`) ko PC wali library ka path chahiye, warna test skip hote hain. `NativeBrainReplayTest` ko recorded drives ka folder bhi chahiye (`ANDROPI_SIM_REPLAY`).

```powershell
$env:ROBOBRAIN_LIBRARY = "$env:LOCALAPPDATA\RoboBrainBuild\rust-target\x86_64-pc-windows-gnu\release\robobrain.dll"; .\gradlew testDebugUnitTest --tests "*Native*Test*"
```
