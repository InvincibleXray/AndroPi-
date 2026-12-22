# Rust vision (`robobrain`)

Kamera ki tasveer ke sabse bhaari hisse Rust mein: corners dhoondhna, grain naapna, smoothing, chhoti tasveer, aur points ko agli tasveer mein follow karna (Lucas-Kanade).

- Har function Kotlin wale ke **bit-by-bit barabar** number deta hai. Kotlin wala code hataya nahi gaya hai.
- App pehli tasveer par khud dono ko ek hi banawati tasveer par chalakar milati hai. Zara sa bhi farak ho, ya library na ho, to Kotlin hi chalta hai. Logcat tag: `NativeVision`.
- Safety gate, arbiter, planner, localization aur map Rust mein **nahi** hain.
- Sirf `arm64-v8a` ke liye banta hai. 32-bit phone (jaise Redmi 6A) par Kotlin chalta hai.

## Banana

```powershell
powershell -ExecutionPolicy Bypass -File rust\build.ps1
```

Phir hamesha ki tarah `gradlew assembleDebug`. `rust/jniLibs/` git mein nahi jaata, isliye GitHub par bana APK abhi Kotlin wala hai.

## Test

`NativeVisionTest` ko PC wali library ka path chahiye, warna test skip hote hain:

```powershell
$env:ROBOBRAIN_LIBRARY = "$env:LOCALAPPDATA\RoboBrainBuild\rust-target\x86_64-pc-windows-gnu\release\robobrain.dll"; .\gradlew testDebugUnitTest --tests "*NativeVisionTest*"
```
