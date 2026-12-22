# Builds the vision library for the phone (arm64) and for the tests on this PC.
#   powershell -ExecutionPolicy Bypass -File rust\build.ps1
# Needs Rust with the target aarch64-linux-android and the Android NDK (r28 or newer).
# Without the library the app still works: it then uses the Kotlin versions, which give the same numbers.
$ErrorActionPreference = 'Stop'
$tools = Join-Path $env:LOCALAPPDATA 'RoboBrainBuild'
if (-not $env:CARGO_HOME -and (Test-Path "$tools\cargo")) { $env:CARGO_HOME = "$tools\cargo"; $env:RUSTUP_HOME = "$tools\rustup" }
if (-not $env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR = "$tools\rust-target" }
if (-not $env:ANDROID_NDK_HOME) { $env:ANDROID_NDK_HOME = "$tools\ndk_unpack\android-ndk-r28c" }

$cargo = if ($env:CARGO_HOME) { "$env:CARGO_HOME\bin\cargo.exe" } else { 'cargo' }
$clang = "$env:ANDROID_NDK_HOME\toolchains\llvm\prebuilt\windows-x86_64\bin\clang.exe"
if (-not (Test-Path $clang)) { throw "No NDK at $env:ANDROID_NDK_HOME. Set ANDROID_NDK_HOME." }
$env:CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER = $clang
# 24 = minSdk of the app; phones with 16 KB memory pages need the larger alignment.
$env:CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS = '-Clink-arg=--target=aarch64-linux-android24 -Clink-arg=-Wl,-z,max-page-size=16384'

Push-Location "$PSScriptRoot\robobrain"
try {
    foreach ($target in 'x86_64-pc-windows-gnu', 'aarch64-linux-android') {
        & $cargo build --release --offline --target $target
        if ($LASTEXITCODE -ne 0) { throw "cargo failed for $target" }
    }
} finally { Pop-Location }

$libs = "$PSScriptRoot\jniLibs\arm64-v8a"
New-Item -ItemType Directory -Force $libs | Out-Null
Copy-Item "$env:CARGO_TARGET_DIR\aarch64-linux-android\release\librobobrain.so" $libs -Force
Write-Output "Phone: $libs\librobobrain.so"
Write-Output "PC tests: set ROBOBRAIN_LIBRARY=$env:CARGO_TARGET_DIR\x86_64-pc-windows-gnu\release\robobrain.dll"
