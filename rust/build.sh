#!/usr/bin/env bash
# Builds and tests the vision library on Linux: for the phone (arm64) and for the app's tests on this machine.
# Needs rustup and the Android NDK. On Windows use build.ps1.
set -euo pipefail
cd "$(dirname "$0")/robobrain"
export CARGO_TARGET_DIR="$PWD/../target"
ndk="${ANDROID_NDK_HOME:-${ANDROID_NDK_LATEST_HOME:-}}"
clang="$ndk/toolchains/llvm/prebuilt/linux-x86_64/bin/clang"
[ -x "$clang" ] || { echo "error: no NDK at '$ndk'. Set ANDROID_NDK_HOME."; exit 1; }
rustup target add aarch64-linux-android

cargo test --release
cargo build --release
# 24 = minSdk of the app; phones with 16 KB memory pages need the larger alignment.
CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER="$clang" \
CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS="-Clink-arg=--target=aarch64-linux-android24 -Clink-arg=-Wl,-z,max-page-size=16384" \
  cargo build --release --target aarch64-linux-android

mkdir -p ../jniLibs/arm64-v8a
cp "$CARGO_TARGET_DIR/aarch64-linux-android/release/librobobrain.so" ../jniLibs/arm64-v8a/
