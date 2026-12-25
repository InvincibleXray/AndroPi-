#!/bin/bash
# build.sh: compiles the app and its tests, and writes the class path for test.sh and bench.sh
# Everything built and recorded goes to $ROBO_BENCH (default: %LOCALAPPDATA%/RoboBrainBuild/bench).
ROOT="$(cd "$(dirname "$0")/../.." && pwd -W 2>/dev/null || pwd)"; B="$(cygpath -m "$LOCALAPPDATA")/RoboBrainBuild"
W="${ROBO_BENCH:-$B/bench}"; mkdir -p "$W"
cd "$ROOT"; export ANDROID_HOME="${ANDROID_HOME:-$B/sdk}"
CP_OUT="$W/cp.txt" ./gradlew -I "$ROOT/tools/bench/cp.gradle" :app:writeTestClasspath --no-configuration-cache --console=plain -q > "$W/kt.log" 2>&1; r=$?
grep -E "^e:" "$W/kt.log" | head -30; echo "kotlin exit $r"; exit $r
