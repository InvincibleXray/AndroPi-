#!/bin/bash
# test.sh <classes|all>: runs the compiled unit tests, six processes at a time (about 90 s for all)
# Everything built and recorded goes to $ROBO_BENCH (default: %LOCALAPPDATA%/RoboBrainBuild/bench).
ROOT="$(cd "$(dirname "$0")/../.." && pwd -W 2>/dev/null || pwd)"; B="$(cygpath -m "$LOCALAPPDATA")/RoboBrainBuild"
W="${ROBO_BENCH:-$B/bench}"; mkdir -p "$W"
export ROBOBRAIN_LIBRARY="$B/rust-target/x86_64-pc-windows-gnu/release/robobrain.dll"
printf -- '-cp\n"%s"\n' "$(sed 's/\\/\\\\/g' $W/cp.txt)" > $W/cp.args
cd "$ROOT/app"
[ "$1" = all ] && set -- $(cd src/test/java/io/github/invinciblexray/andropi; grep -rl "@Test" --include=*.kt . | sed 's|^\./||; s|/|.|g; s|\.kt$||' | grep -v SimAutonomyBench)
rm -rf $W/ut; mkdir -p $W/ut; export W
one(){ s=$(date +%s); java "@$W/cp.args" org.junit.runner.JUnitCore "io.github.invinciblexray.andropi.$1" > $W/ut/$1.log 2>&1; echo "$(( $(date +%s)-s )) $1" >> $W/ut/times; }
export -f one; printf '%s\n' "$@" | xargs -P 6 -I{} bash -c 'one {}'
cat $W/ut/*.log | awk '/^OK \(/{gsub(/[(]/,"");p+=$2} /^Tests run:/{gsub(/,/,"");p+=$3;f+=$5} END{print "tests",p,"failed",f+0}'
grep -l 'AssumptionViolated' $W/ut/*.log | sed 's/^/SKIPPED in /'; grep -lE '^\.I|^\.*I' $W/ut/*.log | sed 's/^/ignored in /'
echo "classes $#, with a result: $(grep -lE '^OK|^Tests run' $W/ut/*.log | wc -l)"
grep -hA3 -E "^[0-9]+\) " $W/ut/*.log | cut -c1-300; sort -rn $W/ut/times | head -6
