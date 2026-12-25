#!/bin/bash
# bench.sh <name> <scenarios> [set]: drives the simulator (npm start and a browser on it must run). One at a time.
# Everything built and recorded goes to $ROBO_BENCH (default: %LOCALAPPDATA%/RoboBrainBuild/bench).
ROOT="$(cd "$(dirname "$0")/../.." && pwd -W 2>/dev/null || pwd)"; B="$(cygpath -m "$LOCALAPPDATA")/RoboBrainBuild"
W="${ROBO_BENCH:-$B/bench}"; mkdir -p "$W"
J=$W/set-${3:-$1}
export ROBOBRAIN_LIBRARY=$J/robobrain.dll
if [ ! -d $J ]; then mkdir -p $J; cp $B/rust-target/x86_64-pc-windows-gnu/release/robobrain.dll $J/
 python - "$W/cp.txt" $J <<'P'
import sys,os,shutil
out=[]
for i,p in enumerate(open(sys.argv[1]).read().split(os.pathsep)):
    if '/app/build/' in p.replace(os.sep,'/') or 'intermediates' in p or 'tmp'+os.sep+'kotlin-classes' in p:
        q=sys.argv[2]+'/%d'%i
        if os.path.isdir(p): shutil.copytree(p,q)
        else: q+='.jar'; shutil.copy(p,q)
        p=q
    out.append(p.replace('\\','/'))
open(sys.argv[2]+'/cp.args','w').write('-cp\n"'+';'.join(out)+'"\n')
P
fi
mkdir -p $W/rec_$1; rm -f $W/rec_$1/*
ANDROPI_SIM_RECORD=$W/rec_$1 ANDROPI_SIM_BENCH=$W/run_$1.txt ANDROPI_SIM_CAMERA_ONLY=1 ANDROPI_SIM_SCENARIOS="$2" java "@$J/cp.args" org.junit.runner.JUnitCore io.github.invinciblexray.andropi.sim.SimAutonomyBench > $W/run_$1.log 2>&1
echo "exit $?"; grep -E '^===|^RESULT|^RUST|^LEG|^KNOWN' $W/run_$1.txt; grep -A3 '^There w' $W/run_$1.log
