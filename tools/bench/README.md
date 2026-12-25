# Bench

Drives the app's brain through the simulator on the PC, without a phone. Run everything from the repository root in Git Bash.

| Script | What it does |
|---|---|
| `build.sh` | Compiles the app and its tests |
| `test.sh <classes or all>` | Runs unit tests, several processes at once |
| `bench.sh <name> <scenarios> <set>` | Drives the named rooms one after another |
| `curve.py <recordings>` | Compares the turning asked for with the turning done |
| `shares.py` | Shows where the time of a drive went |

Start the simulator (`npm start` in `simulator/`) and open its page before `bench.sh`. Drive one run at a time and compile nothing meanwhile: both spoil the numbers.
