# Bench

Drives the app's brain through the simulator on the PC, without a phone. Run everything from the repository root in Git Bash.

| Script | What it does |
|---|---|
| `build.sh` | Compiles the app and its tests |
| `test.sh <classes or all>` | Runs unit tests, several processes at once |
| `bench.sh <name> <scenarios> <set>` | Drives the named rooms one after another |
| `curve.py <recordings>` | Compares the turning asked for with the turning done |
| `depth_accuracy.py` | Compares the depth model with the true boxes, one picture at a time |
| `depth_agree.py` | Shows what several agreeing depth pictures know that the app's map does not |
| `clearance.py` | Compares how far whole drives kept off things |
| `shares.py` | Shows where the time of a drive went |

Start the simulator (`npm start` in `simulator/`) and open its page before `bench.sh`. Drive one run at a time and compile nothing meanwhile: both spoil the numbers.
