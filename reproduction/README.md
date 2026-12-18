# Reproduce the CS 6376 drone swarm study

Luke Anderson, Vanderbilt University, CS 6376-01 Hybrid/Embedded Systems

This directory contains the experiment source, tests, original numeric records,
frozen physics inputs, and the paper and its PDF generator. All commands run
from the repository root. No drone, GPU, or display
is required. A first-time dependency install needs internet access.

## 1. Set up Python

Use **Python 3.12** for the complete reproduction. Open a terminal in
the extracted directory.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -c reproduction/constraints.txt -e .
```

On Windows PowerShell use `py -3.12 -m venv .venv` and
`.\.venv\Scripts\Activate.ps1`, then run the two
`python -m pip` commands above. The benchmark commands below are portable.

For the physics portion install the extra dependencies:

```sh
python -m pip install -r reproduction/requirements-physics.txt
python -m pip install --no-deps "gym-pybullet-drones @ https://codeload.github.com/learnsyslab/gym-pybullet-drones/zip/bc5000cb52b0770c381b09db34fdc08c27858be8"
```

The second command installs the pinned gym-pybullet-drones source snapshot.
The first command installs the runtime dependencies used by the replay. This
skips upstream training dependencies such as PyTorch. On Apple Silicon, if PyBullet needs a
source build, install the Xcode Command Line Tools with `xcode-select --install`.
If that build reports an `fdopen` declaration error, use
`CFLAGS="-Dfdopen=fdopen" python -m pip install pybullet==3.2.7`
before repeating the two physics install commands. A C/C++ toolchain may be required on
other platforms if pip cannot find a wheel.

## 2. Run the experiments

```sh
python -m unittest discover -s tests -v
python reproduction/scripts/reproduce.py point
python reproduction/scripts/reproduce.py physics
python reproduction/scripts/reproduce.py check
```

- **point** runs five transitions, four link profiles, and both controllers.
  It runs three repeats at each of 0, 0.1, 1, and 5 ms assumed onboard delay.
  Each output includes a median CSV, per-repeat JSON event log, and replay
  trajectories for runs that launched. Expect the full sweep to take several
  minutes. Runs are sequential.
- **physics** replays the expanded grid-to-double-helix transition in PyBullet
  headlessly. It uses the frozen trajectories and goal assignments in
  `reproduction/published-results/` to keep assignment tie-breaking fixed. It runs
  centralized once and onboard on the fast and constrained links at both
  the original 1.050 m trigger and the tuned 0.900 m trigger. These runs use
  no imposed compute delay.
- **check** checks the new output against the reference outcomes and geometry.
  It also reports any missing experiment directory. Wall-clock timing varies
  with CPU, load, and dependencies. The check compares simulated transfer and first-motion-to-settle durations,
  which exclude the measured ground assignment and planning costs.
  PyBullet results can vary slightly by build and platform. The checker uses
  0.020 m and 0.100 s cross-platform tolerances for its numeric comparisons
  and still requires the same violation counts and pass/timeout outcomes.

Results go under `outputs/reproduced/`. The original snapshots in
`reproduction/published-results/` are the paper's data sources and stay available for
inspection. If the physics dependencies fail to install, you can still run
the point-model tests, inspect the physics JSONs, and rebuild the paper.

The [centralized tracking-error plot](published-results/tracking-error.png) shows
the swarm RMS and worst-drone position error at each replay sample. The overall
RMS was 0.023 m and the peak was 0.123 m. To regenerate the plot:

```sh
python -m drone_swarm.physics_swarm --replay reproduction/published-results/grid-helix-1.10-fast-centralized.npz --tracking-plot outputs/reproduced/tracking-error.png
```

## 3. Find each table and rebuild the PDF

| Paper result | Source |
|---|---|
| Table 1 and Figure 1, zero-delay point model | `reproduction/published-results/results.csv` |
| Table 2, point-model compute-delay sensitivity | `reproduction/published-results/delay-*ms/results.csv` |
| Table 3, quadrotor replay | `reproduction/published-results/physics/`, including `original/` |

The table values are rounded for display. The timing CSVs report host compute
measurements alongside simulated quantities. Embedded runtime was unmeasured.
Compute-delay values are experiment inputs. The nominal tested telemetry load
is 60 drones × 10 Hz × 39 application bytes × 8 = 187,200 bit/s.

The PDF is included in `reproduction/paper/`. To regenerate it from the reference CSVs
and JSONs, install ReportLab and run:

```sh
python -m pip install reportlab==4.4.9
python reproduction/paper/build_paper.py
```

The paper records the original Apple Silicon runs. This reproduction package
pins the direct experiment dependencies and contains fixed physics replay
inputs. Python package downloads and the operating system are external
prerequisites.
