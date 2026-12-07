# Collision avoidance experiments

Each trial transitions between fixed formations, starting at rest. Each method
receives the same target assignment and point-model motion limits. The crossing
uses two fixed assignments with intersecting paths. The other cases use 60
drones and minimum-distance assignment. The earlier continuous show reports
seven reference violations for grid → helix. In this benchmark the leg starts
from an exact stationary grid and a fresh assignment, yielding four.

## Methods

- **Baseline** applies the existing target-seeking PD controller.
- **Centralized** generates individual nominal paths and searches for departure
  delays without changing their spatial routes. It checks pairwise clearance
  along each numerical segment, including waits at the start and end. It tries
  three priority orders and delays up to 8.000 s, in approximately 0.150 s
  increments, within the 30.000 s horizon. Failure means the bounded search
  exhausted these options.
- **Reactive** estimates each pair's closest approach over the next 0.800 s
  using current relative position and velocity. It adds equal and opposite
  accelerations to steer pairs apart, subject to the same motion limits.
- **Hybrid** tracks the centralized reference and applies that same reactive
  correction using the simulated execution state.

The matrix contains 64 trials across four scenarios, four methods, two
timesteps (0.050 s and 0.025 s), and two disturbance conditions. The disturbance
is a velocity change of (0, −0.700, 0) m/s on drone 0 at 1.000 s, followed by
the usual speed cap. This direction was selected to demonstrate a failure
of nominal planned clearance in the crossing, so it is a constructed stress
case. Arrival requires every drone to meet 0.100 m position and 0.100 m/s
speed tolerances over samples spanning 0.500 s.

## Results at 0.050 s without disturbance

Each cell gives **closest pair / episodes / completion time**. A complete run
meets the spacing criterion when the closest pair stays at or above 0.750 m.

| Scenario | Baseline | Centralized | Reactive | Hybrid |
|---|---|---|---|---|
| Two-drone crossing | 0.000 m / 1 / 6.350 s | 0.760 m / 0 / 7.250 s | 0.619 m / 1 / timeout | 0.901 m / 0 / 7.250 s |
| Sphere → grid | 1.491 m / 0 / 6.500 s | 1.491 m / 0 / 6.500 s | 1.491 m / 0 / 6.500 s | 1.491 m / 0 / 6.500 s |
| Grid → helix | 0.636 m / 4 / 6.200 s | Planning failed | 0.828 m / 0 / 7.600 s | Planning failed |
| Grid → X | 0.644 m / 4 / 6.400 s | Planning failed | 0.960 m / 0 / 6.550 s | Planning failed |

Reactive avoidance added 3.176 m of total swarm travel on grid → helix and
0.490 m on grid → X. The qualitative outcomes held when the timestep was
halved. For the disturbed crossing at 0.050 s, centralized tracking reached
0.727 m with one spacing episode. The hybrid reached 0.891 m with zero
episodes and settled at 7.250 s. The nominal reactive timeout shows that
local steering can stall even when a different coordination strategy succeeds.

## Reproduce and inspect

```bash
python -m unittest discover -s tests -v
python -m drone_swarm.experiments
python -m drone_swarm.demo3d --replay outputs/comparison/grid-helix-reactive.npz
```

The benchmark writes CSV rows for every trial, including timeouts and planning
failures. It records total distance and measured wall-clock computation time
alongside clearance and arrival metrics. Centralized and hybrid rows share the
reported planning time when they use the same reference. Replay files are
exported for simulated trials at 0.050 s. The animation presents synchronized
3D and overhead views, pair links for displayed spacing violations, and the
closest approach between samples on a time plot.

## Scope

These experiments evaluate simulated center spacing at a chosen threshold.
They use selected deterministic scenarios and illustrate trade-offs rather
than estimating a general success rate. PyBullet replay measures how the
quadrotor dynamics track a generated path. In replay, a reactive or hybrid
path contains the corrections computed during point-model execution.

## PyBullet tracking results

The replay comparison uses Python 3.12, PyBullet 3.2.7, and the
`gym-pybullet-drones` revision pinned in the project. The tracking controller
runs at 48 Hz and PyBullet advances at 240 Hz. After the reference ends,
the simulator holds its last setpoint for two additional seconds. Settling
time is the end of the first 0.500 s qualifying window in the final
uninterrupted period of actual position and speed tolerance.

| Scenario | Reference method | Closest pair | Episodes | Settled at |
|---|---|---:|---:|---:|
| Two-drone crossing | Baseline | 0.022 m | 1 | Unverified |
| Two-drone crossing | Centralized | 0.791 m | 0 | 7.167 s |
| Two-drone crossing | Reactive | 0.600 m | 1 | Unverified |
| Two-drone crossing | Hybrid | 0.915 m | 0 | 7.042 s |
| Grid → helix | Baseline | 0.644 m | 6 | 6.333 s |
| Grid → helix | Reactive | 0.810 m | 0 | 7.688 s |
| Grid → X | Baseline | 0.653 m | 4 | 6.354 s |
| Grid → X | Reactive | 0.966 m | 0 | 6.521 s |

All four sphere → grid replays completed with zero episodes. The disturbed
crossing references yielded 0.764 m with centralized tracking and 0.929 m
with hybrid tracking, both above the threshold. The disturbance is part of
the point-model trial that generated each reference. The PyBullet replay
tracks that reference without injecting an independent disturbance or
recomputing avoidance from live quadrotor states. Therefore the disturbed
crossing compares tracking of two different paths, while the point-model
trial directly tests feedback during the disturbance.

To reproduce every exported replay, activate the physics environment and run:

```bash
for replay in outputs/comparison/*.npz; do
    python -m drone_swarm.physics_swarm --replay "$replay" > "${replay%.npz}-physics.log" 2>&1 || break
done
```

## Live feedback in PyBullet

Add `--live-avoidance` to a replay of a baseline or centralized reference
to compute the reactive correction from the current quadrotor position and
velocity at each 48 Hz control tick. The correction is capped at 2.000 m/s².
It shifts the position setpoint by the correction times 0.200 s² and the
velocity setpoint by the correction times 0.350 s. These gains are heuristic.
The built-in controller still computes rotor speeds and can track these
setpoints imperfectly.

```bash
python -m drone_swarm.physics_swarm --replay outputs/comparison/grid-helix-baseline.npz --live-avoidance
```

| Scenario | Starting reference | Closest pair | Episodes | Settled at |
|---|---|---:|---:|---:|
| Two-drone crossing | Baseline | 0.703 m | 1 | 6.458 s |
| Two-drone crossing | Centralized | 0.956 m | 0 | 7.146 s |
| Sphere → grid | Baseline | 1.497 m | 0 | 6.479 s |
| Grid → helix | Baseline | 0.096 m | 90 | Unverified |
| Grid → X | Baseline | 0.907 m | 0 | 6.396 s |

For grid → helix, tracking a reference generated with point-model avoidance
completed with clearance. Applying the same avoidance rule online through
the setpoint offsets above produced many more violations and a worst final
position error of 18.256 m. These are outcomes for the tested controller
settings. The difference makes closed-loop quadrotor behavior an important
part of evaluating future avoidance methods.
