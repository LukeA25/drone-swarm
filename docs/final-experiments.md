# Expanded formation and disturbance experiments

The expanded experiments supplement the [original comparisons](experiments.md).
A trial meets the clearance criterion when every measured pair stays at or
above 0.750 m. It meets the arrival criterion when every drone is within
0.100 m of its goal and moves at no more than 0.100 m/s for consecutive samples
spanning 0.500 s. We report both outcomes so a timeout is distinguishable from
a completed transition with spacing violations.

## Shared 60-drone stress case

I screened geometry scale factors from 1.025 through 1.200 in increments
of 0.025 for the grid-to-X and grid-to-helix transitions at the 0.050 s
timestep. The scaling was about (0, 0, 7) m. The first grid-to-X scale that
both retained baseline violations and yielded a centralized plan was 1.075.
For grid-to-helix it was 1.025. At 1.200 both baselines cleared the threshold.
I chose 1.100 for grid-to-helix as a round intermediate value with two baseline
violations and a centralized reference above the threshold. This is a
constructed comparison case. The original geometry remains in the benchmark.

Uniform scaling preserves the nominal minimum-distance assignment objective
up to a common multiplier. The expanded case reuses the exact original
assignment and scales both its initial and target coordinates. All four
methods share those inputs and the point model's 2.000 m/s and 2.000 m/s² limits.

Results below are for the expanded geometry at 0.050 s without a disturbance.

| Method | Closest pair (m) | Episodes | Settled (s) | Total travel (m) | Median planning (s) | Median update (µs) | P95 update (µs) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Baseline | 0.696 | 2 | 6.350 | 114.004 | — | 8.292 | 11.942 |
| Centralized | 0.768 | 0 | 6.350 | 111.740 | 0.091 | 11.542 | 13.000 |
| Reactive | 0.928 | 0 | 6.750 | 114.988 | — | 157.250 | 175.583 |
| Hybrid | 0.882 | 0 | 6.400 | 112.793 | 0.091 | 159.459 | 183.698 |

The ordering by minimum clearance held at 0.025 s. On the original grid-to-helix
and grid-to-X cases, median planning time at 0.050 s was 0.253 s and 0.172 s,
respectively, and the scheduler exhausted its search. These are costs of a failed
search with the tested limits.

## Timing protocol

The CSV contains 80 configurations across five scenarios, four methods,
two timesteps, and two point-model disturbance conditions. Each deterministic
configuration was repeated seven times for computation measurements. The
benchmark takes the median of whole planning attempts and the median of
whole simulation runs. Control update percentiles pool individual updates
across repetitions. Each update measures controller evaluation and the state
advance for the entire swarm. Settling checks, geometry and assignment,
post-run metrics, and replay export fall outside the per-update timer.
Centralized and hybrid share the same departure planner and its timing.
Timing was measured headlessly in Python 3.12 on macOS ARM64 and will vary
with machine load. The repetitions characterize runtime variability.

## Live disturbances in PyBullet

For each scenario, both modes track the same nominal centralized reference.
One enables live avoidance on simulated position and velocity observations.
At simulated time 1.000 s the experiment applies the same instantaneous
velocity change to drone 0 in each mode. The nine conditions are a zero
impulse control, ±0.350 and ±0.700 m/s along Y, and ±0.700 m/s along X and Z.
There are 18 paired comparisons across two scenarios, or 36 physics runs.
The trials use a 48 Hz controller and 240 Hz physics with a two-second hold
after each reference.

Tracking error is measured against the time-aligned nominal reference,
over all drone positions and samples through the end of the reference.
RMS combines the magnitudes over drones and time. Peak is the largest
single-drone position error. With live avoidance, this includes deliberate
departures from the nominal trajectory. Clearance and settling are measured
through the end of the hold, independently of the reference error.

| Scenario | Execution mode | Clear runs | Settled runs | Worst separation (m) | Median tracking RMS (m) | Worst tracking peak (m) |
|---|---|---:|---:|---:|---:|---:|
| Two-drone crossing | Centralized tracking | 9/9 | 9/9 | 0.787 | 0.041 | 0.163 |
| Two-drone crossing | With live avoidance | 9/9 | 9/9 | 0.957 | 0.052 | 0.163 |
| Expanded grid → helix | Centralized tracking | 9/9 | 9/9 | 0.770 | 0.023 | 0.147 |
| Expanded grid → helix | With live avoidance | 0/9 | 0/9 | 0.131 | 0.066 | 0.962 |

Live feedback increased clearance in the two-drone crossing, where both modes
already passed. In the expanded swarm case, it accumulated 214 spacing episodes
across nine runs, including 26 in the zero-impulse control. This supports a
conclusion about the tested combination of reactive corrections and the
Crazyflie tracker. It leaves the behavior of other feedback rules open.

### Nominal PyBullet replays on the expanded formation

Here the flight controller tracks the finished reference produced by each
point-model method. The live correction is disabled for all four runs.

| Reference method | Closest pair (m) | Episodes | Settled (s) | Tracking RMS (m) | Tracking peak (m) |
|---|---:|---:|---:|---:|---:|
| Baseline | 0.699 | 2 | 6.417 | 0.023 | 0.123 |
| Centralized | 0.770 | 0 | 6.292 | 0.023 | 0.123 |
| Reactive | 0.917 | 0 | 6.604 | 0.022 | 0.123 |
| Hybrid | 0.870 | 0 | 6.354 | 0.023 | 0.123 |

## Reproduce

```bash
python -m unittest discover -s tests -v
python -m drone_swarm.experiments --output outputs/final-comparison
python scripts/physics_disturbances.py
python -m drone_swarm.physics_swarm --replay outputs/final-comparison/grid-helix-expanded-hybrid.npz --gui
```

The first benchmark writes the 80-row results CSV and sampled references.
The physics script writes the paired results CSV, one JSON per run, and logs
under `outputs/final-comparison/physics-disturbances/`. The last command
shows actual PyBullet tracking of the hybrid reference under nominal conditions.
