# Drone Swarm Formation Control and Collision Avoidance

[![Tests](https://github.com/LukeA25/drone-swarm/actions/workflows/tests.yml/badge.svg)](https://github.com/LukeA25/drone-swarm/actions/workflows/tests.yml)

A Vanderbilt CS 6376 project comparing centralized departure scheduling with onboard collision avoidance for 60 simulated quadrotors. The point model measures command-to-settle time, spacing, computation, and traffic. A separate PyBullet replay measures Crazyflie flight tracking and settling after launch.

![60 simulated drones moving from a grid to a double helix using local collision avoidance, with a minimum-separation plot](docs/assets/grid-helix-local-avoidance.gif)

*Grid to double helix with local collision avoidance in the point model.*

## Findings

Onboard avoidance passed **17 of 20** point-model conditions. Centralized scheduling passed **12 of 20**. For the expanded grid-to-double-helix transition, onboard avoidance settled **2.355 s sooner** on the modeled **250 kbps** link. At **125 kbps**, the modeled **187.2 kbps** telemetry load saturated the link and onboard avoidance violated spacing. The tuned onboard controller passed both the fast and constrained PyBullet replays.

The study recommends onboard avoidance when the network can sustain fresh peer telemetry and the controller has demonstrated spacing and settling for the intended transition. A verified centralized schedule is an option when continuous peer telemetry is impractical. The compute-delay sweep uses modeled delays. The per-update timings measure Python execution on the experiment host.

| Expanded double helix in PyBullet | Minimum separation | Settling after launch |
|---|---:|---:|
| Centralized reference | 0.778 m | 6.333 s |
| Onboard, fast link, tuned | 0.856 m | 6.188 s |
| Onboard, constrained link, tuned | 0.869 m | 6.292 s |

## Quick start

Use Python 3.12 from the repository root.

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
python -m unittest discover -s tests -v
python -m drone_swarm.demo3d
```

On Windows, create the environment with `py -3.12 -m venv .venv` and activate it with `.\.venv\Scripts\Activate.ps1` in PowerShell.

## Reproduce the study

[Read the six-page project paper (PDF)](reproduction/paper/CS6376-Drone-Swarm-Research-Paper.pdf).

[Reproduction guide](reproduction/README.md) gives setup, run, and verification commands for the point-model benchmark, the three compute-delay sweeps, and all five PyBullet replays. It includes the CSV and JSON results used in the paper and the frozen replay inputs. A 3D demo and the experimental panel are optional. The reproduction commands run headlessly.

| Where to look | Contents |
|---|---|
| [Controller architecture](docs/controller-architecture.md) | Protocol, scoring rules, experiments, and complete results |
| [Reproduction guide](reproduction/README.md) | Environment, commands, archived results, and comparison checks |
| [Earlier avoidance experiments](docs/experiments.md) | Baselines, alternate scenarios, and model details |
| [Disturbance experiments](docs/final-experiments.md) | Expanded stress cases and paired disturbance measurements |

Run the interactive comparison with `python -m drone_swarm.control_panel --start sphere --method onboard --link fast`. Run `python -m drone_swarm.demo3d --help` for animation and replay options.
