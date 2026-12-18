# Where Should Collision Avoidance Run in a 60-Drone Formation Controller?

Luke Anderson · Vanderbilt University · CS 6376-01 Hybrid/Embedded Systems

## Abstract

A formation change distributes work across a ground controller, a shared link, and individual quadrotors. This study compares two implementations for 60 simulated drones. One computes departure schedules centrally and transmits sampled trajectories. The other sends destinations and relies on local avoidance using delivered neighbor telemetry. Across 20 matched point-model conditions, the centralized implementation met both clearance and arrival criteria in 12 cases and the onboard implementation in 17. The expanded grid-to-double-helix transition exhibits a reversal: centralized planning settles sooner on the fast link, while onboard avoidance settles sooner on the delayed and constrained links. A link below the offered telemetry rate causes the onboard method to violate spacing. In PyBullet, both original onboard runs preserved spacing but timed out. Both passed after tuning the avoidance trigger. A follow-up tuning change let both tested onboard physics replays settle. The results favor onboard avoidance when the network can sustain fresh telemetry and the controller has demonstrated settling for the intended transition.

## Introduction

An operator selects a target formation, such as a sphere, grid, or double helix. The system must assign drones to target slots, coordinate departure, and bring the swarm to rest. Moving the avoidance decision onto the drones changes the information the network carries. Transmitting complete references consumes bandwidth before launch; broadcasting state consumes bandwidth throughout motion. The distinction matters even when both architectures use the same slot assignment and the same geometric constraints.

The experiment asks whether moving avoidance onboard improves response and completion time once both computation and shared-link traffic are accounted for. A controlled crossing isolates the effect of departure timing. Larger formation transitions expose path geometry and traffic load, while a selected physics experiment tests the interaction between avoidance and flight tracking.

## Problem

For a transition starting at rest, the ground controller assigns one drone to each target slot by minimizing the sum of Euclidean distances. The two architectures share the assignment and use identical starting geometry for each matched condition. Their objective is timely execution subject to a minimum center-to-center separation of 0.750 m and an arrival criterion. A drone has arrived when its position error is at most 0.100 m and its speed is at most 0.100 m/s. The whole swarm must meet both tolerances continuously across samples spanning 0.500 s, within a 30 s execution horizon.

Separation is a safety property and eventual arrival is a liveness objective in the terminology of Alur [1]. The finite horizon makes arrival measurable in the experiment. Spacing is evaluated over each piecewise-linear interval between sampled positions. For a pair with relative position r and within-step displacement d, the closest point occurs at the projection fraction −(r·d)/(d·d) clipped to [0,1]. A pair enters a new violation episode when it crosses below the threshold.

## Idea

The centralized mode builds a nominal route for each drone, then searches over departure times. It checks each candidate against already scheduled routes, including intervals during which a drone is waiting or holding at a goal. The search uses three drone priority orders and finite departure delays, so planning can fail even when some other schedule or route might succeed. A successful plan is transmitted as sampled positions with a common sample period and a synchronized start.

In onboard mode the controller sends each drone its target slot. Each drone broadcasts timestamped position and velocity at 10 Hz. Each receiver maintains its own last-delivered samples, rejects observations older than 0.500 s, and estimates nearby positions by constant-velocity extrapolation. It considers estimates within 4 m and predicts closest approaches over 0.800 s. An additive repulsive acceleration supplements nominal goal tracking. The feedback rule is a heuristic, so predicted avoidance can fail and the system continues to track its goal when observations expire.

## Details

### Communication and computation

A reliable shared FIFO channel charges one serialization per broadcast. For a message of B bytes at rate R, delivery occurs after the previous transmissions have released the channel, the new message has serialized for 8B/R, and the propagation delay has elapsed. The simulated startup sequence broadcasts discovery, collects joins, announces registration, and collects acknowledgments. This startup runs once in the timing model. Each formation request on a connected channel then stages commands, collects readiness acknowledgments, and broadcasts a timestamped commit with a 50 ms guard. The model assumes known clocks, fixed propagation delays, known stationary starting states at the ground station, and ideal delivery. Measured bytes include application framing and payload. Physical radio overhead, contention, jitter, packet loss, and clock error are outside the model.

All messages have a modeled 7 B header. A peer broadcast adds an 8 B timestamp and six 32-bit state values, giving 39 B. At 10 Hz for 60 drones, the offered load is 187.2 kbit/s. An onboard goal adds 12 B. A central reference adds the goal, a 4 B sample count, and 12 B per sample. Byte counts represent submitted traffic, including telemetry that may still be queued when a run ends. Both modes have the same three-stage request protocol after assignment and planning.

The point-model advances at 20 Hz with a 2 m/s speed limit and 2 m/s² acceleration limit. Controller assignment and planning are timed on the experiment computer and included in the simulated warm-command timeline. Onboard computation is timed independently for each drone and summarized by the largest per-drone 95th-percentile update time. This times the high-level controller calculation only. It excludes networking, dynamics integration, and motor control. It is a host measurement for comparing implementations, with no embedded CPU timing or deadline validation. Three deterministic repetitions per configuration characterize host timing variation. The geometric outcomes are identical across the repetitions. Reported success counts count distinct configurations, rather than repetitions.

### Experimental protocol

The benchmark crosses five geometries with four link profiles and two controller architectures. The geometries are sphere to grid, original grid to helix, grid to helix uniformly expanded by 10 percent about (0, 0, 7) m, grid to X, and helix to sphere. The expanded case is a deliberately shared comparison with a feasible centralized plan. Link profiles are fast (2 Mbit/s, 5 ms), delayed (1 Mbit/s, 80 ms), constrained (250 kbit/s, 80 ms), and saturated (125 kbit/s, 80 ms). All requests follow the same launch protocol, and all control laws use fixed parameters across link conditions. Startup time is reported separately from warm-request latency.

A physics check uses the identical expanded formation and Crazyflie models in gym-pybullet-drones [2]. The centralized case replays the computed point-model reference. In the onboard cases, delayed messages contain actual simulated position and velocity, and each drone uses the same cache and avoidance rule to update its own desired position and velocity. Both modes use the simulator's PID tracker at 48 Hz and dynamics at 240 Hz. This check evaluates flight execution after launch. The modeled startup and command phase are measured in the point benchmark.

### Results

The [reproduction guide](../reproduction/README.md) maps the archived tables to runnable commands.

| Link for expanded helix | Central first motion (s) | Onboard first motion (s) | Central settle (s) | Onboard settle (s) | Onboard min. spacing (m) |
|---|---:|---:|---:|---:|---:|
| Fast | 0.591 | 0.121 | 6.891 | 7.021 | 0.898 |
| Delayed | 1.195 | 0.353 | 7.495 | 7.303 | 0.895 |
| Constrained | 3.445 | 0.390 | 9.745 | 7.390 | 0.892 |
| Saturated | 6.452 | 0.441 | 12.752 | 6.791 | 0.673 |

In the expanded run, the central method held 0.768 m minimum spacing across profiles. The onboard saturated run settled but failed clearance. The centralized method sent 93,975 B during the request and no in-flight state. The onboard method sent 1,575 B during the request plus 163,800 B during flight on the fast profile. Centralized planning took approximately 0.1 s. On the fast link the slowest per-drone P95 update was approximately 8 µs for centralized tracking and 65 µs for onboard avoidance. Simulated startup for 60 drones ranged from 0.023 s to 0.375 s over the profiles.

Across all conditions, centralized planning succeeded in 12 of 20 configurations. It exhausted the timing search for the original grid-to-helix and grid-to-X transitions on all four links. Onboard avoidance succeeded in 17 of 20 configurations. Its failures occurred on the saturated link for both grid-to-helix geometries and grid-to-X. For the expanded saturated case, the last queued state message had a modeled sample-to-delivery delay of 3.365 s. This exceeds the 0.500 s observation limit, illustrating why a small launch message alone does not ensure safe execution.

### Onboard computation delay sensitivity

Reruns assumed a fixed 0.1, 1, or 5 ms of controller computation per drone per 50 ms tick. Each drone holds its previous acceleration during that delay and applies the new command for the rest of the tick. Motion and settling are assessed at the regular 50 ms samples. The delay values are sensitivity inputs. Runtime on the Crazyflie was unmeasured.

For the expanded grid-to-helix case, the 1 ms rerun gave onboard command-to-settle times of 6.971 s on the fast link, 7.303 s on the delayed link, and 7.340 s on the constrained link. The saturated link failed clearance with a minimum spacing of 0.673 m. The expanded case kept the same ordering of architectures at every tested delay. Each of the three reruns gave 17 of 20 clear onboard configurations and 12 of 20 clear centralized configurations.

```bash
for delay in 0.1 1 5; do
    python -m drone_swarm.architecture_experiments --onboard-compute-ms "$delay" \
        --output "outputs/delay-${delay}ms"
done
```

### Physics replay

| Expanded helix in PyBullet | Minimum spacing (m) | Violations | Settled after launch (s) | Worst final position error (m) |
|---|---:|---:|---:|---:|
| Centralized reference | 0.778 | 0 | 6.333 | 0.076 |
| Onboard, fast, 1.050 m trigger | 0.900 | 0 | Timeout | 0.344 |
| Onboard, constrained, 1.050 m trigger | 0.858 | 0 | Timeout | 0.391 |
| Onboard, fast, 0.900 m trigger | 0.856 | 0 | 6.188 | 0.070 |
| Onboard, constrained, 0.900 m trigger | 0.869 | 0 | 6.292 | 0.065 |

In the original fast-link replay, corrections were still active at the 30 s cutoff. The closest assigned goals are 0.965 m apart, so small closing motions near the formation can still trigger corrections at 1.050 m. Reducing only the physics replay trigger to 0.900 m let both onboard runs settle. It also reduced minimum separation on the fast link. The spacing requirement remains 0.750 m, and both runs use the same 0.100 m position and 0.100 m/s speed tolerances held for 0.500 s. Settling times exclude launch communication. This follow-up tunes the tested physics scenario. The point-model benchmark retains its original trigger.

Run `scripts/architecture_physics.sh` with the PyBullet environment to reproduce the revised runs. For the original onboard setting, pass `--avoidance-trigger 1.05` with `--onboard-link` to `python -m drone_swarm.physics_swarm`.

## Related Work

Crazyswarm demonstrates the feasibility of operating a large physical nano-quadrotor swarm and provides a system precedent for separating ground coordination from local flight control [3]. The experiment here makes communication assumptions explicit in a simulator so command staging and recurring telemetry can be compared on the same geometry. Reciprocal collision avoidance methods such as ORCA construct admissible velocity constraints using relative state [4]. The implemented repulsive acceleration uses relative state but offers no reciprocal velocity guarantee. The Crazyflie simulation layer builds on the multi-quadrotor environment described by Panerati et al. [2].

## Conclusions

Use onboard avoidance when the link can sustain fresh peer telemetry under the expected swarm load and the controller has passed spacing and settling checks for the intended transition. The tested 250 kbps profile supported the 187.2 kbps application load, while the 125 kbps profile saturated. Real link budgets must also account for overhead and verify state age under load. A verified centralized schedule is an alternative when continuous peer telemetry is impractical. The tested departure-time search exhausted its candidates on two denser transitions. The tests cover five point-model transitions and a single quadrotor geometry. Embedded runtime and physical flight remain unmeasured.

## References

1. R. Alur. *Principles of Cyber-Physical Systems*. MIT Press, 2015.
2. J. Panerati et al. “Learning to Fly—a Gym Environment with PyBullet Physics for Reinforcement Learning of Multi-agent Quadcopter Control.” IROS, 2021. https://arxiv.org/abs/2103.02142
3. J. A. Preiss, W. Hönig, G. S. Sukhatme, and N. Ayanian. “Crazyswarm: A Large Nano-Quadcopter Swarm.” ICRA, 2017. https://doi.org/10.1109/ICRA.2017.7989376
4. J. van den Berg, S. J. Guy, M. Lin, and D. Manocha. “Reciprocal n-Body Collision Avoidance.” *Robotics Research*, 2011. https://gamma.cs.unc.edu/ORCA/publications/ORCA.pdf
