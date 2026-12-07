"""Run reproducible point-model formation comparisons and export measurements."""
import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np

from .avoidance import METHODS, PlanningError, execute, schedule_paths
from .planner import assign_targets, formation3d
from .simulation import SAFE, metrics

CASES = ("crossing", "sphere-grid", "grid-helix", "grid-x", "grid-helix-expanded")


def scenario(name):
    if name == "crossing":
        start = np.array([[-2., 0, 7], [0, -2., 7]])
        return start, -start + [0, 0, 14]
    source, destination, *variant = name.split("-")
    start = formation3d(source)
    target = assign_targets(start, formation3d(destination), "minimum")
    if variant:
        center = np.array([0., 0., 7.])
        return center + 1.1 * (start - center), center + 1.1 * (target - center)
    return start, target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/comparison"))
    parser.add_argument("--repeats", type=int, default=7, help="Timing repetitions per configuration")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    args.output.mkdir(parents=True, exist_ok=True)

    fields = ("case", "disturbed", "dt_s", "method", "status", "min_spacing_m",
              "episodes", "completion_s", "travel_m", "planning_s", "simulation_s",
              "update_median_us", "update_p95_us", "timing_repeats")
    with (args.output / "results.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for dt in (0.05, 0.025):
            for case in CASES:
                start, target = scenario(case)
                planning_times = []
                for _ in range(args.repeats):
                    begin = perf_counter()
                    try:
                        reference = schedule_paths(start, target, dt)
                    except PlanningError:
                        reference = None
                    planning_times.append(perf_counter() - begin)
                planning = np.median(planning_times)
                for disturbed in (False, True):
                    impulse = np.zeros_like(start) if disturbed else None
                    if disturbed:
                        impulse[0] = [0., -0.7, 0.]
                    for method in METHODS:
                        planned = method in ("centralized", "hybrid")
                        row = dict(case=case, disturbed=disturbed, dt_s=f"{dt:.3f}", method=method,
                                   planning_s=f"{planning:.3f}" if planned else "",
                                   timing_repeats=args.repeats)
                        if planned and reference is None:
                            row["status"] = "planning_failed"
                        else:
                            updates = []
                            runtimes = []
                            for _ in range(args.repeats):
                                begin = perf_counter()
                                history, arrival = execute(start, target, dt, method,
                                                           reference if planned else None,
                                                           impulse, updates)
                                runtimes.append(perf_counter() - begin)
                            runtime = np.median(runtimes)
                            gap, episodes, travel, trace = metrics(history)
                            status = "timeout" if arrival is None else (
                                "clear" if episodes == 0 and gap >= SAFE else "violation")
                            row.update(status=status, min_spacing_m=f"{gap:.3f}", episodes=episodes,
                                       completion_s="" if arrival is None else f"{arrival:.3f}",
                                       travel_m=f"{travel:.3f}", simulation_s=f"{runtime:.3f}",
                                       update_median_us=f"{np.median(updates)/1000:.3f}",
                                       update_p95_us=f"{np.percentile(updates, 95)/1000:.3f}")
                            if dt == 0.05:
                                suffix = "-disturbed" if disturbed else ""
                                np.savez_compressed(args.output / f"{case}-{method}{suffix}.npz",
                                                    positions=history, targets=target, dt=dt, spacing=trace)
                        writer.writerow(row)
                print(f"{case} at dt={dt:.3f} s complete", flush=True)


if __name__ == "__main__":
    main()
