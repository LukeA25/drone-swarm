"""Benchmark centralized scheduling and onboard avoidance after a formation request."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median

import numpy as np

from .controller import DT, LINKS, METHODS, request_formation
from .planner import formation3d

CASES = (
    ("sphere", "grid", 1.),
    ("grid", "helix", 1.),
    ("grid", "helix", 1.1),
    ("grid", "x", 1.),
    ("helix", "sphere", 1.),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/architecture"))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--onboard-compute-ms", type=float, default=0.,
                        help="Assumed onboard controller runtime per update in milliseconds")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    if not 0. <= args.onboard_compute_ms <= DT * 1000:
        parser.error(f"--onboard-compute-ms must be between 0 and {DT * 1000:g}")
    args.output.mkdir(parents=True, exist_ok=True)
    rows = []
    runs = []
    for source, destination, scale in CASES:
        case = f"{source}-{destination}-{scale:.2f}"
        center = np.array([0., 0., 7.])
        start = center + scale * (formation3d(source) - center)
        slots = center + scale * (formation3d(destination) - center)
        for link in LINKS:
            for method in METHODS:
                stem = f"{case}-{link}-{method}"
                samples = []
                for repeat in range(args.repeats):
                    result = request_formation(start, destination, method, link, slots=slots,
                                               onboard_compute_delay_s=args.onboard_compute_ms / 1000)
                    samples.append(result.summary)
                    runs.append(dict(case=case, repeat=repeat + 1, events=result.events,
                                     **result.summary))
                invariant = ("status", "episodes", "min_spacing_m", "travel_m",
                             "command_bytes", "telemetry_bytes")
                assert all(sample.get(key) == samples[0].get(key)
                           for key in invariant for sample in samples)
                row = dict(case=case, repetitions=args.repeats)
                for key, value in samples[0].items():
                    row[key] = median(sample[key] for sample in samples) if isinstance(value, (int, float)) else value
                rows.append(row)
                if len(result.history) > 1:
                    np.savez_compressed(args.output / f"{stem}.npz", positions=result.history,
                                        targets=result.target, dt=DT)
                print(stem, row["status"], flush=True)
    keys = list(dict.fromkeys(key for row in rows for key in row))
    with (args.output / "results.csv").open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    (args.output / "events.json").write_text(json.dumps(runs, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
