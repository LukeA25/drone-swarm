"""Run paired PyBullet experiments against identical centralized references."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys

IMPULSES = [
    (0, 0, 0),
    (0, -0.35, 0), (0, 0.35, 0),
    (0, -0.70, 0), (0, 0.70, 0),
    (-0.70, 0, 0), (0.70, 0, 0),
    (0, 0, -0.70), (0, 0, 0.70),
]
REFERENCES = ("crossing-centralized", "grid-helix-expanded-centralized")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path("outputs/final-comparison"))
    args = parser.parse_args()
    for reference in REFERENCES:
        if not (args.input / f"{reference}.npz").is_file():
            parser.error(f"Missing reference {reference}.npz. Run the point-model benchmark first.")

    output = args.input / "physics-disturbances"
    output.mkdir(exist_ok=True)
    with (output / "results.csv").open("w", newline="") as csv_file:
        writer = None
        for reference in REFERENCES:
            for trial, impulse in enumerate(IMPULSES):
                for live in (False, True):
                    run = output / f"{reference}-{trial}-{'live' if live else 'tracking'}"
                    result_file = run.with_suffix(".json")
                    command = [sys.executable, "-m", "drone_swarm.physics_swarm",
                               "--replay", str(args.input / f"{reference}.npz"),
                               "--impulse", *(str(value) for value in impulse),
                               "--metrics-json", str(result_file)]
                    if live:
                        command.append("--live-avoidance")
                    with run.with_suffix(".log").open("w") as log:
                        subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT)
                    row = json.loads(result_file.read_text())
                    row["trial"] = trial
                    if writer is None:
                        writer = csv.DictWriter(csv_file, fieldnames=row)
                        writer.writeheader()
                    writer.writerow(row)
                    csv_file.flush()
                print(f"{reference}: paired trial {trial + 1}/{len(IMPULSES)} complete", flush=True)


if __name__ == "__main__":
    main()
