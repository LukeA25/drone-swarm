"""Run the paper experiments and compare them with the included data."""
import argparse
import csv
import json
from math import isclose
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
REFERENCE = ROOT / "reproduction" / "published-results"
OUTPUT = ROOT / "outputs" / "reproduced"
DELAYS = ("0", "0.1", "1", "5")
PROFILES = ("fast", "constrained")


def run(module, *args):
    subprocess.run([sys.executable, "-m", "drone_swarm." + module, *map(str, args)],
                   cwd=ROOT, check=True)


def point():
    for delay in DELAYS:
        run("architecture_experiments", "--output", OUTPUT / f"delay-{delay}ms",
            "--onboard-compute-ms", delay)


def physics():
    directory = OUTPUT / "physics"
    directory.mkdir(parents=True, exist_ok=True)
    run("physics_swarm", "--replay", REFERENCE / "grid-helix-1.10-fast-centralized.npz",
        "--metrics-json", directory / "helix-centralized.json")
    (directory / "original").mkdir(exist_ok=True)
    for profile in PROFILES:
        for trigger, folder in (("0.90", directory), ("1.05", directory / "original")):
            run("physics_swarm", "--replay", REFERENCE / f"grid-helix-1.10-{profile}-onboard.npz",
                "--onboard-link", profile, "--avoidance-trigger", trigger,
                "--metrics-json", folder / f"helix-{profile}-onboard.json")


def read_point(path):
    with path.open(newline="") as stream:
        return {(r["case"], r["method"], r["link"]): r for r in csv.DictReader(stream)}


def check_point(expected, actual):
    a, b = read_point(expected), read_point(actual)
    if a.keys() != b.keys():
        raise ValueError(f"{actual}: mismatched case inventory")
    for key in a:
        for field in ("status", "episodes", "command_bytes", "telemetry_bytes",
                      "min_spacing_m", "travel_m", "max_telemetry_delivery_s",
                      "transfer_s", "motion_to_settle_s"):
            x, y = a[key].get(field, ""), b[key].get(field, "")
            if field in ("min_spacing_m", "travel_m", "max_telemetry_delivery_s",
                         "transfer_s", "motion_to_settle_s") and x and y:
                ok = isclose(float(x), float(y), abs_tol=1e-6)
            else:
                ok = x == y
            if not ok:
                raise ValueError(f"{actual}: {key} {field}: {x} versus {y}")


def check_physics(expected, actual):
    a, b = (json.loads(path.read_text()) for path in (expected, actual))
    if a["episodes"] != b["episodes"]:
        raise ValueError(f"{actual}: violation counts differ")
    for key, tolerance in (("min_spacing_m", .020), ("final_error_m", .020), ("settled_s", .100)):
        x, y = a[key], b[key]
        if (x is None or y is None) and x is y:
            continue
        if x is None or y is None or not isclose(x, y, abs_tol=tolerance):
            raise ValueError(f"{actual}: {key}: {x} versus {y}")
    if (a["min_spacing_m"] >= .75) != (b["min_spacing_m"] >= .75):
        raise ValueError(f"{actual}: spacing outcome differs")


def check():
    pairs = []
    for delay in DELAYS:
        ref = REFERENCE if delay == "0" else REFERENCE / f"delay-{delay}ms"
        pairs.append((check_point, ref / "results.csv", OUTPUT / f"delay-{delay}ms/results.csv"))
    for ref in sorted((REFERENCE / "physics").rglob("*.json")):
        pairs.append((check_physics, ref, OUTPUT / ref.relative_to(REFERENCE)))
    missing = []
    for compare, expected, actual in pairs:
        if actual.is_file():
            compare(expected, actual)
            print("Matched", actual.relative_to(ROOT))
        else:
            missing.append(str(actual.relative_to(ROOT)))
    if missing:
        raise SystemExit("Missing result files: " + ", ".join(missing))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", choices=("point", "physics", "check"))
    args = parser.parse_args()
    {"point": point, "physics": physics, "check": check}[args.experiment]()
