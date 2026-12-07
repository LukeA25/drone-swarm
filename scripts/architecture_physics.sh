#!/bin/sh
set -eu
python_cmd=${PYTHON:-python}
root=${1:-outputs/architecture}
mkdir -p "$root/physics"
"$python_cmd" -m drone_swarm.physics_swarm \
  --replay "$root/grid-helix-1.10-fast-centralized.npz" \
  --metrics-json "$root/physics/helix-centralized.json"
for profile in fast constrained; do
  "$python_cmd" -m drone_swarm.physics_swarm \
    --replay "$root/grid-helix-1.10-$profile-onboard.npz" --onboard-link "$profile" \
    --metrics-json "$root/physics/helix-$profile-onboard.json"
done
