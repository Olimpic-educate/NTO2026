#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 generate_lep_world.py --seed "${1:-$RANDOM}" --out lep_world.sdf --desc world_description.json
gazebo lep_world.sdf
