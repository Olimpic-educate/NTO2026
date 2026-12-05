#!/usr/bin/env bash
SEED="${1:-$RANDOM}"
OUT="lep_world_${SEED}.sdf"
python3 "$(dirname "$0")/generate_lep_world.py" --seed "$SEED" --out "$OUT" || exit 1
echo "Reade: $OUT"
gazebo "$OUT"
