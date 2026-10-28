#!/bin/sh
# Optional first argument: a fresh output root. Remaining arguments go to Kit.
set -eu
PROJECT_ROOT=$(CDPATH= cd -- "$(dirname "$0")/../.." && pwd)
cd "$PROJECT_ROOT"
if [ "$#" -gt 0 ]; then
  ROBOT_OUTPUT_ROOT=$1
  shift
else
  ROBOT_OUTPUT_ROOT="${COOKING_LOCAL_ROOT:-$PROJECT_ROOT/local}/outputs/isaac_robot/$(date +%Y%m%d_%H%M%S)_$$"
fi
.venv-cutting/bin/python scripts/simulation/export_isaac_wuji2_scene.py --output "$ROBOT_OUTPUT_ROOT/source"
.venv-isaac-assets/bin/python scripts/simulation/convert_isaac_wuji2_scene.py --root "$ROBOT_OUTPUT_ROOT"
export COOKING_ISAAC_ROBOT_ROOT="$ROBOT_OUTPUT_ROOT"
export COOKING_ISAAC_ROBOT_ATTEMPT=reference
exec .venv-isaac-probe/bin/isaacsim "$PROJECT_ROOT/local/configs/isaac_soft_contact.kit" \
  --no-window --/physics/disableContactProcessing=false \
  --exec "$PROJECT_ROOT/scripts/simulation/run_isaac_wuji2_chopping.py" \
  --/app/quitAfter=72000 "$@"
