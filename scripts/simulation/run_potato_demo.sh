#!/bin/sh
# Usage: run_potato_demo.sh wuji1|wuji2|wuji2-chop [options]
set -eu
PROJECT_ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
cd "$PROJECT_ROOT"
MODEL=${1:-}
case "$MODEL" in
  wuji1|wuji2|wuji2-chop) shift ;;
  *) echo 'Usage: run_potato_demo.sh wuji1|wuji2|wuji2-chop [options]' >&2; exit 2 ;;
esac
if [ ! -x .venv/bin/python ]; then
  echo 'Run: sh scripts/setup/create_potato_env.sh' >&2
  exit 1
fi
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-1}
for arg in "$@"; do
  case "$arg" in
    --video|--export) export MUJOCO_GL=${MUJOCO_GL:-egl} ;;
  esac
done
OUTPUT="${COOKING_LOCAL_ROOT:-$PROJECT_ROOT/local}/outputs/potato/demos/${MODEL}_$(date +%Y%m%d_%H%M%S)_$$"
if [ "$MODEL" = wuji1 ]; then
  echo 'Wuji1: potato cutting with reference control (no historical PPO unless --policy is supplied).'
  exec .venv/bin/python scripts/simulation/run_dynamic_regrasp.py \
    --wrist-retreat-mm 4 --smooth-regrasp --angle-threshold-deg 80 --curl-release \
    --landing-wrist-retreat-mm 4 --early-pip-curl --support-repeats 3 --regrasp-speed 1.6 \
    --knife-gap-mm 7 --cut-depth-mm 24 --continuous-knife --no-knife-reverse \
    --hand-first-knife --output "$OUTPUT" "$@"
elif [ "$MODEL" = wuji2-chop ]; then
  echo 'Wuji2 dual arm: nine knife strokes, three left-hand regrasps; rigid potato, reference control.'
  exec .venv/bin/python scripts/simulation/run_wuji2_chopping.py --output "$OUTPUT" "$@"
else
  echo 'Wuji2: three rounds of potato regrasp with reference control (no knife in this model).'
  exec .venv/bin/python scripts/simulation/run_regrasp_microskill.py \
    --hand-model wuji2 --auto --output "$OUTPUT" "$@"
fi
