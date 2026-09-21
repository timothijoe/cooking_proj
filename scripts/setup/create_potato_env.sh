#!/bin/sh
# Simulation and video dependencies for the documented potato demos.
set -eu
PROJECT_ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
"$PROJECT_ROOT/scripts/setup/create_env.sh"
# Match the existing Wuji2 policy bundle; inference runs on CPU, EGL uses the GPU.
"$PROJECT_ROOT/.venv/bin/python" -m pip install 'torch==2.14.0+cpu' \
  --index-url https://download.pytorch.org/whl/cpu
"$PROJECT_ROOT/.venv/bin/python" -m pip install -e "$PROJECT_ROOT[potato]" \
  'numpy==2.5.2' 'gymnasium==1.3.0' 'stable-baselines3==2.9.0' Pillow
"$PROJECT_ROOT/.venv/bin/python" -m pip check
