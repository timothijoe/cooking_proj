#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
sh scripts/setup/create_cutting_env.sh
sh scripts/setup/create_isaac_probe_envs.sh
if [ ! -x .venv-isaac-assets/bin/python ]; then
  uv venv --python 3.12 .venv-isaac-assets
fi
uv pip install --python .venv-isaac-assets/bin/python \
  'isaacsim-asset-isolated==6.2.0.1' --prerelease=allow
uv pip install --python .venv-isaac-probe/bin/python 'mujoco==3.10.0' \
  -e packages/robot_core -e packages/cooking_simulation
