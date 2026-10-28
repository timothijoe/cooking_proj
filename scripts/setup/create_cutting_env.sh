#!/bin/sh
# Isolate optional TLMPM dependencies from the existing robot environment.
set -eu
cd "$(dirname "$0")/../.."
if [ ! -x .venv-cutting/bin/python ]; then
  uv venv --python 3.12 .venv-cutting
fi
uv pip install --python .venv-cutting/bin/python \
  -e packages/robot_core -e packages/cooking_simulation -e '.[cutting,dev]'
