#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
sdk=${ISAAC_CUTTING_RUNTIME:-$HOME/simulators/isaac-sim-5.1.0}
if [[ ! -x "$sdk/python.sh" && -z "${ISAAC_CUTTING_RUNTIME:-}" ]]; then
    sdk=/data/isaac-sim-5.1.0
fi
if [[ ! -x "$sdk/python.sh" || ! -x "$PWD/.venv-isaac/bin/python" ]]; then
    echo "Missing Isaac runtime or Python environment. See README.md." >&2
    exit 1
fi
case "${1:-}" in
    demo|benchmark) entry="$1"; shift ;;
    *) echo "usage: $0 {demo|benchmark} --output DIR [options]" >&2; exit 2 ;;
esac
exec env -u CONDA_PREFIX OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONEXE="$PWD/.venv-isaac/bin/python" \
  "$sdk/python.sh" "$PWD/cooking/fastcut/$entry.py" "$@"
