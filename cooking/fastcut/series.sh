#!/bin/bash
# One Isaac process per sample group. Keep the CPU/GPU free of other simulations.
set -eu
cd "$(dirname "$0")/../.."
out=${1:?Supply a new directory for benchmark results}
mkdir -p "$(dirname "$out")"
mkdir "$out"
run_group() {
    local label="$1" targets="$2"
    shift 2
    echo "$label started $(date -Iseconds)"
    cooking/fastcut/launch.sh benchmark --output "$out/$label" --count 100 --targets "$targets" --cuts 10 "$@" >"$out/$label.log" 2>&1
    python3 - "$out/$label/report.json" <<'PY'
import json,sys
report=json.load(open(sys.argv[1]))
if not report["success"]:
    raise SystemExit(f"Verification failed in {sys.argv[1]}")
print(report["split_latency"],flush=True)
PY
}
for count in 10 20; do
    for n in 1 2 3; do
        run_group "fast-${count}-$n" "$count" --workers 8 --batched-authoring --template-authoring
    done
done
run_group serial-20 20
