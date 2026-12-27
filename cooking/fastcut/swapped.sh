#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
sdk=${ISAAC_CUTTING_RUNTIME:-$HOME/simulators/isaac-sim-5.1.0}
root="$PWD/local/research/experiments/wuji21-symmetric"
dir="$root/run-$(date +%Y%m%d-%H%M%S)"
echo "$dir"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONEXE="$PWD/.venv-isaac/bin/python"
unset PYTHONPATH CONDA_PREFIX
mkdir -p "$root" local/cache
source_dir="${1:-local/baseline/cutting_v43/replay}"
motion="$PWD/local/cache/wuji21_motion.npz"
if [[ -n "${1:-}" ]]; then
    motion="$dir-motion.npz"
fi
if [[ ! -f "$motion" || cooking/fastcut/retarget.py -nt "$motion" || "$source_dir/rollout.npz" -nt "$motion" || "$source_dir/initial_scene.xml" -nt "$motion" ]]; then
    .venv/bin/python -m cooking.fastcut.retarget "$source_dir" "$motion"
fi
"$sdk/python.sh" "$PWD/cooking/fastcut/swapped.py" "$motion" "$dir" >"$dir.log" 2>&1 || { tail -18 "$dir.log"; exit 1; }
test -f "$dir/report.json" || { tail -35 "$dir.log"; exit 1; }
local/runtime/bin/ffmpeg -v error -framerate 12.5 -i "$dir/fingers/%05d.jpg" -c:v libx264 -r 25 -crf 15 -pix_fmt yuv420p -movflags +faststart "$dir/fingers.mp4"
local/runtime/bin/ffmpeg -v error -framerate 24 -i "$dir/frames/%05d.jpg" -c:v libx264 -crf 16 -pix_fmt yuv420p -movflags +faststart "$dir/wuji21.mp4"
local/runtime/bin/ffmpeg -v error -framerate 24 -i "$dir/overview/%05d.jpg" -c:v libx264 -crf 16 -pix_fmt yuv420p -movflags +faststart "$dir/overview.mp4"
local/runtime/bin/ffmpeg -v error -framerate 24 -i "$dir/slices/%05d.jpg" -c:v libx264 -crf 15 -pix_fmt yuv420p -movflags +faststart "$dir/slices.mp4"
# First drop and the next two slices at half speed.
first=$(.venv/bin/python -c 'import json,sys;print(max(0,json.load(open(sys.argv[1]))["cuts"][0]["frame"]-10))' "$dir/report.json")
local/runtime/bin/ffmpeg -v error -framerate 12 -start_number "$first" -i "$dir/slices/%05d.jpg" -t 12.5 -c:v libx264 -r 24 -crf 15 -pix_fmt yuv420p -movflags +faststart "$dir/falling.mp4"
local/runtime/bin/ffmpeg -v error -xerror -i "$dir/wuji21.mp4" -progress "$dir/decode.txt" -f null -
.venv/bin/python - "$dir" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
r=json.loads((p/'report.json').read_text())
assert r['success'], r
contacts=json.loads((p/'guard_contact.json').read_text())['point_m']
assert len(contacts)==r['simulation_frames']
print('A at split:', [contacts[c['frame']] is not None for c in r['cuts']])
progress=(p/'decode.txt').read_text()
assert int(progress.split('frame=')[-1].splitlines()[0])==r['frames'] and 'progress=end' in progress
print('9 cuts, 3 transfers, final pieces:',r['pieces'], 'volume error:',r['volume_error'])
print('displacements mm:',r['slice_travel_mm'])
PY

# Quarter-speed excerpt around the last split, using the rendered frame index.
start=$(.venv/bin/python -c 'import json,sys;print(max(0,json.load(open(sys.argv[1]))["cuts"][-1]["frame"]-24))' "$dir/report.json")
local/runtime/bin/ffmpeg -v error -framerate 6 -start_number "$start" -i "$dir/frames/%05d.jpg" -t 7 -c:v libx264 -r 24 -crf 15 -pix_fmt yuv420p -movflags +faststart "$dir/contact.mp4"
local/runtime/bin/ffmpeg -v error -framerate 6 -start_number "$start" -i "$dir/frames/%05d.jpg" -t 7 -vf crop=800:900:0:50,fps=24 -c:v libx264 -crf 15 -pix_fmt yuv420p -movflags +faststart "$dir/side-contact.mp4"
