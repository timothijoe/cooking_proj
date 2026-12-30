#!/usr/bin/env bash
# Run locally in a user terminal. Only the short, filtered receiver needs network capture privileges.
set -euo pipefail
cd "$(dirname "$0")/../.."
umask 077
export OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
export PYTHONPATH="$PWD:$PWD/local/runtime/real2sim_deps:$PWD/local/research/experiments/wuji2_e2_step_01/.cad/lib/python3.11/site-packages"
out="$PWD/local/research/experiments/wuji2_vendor_750_01/dual_$(date +%Y%m%d_%H%M%S)"
echo "六秒双臂只读采集，输出 $out"
sudo /usr/bin/timeout 16 /usr/bin/tcpdump -n -p -Q in -i enp11s0 -U --immediate-mode -c 11000 -s 1450 -w - \
  'udp and src host 6.6.7.190 and dst host 6.6.7.168 and dst port 3721 and udp[4:2] = 1366' |
  COOKING_OMI_HARDWARE=1 local/runtime/sponge_v1/bin/python -B -m tools.real.record_mirror --rt-stdin --seconds 6 --output "$out"
# Work only on the saved data from here on.
py=local/runtime/sponge_v1/bin/python
"$py" -B -m tools.real.check_mirror "$out" --require-dual
"$py" -B -m tools.real.mirror_metrics "$out"
"$py" -B -m tools.real.render_mirror "$out" --metrics
echo "视频 $out/workcell_metrics.mp4"
