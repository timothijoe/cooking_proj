#!/bin/sh
# Separate minimal Kit and kitless PhysX environments; never load both together.
set -eu
cd "$(dirname "$0")/../.."
for probe_env in .venv-isaac-probe .venv-ovphysx-probe; do
  if [ ! -x "$probe_env/bin/python" ]; then
    uv venv --python 3.12 "$probe_env"
  fi
done
uv pip install --python .venv-isaac-probe/bin/python \
  'isaacsim[compatibility-check]==6.2.0.0' \
  'isaacsim-extscache-physics==6.2.0.0' 'warp-lang==1.17.0' packaging \
  --extra-index-url https://pypi.nvidia.com --index-strategy unsafe-best-match
uv pip install --python .venv-ovphysx-probe/bin/python \
  'ovphysx==0.6.4.72118723' 'ovstage==0.2.1.385922' 'warp-lang==1.17.0' \
  'usd-core==26.11' 'newton-usd-schemas==0.6.0' matplotlib 'imageio[ffmpeg]'
.venv-isaac-probe/bin/python - <<'PY'
from pathlib import Path
import json
import sysconfig
package=Path(sysconfig.get_paths()['purelib'])/'isaacsim'
output=Path('local/configs/isaac_soft_contact.kit')
output.parent.mkdir(parents=True,exist_ok=True)
folders=[str((package/p).resolve()) for p in ('exts','extscache','kit/exts','kit/extscache')]
text='''[package]
title = "Cooking minimal Kit soft-contact probe"
version = "0.1.0"
[dependencies]
"omni.usd" = {}
"omni.physx" = {}
"omni.physx.tensors" = {}
"omni.physics.tensors" = {}
"omni.kit.loop-default" = {}
[settings]
app.window.enabled = false
app.useFabricSceneDelegate = false
physics.suppressReadback = true
app.runLoops.main.rateLimitEnabled = true
app.runLoops.main.rateLimitFrequency = 60
app.settings.persistent = false
app.exts.folders = '''+json.dumps(folders)+'\n'
output.write_text(text)
print('Kit experience:',output.resolve())
PY
