#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd)"
cd "$here/../.."
source /home/holdon/miniconda3/etc/profile.d/conda.sh
conda activate UniVTAC
export OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1
export UNIVTAC_GRASP_OUTPUT="$(mktemp -d "$here/run-XXXXXXXX")"
echo "本轮结果：$UNIVTAC_GRASP_OUTPUT"
python "$here/run_physics.py"
seed="$(python -c 'import json,os;from pathlib import Path;print(json.loads((Path(os.environ["UNIVTAC_GRASP_OUTPUT"])/"success.json").read_text())["seed"])')"
.cache/grasp-retry/visenv/bin/python "$here/render.py" "$UNIVTAC_GRASP_OUTPUT/seed-$seed.h5" "$UNIVTAC_GRASP_OUTPUT"
