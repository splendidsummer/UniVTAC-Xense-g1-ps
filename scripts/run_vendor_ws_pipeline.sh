#!/usr/bin/env bash
# Run on the configured workstation, in a terminal of the logged-in graphical desktop.
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
cd "$root"
seed="${1:-0}"
if [[ $# -gt 1 || ! "$seed" =~ ^[0-9]+$ ]]; then
  echo 'Usage: bash scripts/run_vendor_ws_pipeline.sh [seed]' >&2; exit 2
fi
D="$root/.cache/xensesim45-v1.1.0"
conda_base="${UNIVTAC_CONDA_BASE:-/home/holdon/miniconda3}"
py="$conda_base/envs/UniVTAC/bin/python"
vis="$root/.cache/grasp-retry/visenv/bin/python"
for f in "$D/pip_prebundle/xensim/assets/fem/g1-ws.npz" "$D/pip_prebundle/xensim/assets/fem/g1-ws_table.npz" "$D/sidecar-deps/scipy" "$py" "$vis" /usr/bin/python3.10; do
  [[ -e "$f" ]] || { echo "Missing local prerequisite: $f" >&2; exit 1; }
done
export DISPLAY="${DISPLAY:-:1}"
if [[ -z "${XAUTHORITY:-}" && -r "/run/user/$(id -u)/gdm/Xauthority" ]]; then
  export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
fi
mkdir -p "$root/results/vendor-ws-probe"
out=$(mktemp -d "$root/results/vendor-ws-probe/pipeline-seed$seed-XXXXXXXX")
echo "Output: $out"
trap 'echo "Failed. Logs and partial results: $out" >&2' ERR
runlog() {
  log=$1; shift
  "$@" >"$out/$log" 2>&1 || { rc=$?; tail -c 4000 "$out/$log" >&2; return "$rc"; }
}
echo '[1/4] UniVTAC Franka grasp (Isaac Sim 5.1)'
(
  source "$conda_base/etc/profile.d/conda.sh"
  conda activate UniVTAC
  export OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1
  runlog physics.log python scripts/vendor_ws_physics_probe.py --output "$out" --seed "$seed"
)
raw="$out/vendor_ws/$seed.npz"
echo '[2/4] Native XenseSim G1-WS: left and right FEM, images, markers, and depth'
runlog xensesim.log env QT_API=pyside6 QT_QPA_PLATFORM=offscreen OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONWARNINGS=ignore PYTHONPATH="$D/pip_prebundle:$D/sidecar-deps" /usr/bin/python3.10 -u scripts/vendor_ws_replay.py "$raw" "$out/vendor.h5"
echo '[3/4] Rendering this episode: robot and tactile views'
runlog robot.log env LIBGL_ALWAYS_SOFTWARE=1 "$vis" scripts/vendor_ws_robot_view.py "$out"
runlog tactile.log "$py" scripts/vendor_ws_preview.py "$raw" "$out/vendor.h5" "$out/tactile.mp4"
echo '[4/4] Combining views and checking synchronization'
frames=$("$py" -c 'import sys,numpy as np; print(len(np.load(sys.argv[1],allow_pickle=False)["step"]))' "$raw")
check_movie() {
  actual=$(ffprobe -v error -count_frames -select_streams v:0 -show_entries stream=avg_frame_rate,nb_read_frames -of csv=p=0 "$1")
  [[ "$actual" == "30/1,$frames" ]] || { echo "Frame/rate mismatch: $1 ($actual; expected 30/1,$frames)" >&2; return 1; }
}
check_movie "$out/robot.mp4"
check_movie "$out/tactile.mp4"
ffmpeg -v error -nostdin -i "$out/robot.mp4" -i "$out/tactile.mp4" -filter_complex '[0:v]pad=1120:720:0:72:color=0x20252a,setsar=1[a];[1:v]crop=800:720:480:0,setsar=1[b];[a][b]hstack=inputs=2[v]' -map '[v]' -an -c:v libx264 -threads 4 -crf 18 -pix_fmt yuv420p -movflags +faststart "$out/.combined.mp4"
check_movie "$out/.combined.mp4"
mv "$out/.combined.mp4" "$out/robot-and-touch.mp4"
echo "Verified: $frames frames at 30 fps"
echo "Video: $out/robot-and-touch.mp4"
echo "Tactile data: $out/vendor.h5"
