#!/bin/bash
# Blender (Cycles, GPU) video of a Phase 5 CBBA run: PNG frames -> mp4 with captions + README gif.
# Makes the run first with the Python emulator if results/$RUN has no trajectory.csv.
#   cd argos_env && sbatch slurm/blender_render.sbatch                    # 50 drones, full video
#   ARGS="--preview --samples 32" sbatch slurm/blender_render.sbatch      # one still per formation
#   FONT=/path/DejaVuSans-Bold.ttf BLENDER_XLIBS=/path/xlibs sbatch ...   # headless GPU nodes
#   FRAMES=1-450 sbatch ...; ENCODE_ONLY=1 sbatch --dependency=afterok:<ids> ...  # split over GPUs
#   RUN=emu_p5_n100 FORMATIONS=formations/show100.csv ARGS="--room 44,44,20" \
#     EMU_ARGS="--room 44,44,20 --chunk 100 --max-speed 2 --max-accel 4" sbatch ...   # 100 drones
#   RUN=emu_p5_n150 FORMATIONS=formations/show150.csv ARGS="--room 78,78,38" \
#     EMU_ARGS="--room 78,78,38 --chunk 300 --max-speed 3 --max-accel 6" sbatch ...   # 150 drones
#SBATCH -J swarm_blender
#SBATCH -p short
#SBATCH -N 1
#SBATCH -n 1
#SBATCH -c 8
#SBATCH --gres=gpu:1
#SBATCH --mem=32G
#SBATCH -t 06:00:00
#SBATCH -o logs/%x_%j.out
set -euo pipefail
cd "${SLURM_SUBMIT_DIR:-$(dirname "$0")/..}"
RUN=${RUN:-emu_p5_cbba}
FORMATIONS=${FORMATIONS:-formations/show50.csv}
PY=${PY:-$HOME/miniconda3/envs/cv/bin/python}
BLENDER=${BLENDER:-$HOME/blender-5.1.2-linux-x64/blender}
FF=${FF:-$HOME/miniconda3/envs/cv/bin/ffmpeg}
FONT=${FONT:-$(fc-match -f '%{file}' 'DejaVu Sans:bold' 2>/dev/null || true)}  # set FONT=... if the node has no fonts
# BLENDER_XLIBS=dir: extra X client libs for GPU nodes that lack the ones Blender links against
[[ -n ${BLENDER_XLIBS:-} ]] && export LD_LIBRARY_PATH=$BLENDER_XLIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

if [[ ! -f results/$RUN/trajectory.csv ]]; then
  echo "[sim] results/$RUN missing -> emulator"
  $PY emulator/emu_phase5.py --name "$RUN" --formations "$FORMATIONS" ${EMU_ARGS:-}
fi
OUT=results/$RUN/blender
mkdir -p "$OUT"
START=$(date +%s)
if [[ -z ${ENCODE_ONLY:-} ]]; then
  set +o pipefail
  $BLENDER -b --factory-startup -P tools/blender_render.py -- --run "results/$RUN" --out "$OUT" ${FRAMES:+--frames $FRAMES} ${ARGS:-} 2>&1 \
    | grep -vE "^Fra:|Synchronizing|Updating|Loading render kernels|Saved:|Time:|Remaining"
  rc=${PIPESTATUS[0]}; set -o pipefail
  (( rc == 0 )) || { echo "[render] blender exited with $rc"; exit "$rc"; }
fi
# every frame the range (or the whole video) needs must exist, so a crash can't reach the encode
missing() { local n=0 f; for ((f=$1; f<=$2; f++)); do [[ -f $(printf "$OUT/frame_%04d.png" $f) ]] || ((++n)); done; echo $n; }
[[ ${ARGS:-} == *--preview* ]] && { ls "$OUT"/preview_*.png; exit 0; }
if [[ -n ${FRAMES:-} ]]; then
  m=$(missing ${FRAMES%-*} ${FRAMES#*-}); (( m == 0 )) || { echo "[render] $m frames missing in $FRAMES"; exit 1; }
fi
[[ -n ${FRAMES:-} ]] && { echo "[render] frames $FRAMES done in $(( ($(date +%s) - START) / 60 )) min"; exit 0; }
TOTAL=$($PY -c "import json;print(json.load(open('$OUT/captions.json'))['frames'])")
m=$(missing 1 "$TOTAL"); (( m == 0 )) || { echo "[render] $m of $TOTAL frames missing, not encoding"; exit 1; }
N=$(ls "$OUT"/frame_*.png | wc -l)
echo "[render] $N frames in $(( ($(date +%s) - START) / 60 )) min"

# caption per phase (bottom left) + fixed title (top left)
VF=$($PY - "$OUT/captions.json" "$FONT" <<'EOF'
import json, sys
c = json.load(open(sys.argv[1])); font = sys.argv[2]
style = (f"fontfile={font}:" if font else "") + "fontcolor=white:box=1:boxcolor=0x0b1530aa:boxborderw=14"
f = [f"drawtext={style}:text='Decentralized CBBA  -  {c['drones']} drones  -  {c['speed']:g}x':x=w*0.03:y=h*0.05:fontsize=h*0.032"]
for s in c["captions"]:
    f.append(f"drawtext={style}:text='{s['text']}':x=w*0.03:y=h*0.88:fontsize=h*0.042"
             f":enable='between(t\\,{s['t0']:.2f}\\,{s['t1']:.2f})'")
print(",".join(f))
EOF
)
FPS=$($PY -c "import json;print(json.load(open('$OUT/captions.json'))['fps'])")
$FF -loglevel error -y -framerate "$FPS" -i "$OUT/frame_%04d.png" -vf "$VF" \
  -c:v libx264 -preset slow -crf 18 -pix_fmt yuv420p "$OUT/$RUN.mp4"
$FF -loglevel error -y -i "$OUT/$RUN.mp4" -vf "fps=8,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse" \
  "$OUT/$RUN.gif"
# small README gif (~2-4 MB): the whole show sped up 3.5x at 480 px
$FF -loglevel error -y -i "$OUT/$RUN.mp4" -vf "setpts=PTS/3.5,fps=10,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" \
  "$OUT/${RUN}_small.gif"
ls -la "$OUT"/*.mp4 "$OUT"/*.gif
