#!/usr/bin/env bash
# One-shot setup for the GEM E4 sidewalk sim (macOS Apple Silicon or Linux).
# Creates .venv (Python 3.10), clones MetaUrban at a pinned commit, builds its ORCA
# module against the venv's Python, and pulls the free "tiny" asset pack.
#
#   bash setup.sh            # tiny assets (no license form; stand-in pedestrians)
#   bash setup.sh --full     # full assets: fill https://forms.office.com/r/tFBRFk7u4E
#                            # first — the script prompts for the code it emails you
set -euo pipefail
cd "$(dirname "$0")"
METAURBAN_COMMIT=6b8ff9a   # 2025-08-15, the commit this sim was built and tested on

command -v uv >/dev/null || { echo "install uv: https://docs.astral.sh/uv/"; exit 1; }

[ -d metaurban_upstream ] || git clone https://github.com/metadriverse/metaurban.git metaurban_upstream
git -C metaurban_upstream fetch --depth 1 origin "$METAURBAN_COMMIT" 2>/dev/null || true
git -C metaurban_upstream checkout -q "$METAURBAN_COMMIT" 2>/dev/null || echo "warn: could not pin $METAURBAN_COMMIT, using checkout as-is"

[ -d .venv ] || uv venv --python 3.10 .venv
uv pip install --python .venv/bin/python -e ./metaurban_upstream \
  "numpy<2" torch torchvision stable_baselines3 imitation "gdown==5.2.0" \
  cmake "pybind11[global]" scikit-image scipy opencv-python matplotlib onnx onnxruntime pyyaml
# the cart runtime: the sim's Jetson-side modules are aliases of it (gemsys/dbw.py etc.)
uv pip install --python .venv/bin/python onnx2torch
uv pip install --python .venv/bin/python --no-deps -e ../../Software/gem_drive

# ORCA pedestrian planner (C++). Must link against the venv's Python, not conda/system.
VPY="$PWD/.venv/bin/python"
( cd metaurban_upstream/metaurban/orca_algo && rm -rf build && mkdir build && cd build \
  && PATH="$PWD/../../../../.venv/bin:$PATH" cmake -DCMAKE_BUILD_TYPE=Release -DFULL_OUTPUT_FLAG=OFF \
       -DFULL_LOG_FLAG=OFF -DMAPF_LOG_FLAG=OFF -DPython_EXECUTABLE="$VPY" .. >/dev/null \
  && make -j8 >/dev/null )

if [ "${1:-}" = "--full" ]; then
  .venv/bin/python -m metaurban.pull_asset --update
else
  [ -f metaurban_upstream/metaurban/assets/version.txt ] || .venv/bin/python -m metaurban.pull_asset --tiny
  # the tiny pack omits two sidewalk textures the code loads unconditionally:
  T=metaurban_upstream/metaurban/assets/textures/sidewalk
  for n in herringbone_brick square_tiles; do
    [ -f "$T/${n}_diff_4k.jpg" ] || cp "$T/concrete_layers_02_diff_4k.jpg" "$T/${n}_diff_4k.jpg"
    [ -f "$T/${n}_nor_gl_4k.jpg" ] || cp "$T/concrete_layers_02_nor_gl_4k.jpg" "$T/${n}_nor_gl_4k.jpg"
  done
fi

.venv/bin/python -c "import metaurban, gemsw.cart; print('sidewalk sim ready')"
