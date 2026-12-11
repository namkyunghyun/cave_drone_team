#!/usr/bin/env bash
# One-time setup on macOS / Linux. Needs Miniforge (mamba + conda), run from inside the cloned folder:
#     bash setup_unix.sh
set -e
cd "$(dirname "$0")"
# mamba ships with Miniforge; plain "conda env create" hits a launcher bug in conda 26.x.
mamba env create -f environment.yml -y || mamba env update -n cave-drone -f environment.yml -y
eval "$(conda shell.bash hook)"
conda activate cave-drone
python -m cavesim.check
