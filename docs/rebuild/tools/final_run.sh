#!/bin/bash
# bash docs/rebuild/tools/final_run.sh <tag> <pc1|pc2|...> <simulators at a time>   final check of one version (finished flights are skipped)
cd "$(dirname "$0")/../../.."
PY=${PY:-python}; unset SLAM_STOP SLAM_ABORT
export SUITE_N=$3
$PY -X utf8 runs/slam/suite.py "final_$2" $($PY docs/rebuild/tools/final_set.py "$1" "$2") > "runs/slam/final_$2_stdout.txt" 2> "runs/slam/final_$2_stderr.txt"
$PY -X utf8 docs/rebuild/tools/final_report.py "$1"
