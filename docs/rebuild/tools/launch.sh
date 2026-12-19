#!/bin/bash
# bash docs/rebuild/tools/launch.sh <bundle> "<tags>" "<seeds>" ["<seeds with error 20>"]   7 simulators at a time;
# prints each finished run, "ALARM" on a failure or a hit >= 1.5 m/s, "DONE" at the end
cd /c/Users/nonel/cave_rebuild
E=/c/Users/nonel/miniforge3/envs/cave-drone; export PATH="$E:$E/Library/bin:$E/Scripts:$PATH" SUITE_N=${SUITE_N:-7}
items=(); names=()
for s in $3; do for t in $2; do items+=("$t=rescue_easy:$s"); names+=("${t}_rescue_easy_s$s"); done; done
for s in $4; do for t in $2; do items+=("$t=rescue_easy:$s:20"); names+=("${t}_rescue_easy_s${s}_e20"); done; done
python -X utf8 runs/slam/suite.py "$1" "${items[@]}" > "runs/slam/$1_stdout.txt" 2> "runs/slam/$1_stderr.txt" &
pid=$!; declare -A seen
while :; do
  alive=1; kill -0 $pid 2>/dev/null || alive=0
  for n in "${names[@]}"; do
    [ -z "${seen[$n]}" ] && [ -f "runs/slam/$n.json" ] && { seen[$n]=1; python -X utf8 -c "
import json,sys; j=json.load(open(sys.argv[1])); h=j['worst_hit_ms'][0]
print(('ALARM ' if not j['success'] or h>=1.5 else '')+sys.argv[2], 'ok' if j['success'] else 'FAIL '+str(j['crash_cause'])+str(j['out_of_course']), j['lap_time_s'], 'hit', h, flush=True)" "runs/slam/$n.json" "$n"; }
  done
  [ $alive = 0 ] && break; sleep 10
done
grep -l "Traceback\|agent error" $(for n in "${names[@]}"; do echo "runs/slam/$n.err"; done) 2>/dev/null | sed 's/^/ERRORS IN /'
echo DONE "${#seen[@]}/${#names[@]}"
