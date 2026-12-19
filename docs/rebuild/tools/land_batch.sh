#!/bin/bash
# bash docs/rebuild/tools/land_batch.sh <out dir name> <first seed> <chunks of 30> "<label=snapshot tag[,NAME=value...]>" ...
# landing test, 7 at a time, then one summary line per label and the pairing with the first label
cd /c/Users/nonel/cave_rebuild
E=/c/Users/nonel/miniforge3/envs/cave-drone; export PATH="$E:$E/Library/bin:$E/Scripts:$PATH"
export O=runs/slam/$1; mkdir -p $O; s0=$2; n=$3; shift 3
for k in $(seq 0 $((n - 1))); do for v in "$@"; do echo "$v $((s0 + 30 * k))"; done; done | xargs -P 7 -L 1 bash -c '
  l=${0%%=*}; IFS=, read -r -a a <<< "${0#*=}"
  python -X utf8 runs/slam/land_test.py runs/slam/snapshots/team1_${a[0]}.py $1 30 "${a[@]:1}" > $O/${l}_$1.txt 2> $O/${l}_$1.err || echo "CHUNK FAILED $l $1"'
python -X utf8 - $O "$@" <<'PY'
import glob, re, sys, numpy as np
O, L = sys.argv[1], [v.split("=")[0] for v in sys.argv[2:]]; R = {}
for t in L:
    d = {}
    for f in glob.glob(f"{O}/{t}_[0-9]*.txt"):
        for l in open(f, encoding="utf-8"):
            m = re.match(r"seed (\d+): (\S+) ([\d.]+) m from base, hit ([\d.]+) .*home_s (\S+)", l)
            if m: d[int(m[1])] = (m[2], float(m[3]), float(m[4]), float(m[5]) if m[5] != "None" else np.nan)
    R[t] = d; x = np.array([v[1] for v in d.values()]); h = np.array([v[3] for v in d.values()])
    q = np.array([d[s][3] - R[L[0]][s][3] for s in d if s in R[L[0]]])
    print(t, "n", len(d), "not landed", [(s, v[0]) for s, v in d.items() if v[0] != "landed"], "outside 3 m", [s for s in d if d[s][1] > 3],
          ">1.5 m", int((x > 1.5).sum()), "dist mean %.2f max %.2f" % (x.mean(), x.max()), "hit max %.2f" % max(v[2] for v in d.values()),
          "home s mean %.2f p90 %.1f max %.1f" % (np.nanmean(h), np.nanpercentile(h, 90), np.nanmax(h)), "vs %s %+.2f +- %.2f" % (L[0], np.nanmean(q), np.nanstd(q, ddof=1) / len(q) ** .5))
print("DONE")
PY
