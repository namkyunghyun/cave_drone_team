"""Make extra rescue courses for testing agents.team1 (test tooling: reads map files, the agent never does).

    <cave-drone python> runs/slam/make_courses.py subt simple_cave_02 simple_cave_03   # survivors of imported worlds
    <cave-drone python> runs/slam/make_courses.py gen 101 102 103   # procedural caves (cavesim.cavegen), large

subt  maps/course_sc01_r<k>: the simple_cave_01 cave (same cave as rescue_easy) with survivor rescue_randy_<k>
      as the one target. Mesh files are hard-linked (no copy) when the disk allows.
gen   maps/course_gen<seed>: cavegen --size large, then turned into a rescue course: the target is the survivor
      farthest from the base in a straight line. These caves have no outdoor
      staging area, so there is no GPS and no entrance route.
"""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
MAPS = ROOT / "maps"
RESCUE = {"type": "rescue", "target": 0, "difficulty": "test", "battery_s": 1200.0, "time_s": 1200.0}


def link_or_copy(src, dst):
    if src.is_dir():
        dst.mkdir(exist_ok=True)
        for f in src.iterdir():
            link_or_copy(f, dst / f.name)
        return
    if dst.exists():
        return
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def subt(worlds=("simple_cave_01",)):
    """One rescue course per survivor of each imported SubT world (cavesim.subt_import <world>)."""
    for world in worlds:
        src = MAPS / world
        meta = json.loads((src / "map.json").read_text(encoding="utf-8"))
        arts = json.loads((src / "truth.json").read_text(encoding="utf-8"))["artifacts"]
        tag = {"simple_cave_01": "sc01", "simple_cave_02": "sc02", "simple_cave_03": "sc03"}.get(world, world)
        for a in arts:
            if a["type"] != "survivor" or (world == "simple_cave_01" and a["name"] == "rescue_randy_4"):
                continue                                   # simple_cave_01 / randy_4 is rescue_easy itself
            k = a["name"].split("_")[-1]
            out = MAPS / f"course_{tag}_r{k}"
            out.mkdir(exist_ok=True)
            for f in src.iterdir():
                if f.name not in ("map.json", "truth.json"):
                    link_or_copy(f, out / f.name)
            m = dict(meta, mission=dict(RESCUE))
            (out / "map.json").write_text(json.dumps(m, indent=1), encoding="utf-8")
            (out / "truth.json").write_text(json.dumps({"artifacts": [dict(a, id=0)]}, indent=1), encoding="utf-8")
            d = np.linalg.norm(np.subtract(a["pos"], meta["base"]))
            print(f"{out.name}: survivor {a['name']} at {a['pos']}, straight line from base {d:.0f} m")


def gen(seeds):
    py = sys.executable
    for s in seeds:
        name = f"course_gen{s}"
        out = MAPS / name
        if not (out / "map.json").exists():
            subprocess.run([py, "-m", "cavesim.cavegen", "--size", "large", "--seed", str(s), "--name", name],
                           cwd=ROOT, check=True)
        meta = json.loads((out / "map.json").read_text(encoding="utf-8"))
        arts = json.loads((out / "truth.json").read_text(encoding="utf-8"))["artifacts"]
        surv = [a for a in arts if a["type"] == "survivor"]
        if "original_artifacts" not in meta:
            meta["original_artifacts"] = arts
        dist = [float(np.linalg.norm(np.subtract(a["pos"], meta["base"]))) for a in surv]   # straight line
        ok = list(range(len(surv)))
        k = max(ok, key=lambda i: dist[i])
        meta["mission"] = dict(RESCUE)
        (out / "map.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
        (out / "truth.json").write_text(json.dumps({"artifacts": [dict(surv[k], id=0)]}, indent=1), encoding="utf-8")
        print(f"{name}: target survivor at {surv[k]['pos']}, straight line from base {dist[k]:.0f} m "
              f"(other survivors: {[round(dist[i]) for i in ok if i != k]})")


if __name__ == "__main__":
    if sys.argv[1] == "subt":
        subt(sys.argv[2:] or ("simple_cave_01",))
    else:
        gen([int(s) for s in sys.argv[2:]])
