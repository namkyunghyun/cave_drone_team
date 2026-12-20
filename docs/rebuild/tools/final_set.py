"""The final check of one version: which flights. python final_set.py <tag> [known|v96|fresh|pc1|pc2|all]  -> items for runs/slam/suite.py
known: the professor's seeds 0-9 with error 0 and 20, and every seed that once failed, stuck or was slow here.
fresh: 150 random seeds (fixed draw, none flown before in the rebuild) with error 0 and the same 150 with error 20.
v96: the seeds main's v96 (w95b, the same flights but for 87294) has flown, with the same error: a direct comparison.
pc1 / pc2: the whole set split over two computers (pc1 takes known and v96)."""
import random, re, sys
from pathlib import Path
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
tag, part = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "all"
HARD0 = [11, 41, 148, 151, 161, 179, 97, 1, 17]
HARD20 = [50, 58, 61, 75, 83, 91, 107, 123, 131, 132, 141, 144, 145, 146, 147, 156, 157, 158, 160, 65, 8559, 43651, 5999, 19735, 61389, 86301, 33449]
F = D.parents[1] / "docs" / "rebuild" / "tools" / "final_seeds.txt"
if not F.exists():
    used = {int(m[1]) for p in D.glob("*_s*.json") if (m := re.search(r"_s(\d+)(_e20)?(_na)?\.json$", p.name))}
    F.write_text(" ".join(map(str, random.Random(20261220).sample([s for s in range(1000, 100000) if s not in used], 150))) + "\n")
fresh = [int(x) for x in F.read_text().split()]
K = [(s, 0) for s in range(10)] + [(s, 20) for s in range(10)] + [(s, 0) for s in HARD0 if s > 9] + [(s, 20) for s in HARD20]
R = [it for s in fresh for it in ((s, 0), (s, 20))]
V = sorted({(int(m[1]), 20 if m[2] else 0) for p in D.glob("w9[56]*_rescue_easy_s*.json") if (m := re.search(r"_s(\d+)(_e20)?\.json$", p.name))})
V = [x for x in V if x not in K]; R = [x for x in R if x not in V]
cut = max(0, (len(K) + len(V) + len(R)) // 2 - len(K) - len(V))
print(" ".join(f"{tag}=rescue_easy:{s}" + (f":{e}" if e else "") for s, e in {"known": K, "v96": V, "fresh": R, "pc1": K + V + R[:cut], "pc2": R[cut:], "all": K + V + R}[part]))
