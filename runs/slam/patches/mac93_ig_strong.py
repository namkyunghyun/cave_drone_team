"""mac93 (bold H; on mac89): information gain twice as strong and over a wider ball: IG_W 10 -> 20 m, IG_R 3 -> 4 m,
IG_N 30 -> 50. If small openings are the detours, punish them harder. Safety rules untouched.
    python runs/slam/patches/mac93_ig_strong.py in.py out.py
"""
import sys
src = open(sys.argv[1], encoding="utf-8").read()
old = "IG_R, IG_N, IG_W = 3.0, 30, 10.0"
assert src.count(old) == 1
src = src.replace(old, "IG_R, IG_N, IG_W = 4.0, 50, 20.0")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
