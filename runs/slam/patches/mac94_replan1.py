"""mac94 (bold; on mac86): replan every 1 s instead of 2 s. A frontier that opens up (or closes) is acted on 1 s
sooner; path ends reached sooner are replaced sooner. Every safety rule runs every step as before.
    python runs/slam/patches/mac94_replan1.py in.py out.py
"""
import sys
src = open(sys.argv[1], encoding="utf-8").read()
old = "REPLAN_S = 2.0"
assert src.count(old) == 1
src = src.replace(old, "REPLAN_S = 1.0")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
