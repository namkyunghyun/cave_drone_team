"""mac91 (strategy H, goal commitment; on mac86): keep the chased frontier unless another scores 8 m better (was 5).

Why: mac86 e0 detour hot spots (mac_detour.py, 46 runs, s per run off the way home): vertical chamber (150, -180)
~13 s, junction (120, -150) ~9 s, first corridor ~8 s; goals swap every few s there. A larger hysteresis keeps the
course; the survivor's pull and every safety rule are unchanged.
    python runs/slam/patches/mac91_hyst8.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
old = "HYST_M = 5.0 "
assert src.count(old) == 1
src = src.replace(old, "HYST_M = 8.0 ")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
