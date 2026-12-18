"""mac95 (on mac89): the small-opening penalty only with target error 0 (target_error_m is in the official info).

Why: mac89 cut error-0 laps by 8-13 s (Mac and Windows) but with error 20 a changed approach can pass the survivor
outside the detector's +-60 deg: 53133 317.1 -> 425.5 s (search 31 -> 113 s), 86301 412.6 -> 400.1. Error 20 keeps
mac86's flight (the v83 time path is split the same way). Error 0 flies exactly as mac89, error 20 exactly as mac86.
    python runs/slam/patches/mac95_ig_error0_only.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
old = """                s += IG_W * max(0.0, 1.0 - e.get("n", IG_N) / IG_N)   # a crevice, not a passage mouth"""
assert src.count(old) == 1
src = src.replace(old, """                if self.terr < 0.01:                 # error 20: mac86's choice (a new approach missed the survivor)
                    s += IG_W * max(0.0, 1.0 - e.get("n", IG_N) / IG_N)   # a crevice, not a passage mouth""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
