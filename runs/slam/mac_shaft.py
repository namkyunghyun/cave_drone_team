# usage: python mac_shaft.py tagA tagB [e20] -> per seed: shaft (x 138-162, y -192..-158) explore/back time, explore time, lap
import csv,glob,sys,json
A,B=sys.argv[1],sys.argv[2]; suf="_e20" if len(sys.argv)>3 else ""
def m(f):
    R=list(csv.DictReader(open(f)))
    inn=lambda a: 138<float(a["x"])<162 and -192<float(a["y"])<-158
    se=sum(0.1 for a in R if a["phase"]=="explore" and inn(a)); sb=sum(0.1 for a in R if a["phase"]=="back" and inn(a))
    ex=sum(0.1 for a in R if a["phase"]=="explore"); return se,sb,ex,float(R[-1]["t"])
print("seed   shaftA shaftB  explA explB  lapA  lapB")
for f in sorted(glob.glob(f"{B}_rescue_easy_s*{suf}.csv")):
    if not suf and f.endswith("_e20.csv"): continue
    g=A+f[len(B):]
    try: a=m(g); b=m(f)
    except Exception: continue
    print(f"{f.split('_s')[1][:-4]:>6} {a[0]:6.1f} {b[0]:6.1f} {a[2]:6.1f} {b[2]:6.1f} {a[3]:6.1f} {b[3]:6.1f}")
