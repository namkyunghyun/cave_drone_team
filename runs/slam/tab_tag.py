# usage (in runs/slam): PYTHONIOENCODING=utf-8 python tab_tag.py w74   -> summary + per-seed tables of one tag
import json,glob,statistics as S,sys
tag=sys.argv[1]
def rows(e20):
    R=[]
    for f in glob.glob(f'{tag}_rescue_easy_s*.json'):
        if f.endswith('_e20.json')!=e20: continue
        s=int(f.split('_s')[-1].split('_')[0].split('.')[0]); d=json.load(open(f))
        R.append((s>9,s,d['success'],d['lap_time_s'],list(d['rescued_at_s'].values())[0] if d['rescued_at_s'] else None,max(d['worst_hit_ms'] or [0])))
    return sorted(R)
summ=[]
for e20,name in ((False,'오차 0'),(True,'오차 20')):
    R=rows(e20); L=[r[3] for r in R]
    summ.append(f"| {name} | {len(R)} | {sum(r[2] for r in R)}/{len(R)} | {sum(x>400 for x in L)} | {sum(x>350 for x in L)} | {S.median(L):.1f} | {max(L):.1f} | {max(r[5] for r in R):.2f} |")
print("\n".join(summ)); print("@@")
for e20 in (False,True):
    for r in rows(e20):
        print(f"| {r[1]} | {'성공' if r[2] else '실패'} | {r[3]:.1f} | {r[4]:.1f} | {r[5]:.2f} |")
    print("@@")
