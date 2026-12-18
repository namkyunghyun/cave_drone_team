# usage (in runs/slam): python phase_time.py w74 [e20]   -> time / distance per phase (enter, explore, search, back, land)
import csv,glob,json,sys,math,statistics as S
tag=sys.argv[1]; e20=len(sys.argv)>2
agg={}
for f in sorted(glob.glob(f'{tag}_rescue_easy_s*.csv')):
    if f.endswith('_e20.csv')!=e20: continue
    R=list(csv.DictReader(open(f)))
    d=json.load(open(f[:-4]+'.json')); resc=list(d['rescued_at_s'].values())[0]
    seg={}
    for a,b in zip(R,R[1:]):
        t=float(a['t']); ph=a['phase']
        if ph=='explore' and a['kind'] in('search','target'): ph='search'
        if ph=='home' : ph='land'
        s=seg.setdefault(ph,[0,0,0,0,0,0])
        dx=math.hypot(float(b['x'])-float(a['x']),float(b['y'])-float(a['y'])); dz=abs(float(b['z'])-float(a['z']))
        v=math.hypot(float(a['vx']),float(a['vy']))
        s[0]+=0.1; s[1]+=dx; s[2]+=dz; s[3]+=0.1*(v<1.0); s[4]+=0.1*(v>=2.8); s[5]+=0.1*(1.0<=v<2.8)
    for k,s in seg.items(): agg.setdefault(k,[]).append(s)
print('phase  n  time  xy_m  z_m  v_avg  t<1m/s  t>=2.8  t1-2.8 (medians)')
for k,L in agg.items():
    m=lambda i:S.median([x[i] for x in L])
    print(f'{k:8}{len(L):3}{m(0):7.1f}{m(1):7.0f}{m(2):6.0f}{m(1)/m(0):6.2f}{m(3):7.1f}{m(4):7.1f}{m(5):7.1f}')
