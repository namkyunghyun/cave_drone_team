import csv, json, itertools, sys, numpy as np
tag=sys.argv[1]
for s in [int(x) for x in sys.argv[2:]]:
    try: r=json.load(open(f"runs/slam/{tag}_s{s}.json"))
    except FileNotFoundError: print(f"s{s} not done"); continue
    rows=list(csv.DictReader(open(f"runs/slam/{tag}_s{s}.csv")))
    t=np.array([float(x["t"]) for x in rows]); ph=np.array([x["phase"] for x in rows])
    hp=[ph[min(np.searchsorted(t,h[0]),len(t)-1)] for h in r.get("hits",[])]
    print(f"s{s} success={r['success']} lap={r['lap_time_s']} rescued={r['rescued_at_s']} hits={r['collisions'][0]} worst={r['worst_hit_ms'][0]} batt_dead={r['battery_dead']}")
    print("   phases", [(str(k),round(len(list(g))/10)) for k,g in itertools.groupby(ph)], " hits/phase", {str(p):hp.count(p) for p in set(hp)})
    for p in ("explore","back"):
        b=[x for x in rows if x["phase"]==p]
        if len(b)<2: continue
        P=np.array([[float(x[k]) for k in "xyz"] for x in b]); sp=np.linalg.norm(np.diff(P,axis=0),axis=1)*10
        print(f"   {p}: flown {sp.sum()/10:.0f} m, mean {sp.mean():.2f} m/s, stopped {(sp<0.3).sum()/10:.0f}s")
