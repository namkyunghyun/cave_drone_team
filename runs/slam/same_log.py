# usage (in runs/slam): python same_log.py <tagA_file_stem> <tagB_file_stem>   e.g. w74_rescue_easy_s6 w83_rescue_easy_s6
# tick-by-tick identity of two flight logs (all columns but plan_ms) + result json
import csv,json,sys
a,b=sys.argv[1],sys.argv[2]
A=list(csv.reader(open(a+'.csv')));B=list(csv.reader(open(b+'.csv')))
h=A[0];skip=h.index('plan_ms')
diff=next((i for i,(x,y) in enumerate(zip(A,B)) if [v for j,v in enumerate(x) if j!=skip]!=[v for j,v in enumerate(y) if j!=skip]),None)
ja,jb=json.load(open(a+'.json')),json.load(open(b+'.json'))
keys=['success','lap_time_s','rescued_at_s','worst_hit_ms','collisions','crashed','out_of_course']
print(b,'vs',a,'| rows',len(A),len(B),'| first differing row',diff,'| json same' if all(ja[k]==jb[k] for k in keys) else '| json DIFF',[(k,ja[k],jb[k]) for k in keys if ja[k]!=jb[k]])
