#!/usr/bin/env python3
"""v4: are large localisation errors (> 1 m in a goal) caused by robot-robot
contact, or by the teleport after a failed goal? Reads data/logs/v4*_robot*.json
and _tracks.csv."""
import json, csv, glob, re, sys
import numpy as np
sys.path.insert(0,'src/wh_bench')
from wh_bench.fleet_metrics import pair_gaps
rows=[]
for pre in sorted([p for p in glob.glob('data/logs/v4*_n*_seed*_robot1.json') if 'smoke' not in p]):
    pre=pre[:-len('_robot1.json')]
    n=int(re.search(r'_n(\d+)_',pre).group(1))
    tr={};win={};runs={}
    for k in range(1,n+1):
        runs[k]=json.load(open(f'{pre}_robot{k}.json'))['goals']
        t=[(int(r['goal']),float(r['t']),float(r['x']),float(r['y']),float(r['yaw'])) for r in csv.DictReader(open(f'{pre}_robot{k}_tracks.csv'))]
        tr[f'robot{k}']=[x[1:] for x in t]
        w={}
        for g,ti,*_ in t: w.setdefault(g,[ti,ti]); w[g][1]=ti
        win[k]=w
    if n>1:
        grid,gaps=pair_gaps(tr)
    for k in range(1,n+1):
        for g in runs[k]:
            i=g['i']; big=g['loc_max_m']>1.0
            prev_reset = i>0 and not runs[k][i-1]['success']
            contact=False
            if n>1 and i in win[k]:
                a,b=win[k][i]; m=(grid>=a)&(grid<=b)
                for (p,q),gg in gaps.items():
                    if f'robot{k}' in (p,q) and np.nanmin(np.where(m,gg,np.inf))<0.02: contact=True
            rows.append((n,big,prev_reset,contact,g['success']))
import collections
c=collections.Counter((r[1],r[2],r[3]) for r in rows)
tot=len(rows); bigs=sum(r[1] for r in rows)
print('goals',tot,'loc_max>1m',bigs)
for key,v in sorted(c.items()): print('big=%s after_reset=%s contact=%s : %d'%(key+(v,)))
for n in sorted(set(r[0] for r in rows)):
    R=[r for r in rows if r[0]==n]; B=[r for r in R if r[1]]
    print(n,'goals',len(R),'big',len(B),'big&contact',sum(r[3] for r in B),'big&after_reset',sum(r[2] for r in B),'big&neither',sum(1 for r in B if not r[2] and not r[3]), 'contact goals',sum(r[3] for r in R))
