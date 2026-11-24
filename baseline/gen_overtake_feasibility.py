#!/usr/bin/env python3
"""Writes fixtures/overtake_feasible.json for crates/unicorn-overtake/examples/overtake_fix_eval.rs.

Is there any point satisfying a recorded problem's constraints? The nonsmooth rows become linear
once a passing side is fixed, and the consecutive-points rows force one side for all obstacle points, so
both uniform sides are tried. The equality rows are relaxed to |.| <= 0.02, the hull of their solution
set, so 'infeasible' here is a proof for the original problem and 'feasible' is only necessary.
"""
import json,numpy as np
from scipy.optimize import linprog
d=json.load(open('fixtures/overtake_golden.json'))
tot=fea=0;st={};byst={}
def feasible(s,sign,signed=False):
    x0=s['x0'];n=len(x0);A=[];b=[];ds=s['delta_s']
    def le(r,v): A.append(r);b.append(v)
    def row(**k):
        r=[0.]*n
        for i,c in k.items(): r[int(i[1:])]=c
        return r
    dd=s['desired_dd'] if signed else abs(s['desired_dd'])
    r=[0.]*n;r[0]=1;le(r,s['current_d']+.02);le([-a for a in r],-s['current_d']+.02)
    for i in (n-2,n-1):
        r=[0.]*n;r[i]=1;le(r,.02);le([-a for a in r],.02)
    r=[0.]*n;r[1]=1;r[0]=-1;le(r,dd+.02);le([-a for a in r],-dd+.02);le(r,ds);le([-a for a in r],ds)
    kl=abs(.318*9.81/((s['vx']+1e-6)**2))*ds*ds
    for i in range(n-2):
        r=[0.]*n;r[i]=1;r[i+1]=-2;r[i+2]=1;le(r,kl);le([-a for a in r],kl)
    sd=1 if s['side']=='left' else -1
    for i in range(n):
        r=[0.]*n;r[i]=-sd;le(r,0.)
    for k,i in enumerate(s['indices']):
        i=int(i);r=[0.]*n;r[i]=-sign;le(r,-sign*s['center'][k]-s['min_dist'][k])
    res=linprog([0.]*n,A_ub=A,b_ub=b,bounds=[tuple(x) for x in s['bounds']],method='highs')
    return res.status==0
rows={};out=[]
for c in d['sqp']:
    for t in c['ticks']:
        s=t['out']['solve']
        if not s or 'status' not in s:
            out.append(None);continue
        f=feasible(s,1) or feasible(s,-1)
        g=feasible(s,1,True) or feasible(s,-1,True)
        out.append([bool(f),bool(g)])
        k=('feasible' if f else 'infeasible', 'ok' if s['status']==0 else 'fail')
        rows[k]=rows.get(k,0)+1
print(rows, 'feasible with signed dd', sum(1 for o in out if o and o[1]))
json.dump(out,open('fixtures/overtake_feasible.json','w'))
