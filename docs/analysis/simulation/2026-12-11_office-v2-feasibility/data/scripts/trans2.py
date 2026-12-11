"""Diagnostics: Italian prompts (A and B), split commands, length sweep (A). One run each (temp 0)."""
import json,sys,yaml,os
sys.path.insert(0,'/tmp/claude-1000/s/622009474469/scratchpad')
from probe import run
D='/home/andreas/code/ws/f1tenth/f1tenth_more/.claude/worktrees/office-v2-plan/docs/analysis/simulation/2026-12-11_office-v2-feasibility/'
V=yaml.safe_load(open(D+'data/translation_variants.yaml'))
out='/tmp/claude-1000/s/622009474469/scratchpad/trans2_raw.json'
rows=json.load(open(out)) if os.path.exists(out) else []
jobs=[]
for w in 'AB':
    for k,p in V['italian'].items(): jobs.append((w,'italian',k,0,p))
for k,parts in V['split_en'].items():
    for i,(p,n) in enumerate(parts): jobs.append(('B','split_en',k,i,p))
for lang in ('sweep_en','sweep_it'):
    for n,ps in V[lang].items():
        for i,p in enumerate(ps): jobs.append(('A',lang,str(n),i,p))
done={(r['w'],r['set'],r['id'],r['i']) for r in rows}
for w,s,k,i,p in jobs:
    if (w,s,k,i) in done: continue
    r,t=run(w,p); r.pop('mission',None)
    rows.append({'w':w,'set':s,'id':k,'i':i,'prompt':p,'r':r}); json.dump(rows,open(out,'w'))
    print(w,s,k,i,r.get('status'),r.get('n_moves'),round(t,1),flush=True)
