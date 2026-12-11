"""Section 6: run llm_planner_node --dry-run on every prompt, 3 times, configs A (main) and B (archive, doors)."""
import json,sys,time,yaml,subprocess,urllib.request
sys.path.insert(0,'/tmp/claude-1000/s/622009474469/scratchpad')
sys.path.insert(0,'/home/andreas/code/ws/f1tenth/f1tenth_more/.claude/worktrees/office-v2-plan/sim/isaac/tools')
from probe import run
D='/home/andreas/code/ws/f1tenth/f1tenth_more/.claude/worktrees/office-v2-plan/docs/analysis/simulation/2026-12-11_office-v2-feasibility/'
import os
ver=json.load(open(D+'data/verdicts.json'))['missions']
out='/tmp/claude-1000/s/622009474469/scratchpad/trans_raw.json'
rows=json.load(open(out)) if os.path.exists(out) else []
done={(r['w'],r['id'],r['rep']) for r in rows}
for rep in range(3):
  for w in 'AB':
    for m in ver:
      if (w,m['id'],rep) in done: continue
      r,t=run(w,m['prompt'])
      mi=r.pop('mission',None)
      r['mission_moves']=[x.get('id') for x in (mi or {}).get('moves',[])]
      rows.append({'w':w,'id':m['id'],'rep':rep,'wall_s':round(t,2),'r':r})
      json.dump(rows,open(out,'w'))
      print(w,m['id'],rep,r.get('status'),r.get('n_moves'),round(t,1),flush=True)
