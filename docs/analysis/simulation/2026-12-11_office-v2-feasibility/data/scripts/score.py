import json,yaml,sys,os,collections,subprocess,urllib.request
S='/tmp/claude-1000/s/622009474469/scratchpad/'
D='/home/andreas/code/ws/f1tenth/f1tenth_more/.claude/worktrees/office-v2-plan/docs/analysis/simulation/2026-12-11_office-v2-feasibility/'
ver={m['id']:m for m in json.load(open(D+'data/verdicts.json'))['missions']}
def plan_of(r):
    # accepted: what would run. Refused: the FIRST answer, before the retries' feedback bent it.
    rej=r.get('rejections') or []
    raw=r.get('llm_raw') if r.get('status')=='ok' or not rej else (rej[0].get('intent') or rej[0].get('llm_raw'))
    try: o=json.loads(raw) if isinstance(raw,str) else raw
    except Exception: return None,None
    if isinstance(o,list): return o,[]
    return (o or {}).get('plan'),(o or {}).get('unsupported')
def key(p):
    m=p.get('mode')
    return {'straight':('straight',p.get('guard')),'turn':('turn',p.get('dir')),'go_to':('go_to',p.get('target')),'enter_door':('door',p.get('side'))}.get(m,(m,))
def param_ok(e,g):
    a,b=e.get('thresh'),g.get('thresh')
    if e['mode']=='straight' and e['guard']=='wall' and a==3.0: return b is None or 2.5<=b<=3.5
    return a==b or (a is not None and b is not None and abs(a-b)<.01)
def lcs(e,g):
    n,m=len(e),len(g); t=[[0]*(m+1) for _ in range(n+1)]
    for i in range(n-1,-1,-1):
        for j in range(m-1,-1,-1):
            t[i][j]=t[i+1][j+1]+1 if key(e[i])==key(g[j]) else max(t[i+1][j],t[i][j+1])
    i=j=0; pairs=[]
    while i<n and j<m:
        if key(e[i])==key(g[j]) and t[i][j]==t[i+1][j+1]+1: pairs.append((i,j)); i+=1;j+=1
        elif t[i+1][j]>=t[i][j+1]: i+=1
        else: j+=1
    return pairs
def score(exp,r):
    got,uns=plan_of(r); got=got or []; uns=uns or []
    pr=lcs(exp,got); ok=r.get('status')=='ok'
    par=[(exp[i],got[j]) for i,j in pr if not param_ok(exp[i],got[j])]
    struct=len(pr)==len(exp)==len(got)
    v=('rifiutata' if not ok else 'chiede conferma' if uns else 'giusta' if struct and not par else 'soglia sbagliata' if struct else 'sbagliata')
    return {'verdict':v,'plan_ok':ok,'expected':len(exp),'matched':len(pr),'extra':len(got)-len(pr),'n_got':len(got),
            'param_wrong':len(par),'attempts':r.get('attempts'),'secs':(r.get('latency') or {}).get('llm_s') or r.get('plan_seconds'),
            'got':json.dumps({'plan':got,'unsupported':uns},ensure_ascii=False),'error':(r.get('error_message') or '')[:200]}
if __name__=='__main__':
    rows=json.load(open(S+'trans_raw.json'))
    by={}; same={}
    allr=[]
    for x in rows:
        s=score(ver[x['id']]['expected'],x['r']); s.update(w=x['w'],id=x['id'],rep=x['rep']); allr.append(s)
        by.setdefault(x['w'],{}).setdefault(x['id'],[]).append(s)
    for w in by:
        print('==',w)
        for i,l in by[w].items():
            s=l[0]; print(f"{i:6s} {s['verdict']:16s} {s['matched']}/{s['expected']} +{s['extra']} par{s['param_wrong']} att{s['attempts']} {s['secs']}s reps={len(l)} identiche={len(set(a['got'] for a in l))==1} {s['error'][:90]}")
        for lv in ('L5','L7','L10','X'):
            L=[l for i,l in by[w].items() if ver[i]['level']==lv]
            f=[a for l in L for a in l]
            if f: print('   ',lv,'plan_ok',sum(a['plan_ok'] for a in f),'/',len(f),'giuste',sum(a['verdict']=='giusta' for a in f),'mosse',sum(a['matched'] for a in f),'/',sum(a['expected'] for a in f), collections.Counter(a['verdict'] for a in f))
    json.dump(allr,open(S+'scored.json','w'))
