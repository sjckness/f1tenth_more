import json,re,sys,yaml,collections
sys.path.insert(0,'/tmp/claude-1000/s/622009474469/scratchpad')
from score import *
W={'two':2.,'three':3.,'due':2.,'tre':3.}
def parse(p):
    out=[]
    for f in re.split(r',|\.|\bthen\b|\bpoi\b',p.lower()):
        f=f.strip()
        if not f: continue
        if 'wall' in f or 'muro' in f: out.append({'mode':'straight','guard':'wall','thresh':3.0})
        elif 'left' in f or 'sinistra' in f: out.append({'mode':'turn','dir':'left'})
        elif 'right' in f or 'destra' in f: out.append({'mode':'turn','dir':'right'})
        elif 'person' in f: out.append({'mode':'go_to','target':'person'})
        elif 'chair' in f or 'sedia' in f: out.append({'mode':'go_to','target':'chair'})
        else: out.append({'mode':'straight','guard':'distance','thresh':[v for k,v in W.items() if re.search(r'\b'+k+r'\b',f)][0]})
    return out
rows=json.load(open(S+'trans_raw.json')); r2=json.load(open(S+'trans2_raw.json'))
V=yaml.safe_load(open(D+'data/translation_variants.yaml'))
main=[]
for x in rows:
    s=score(ver[x['id']]['expected'],x['r']); s.update(w=x['w'],id=x['id'],rep=x['rep'],level=ver[x['id']]['level']); main.append(s)
def agg(L):
    n=len(L)
    return {'n':n,'plan_ok':sum(a['plan_ok'] for a in L),'giuste':sum(a['verdict']=='giusta' for a in L),
            'struttura':sum(a['matched']==a['expected']==a['n_got'] for a in L),
            'mosse':sum(a['matched'] for a in L),'attese':sum(a['expected'] for a in L),'verdetti':dict(collections.Counter(a['verdict'] for a in L))}
out={'nota':'A = main; B = tag hil con il prompt porte. 3 ripetizioni per missione.','by_mission':{},'by_level':{},'runs':main}
for w in 'AB':
    out['by_mission'][w]={}
    for i in ver:
        l=[a for a in main if a['w']==w and a['id']==i]
        out['by_mission'][w][i]={**l[0],'reps':len(l),'identiche':len({a['got'] for a in l})==1}
    for lv in ('L5','L7','L10','X'):
        out['by_level'][w+' '+lv]=agg([a for a in main if a['w']==w and a['level']==lv])
it={}
for w in 'AB':
    it[w]={}
    for x in r2:
        if x['set']=='italian' and x['w']==w: it[w][x['id']]=score(ver[x['id']]['expected'],x['r'])
    for lv in ('L5','L7','L10'):
        out['by_level'][f'{w} {lv} italiano']=agg([a for i,a in it[w].items() if ver[i]['level']==lv])
out['italian']=it
sp={}
for x in r2:
    if x['set']=='split_en':
        i=x['id']; k=x['i']; parts=V['split_en'][i]; st=sum(n for _,n in parts[:k])
        sp.setdefault(i,[]).append(score(ver[i]['expected'][st:st+parts[k][1]],x['r']))
out['split']=sp
out['split_summary']={'parti':sum(len(v) for v in sp.values()),'parti_giuste':sum(a['verdict']=='giusta' for v in sp.values() for a in v),
  'parti_struttura':sum(a['matched']==a['expected']==a['n_got'] for v in sp.values() for a in v),
  'missioni_giuste':sum(all(a['verdict']=='giusta' for a in v) for v in sp.values()),'missioni':len(sp),
  'missioni_struttura':sum(all(a['matched']==a['expected']==a['n_got'] for a in v) for v in sp.values()),
  'mosse':sum(a['matched'] for v in sp.values() for a in v),'attese':sum(a['expected'] for v in sp.values() for a in v)}
sw={}
for lang in ('sweep_en','sweep_it'):
    for x in r2:
        if x['set']==lang:
            e=parse(x['prompt']); assert len(e)==int(x['id']),(x['prompt'],e)
            sw.setdefault(lang,{}).setdefault(x['id'],[]).append(score(e,x['r']))
out['sweep']={l:{n:agg(v) for n,v in d.items()} for l,d in sw.items()}; out['sweep_runs']=sw
json.dump(out,open(D+'data/translation.json','w'),indent=1,ensure_ascii=False)
for k,v in out['by_level'].items(): print(k,v)
print('split',out['split_summary'])
for i,v in sp.items(): print(' ',i,[(a['verdict'],f"{a['matched']}/{a['expected']}+{a['extra']}") for a in v])
for l,d in out['sweep'].items():
    for n,v in d.items(): print(l,n,v)
for w in 'AB':
    for i,a in it[w].items(): print('it',w,i,a['verdict'],a['matched'],a['expected'],a['extra'],a['param_wrong'],a['error'][:60])
print('identiche',all(m['identiche'] for w in 'AB' for m in out['by_mission'][w].values()))
