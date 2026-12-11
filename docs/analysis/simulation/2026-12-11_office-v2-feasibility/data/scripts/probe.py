import subprocess,json,sys,time
S='/tmp/claude-1000/s/622009474469/scratchpad'
def run(w,cmd):
    t=time.time()
    p=subprocess.run([S+'/probe.sh',w,cmd],capture_output=True,text=True)
    out=p.stdout+p.stderr
    for l in out.splitlines():
        if l.startswith('RESULT'):
            return json.loads(l.split('RESULT',1)[1].lstrip(': ')),time.time()-t
    return {'status':'NORESULT','out':out[-600:]},time.time()-t
def short(m):
    s=[]
    for x in m:
        k=x.get('mode')
        if k=='straight': s.append(f"S{x.get('guard')[0]}{x.get('thresh')}")
        elif k=='turn': s.append('T'+x['dir'][0].upper())
        elif k=='go_to': s.append('G:'+x['target']+(f"@{x['thresh']}" if 'thresh' in x else ''))
        elif k=='enter_door': s.append('D:'+str(x.get('side')))
        else: s.append(str(x))
    return ' '.join(s)
if __name__=='__main__':
    for l in sys.stdin:
        l=l.strip()
        if not l: continue
        w,cmd=l.split('|',1)
        r,t=run(w,cmd)
        print(w,round(t,1),cmd); 
        raw=r.get('llm_raw'); 
        print('   ',r.get('status'),r.get('error_type'),r.get('attempts'),'n=',r.get('n_moves'),'uns=',r.get('unsupported'))
        ms=r.get('mission',{}).get('moves') if r.get('mission') else None
        if ms: print('    mv',[ (m.get('id') or m.get('type'), m.get('termination',{}).get('type') if isinstance(m.get('termination'),dict) else None) for m in ms])
        print('    raw',json.dumps(raw)[:500], [k for k in r if k not in('mission',)])
