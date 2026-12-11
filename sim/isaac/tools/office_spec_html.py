#!/usr/bin/env python3
"""Write the interactive floor plan of a layout spec: one self-contained HTML file.

    sim/isaac/tools/office_spec_html.py DATA_DIR OUT.html

DATA_DIR holds map_geo.json and verdicts.json (office_missions.py --spec ... --json DATA_DIR)
and, if present, translation.json (the LLM dry-run results). Everything is inlined: a file://
page cannot fetch its neighbours.
"""
import json
import os
import sys

PAGE = r'''<!DOCTYPE html>
<html lang="it"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Office v2: pianta e missioni</title>
<style>
:root{--bg:#f2f1ee;--panel:#fff;--ink:#1b1d1f;--ink2:#5a6066;--ink3:#82898f;--line:#d8d6d0;--line2:#e9e7e2;
 --accent:#b3541e;--corr:#eceae5;--room:#e0ddd5;--open:#e3e8e0;--wall:#3b4046;--glass:#6aa3b8;--chair:#1f7a5a;--couch:#2b6cb0;
 --other:#b9b2a4;--door:#c99a1e;--light:#d8b23a;--person:#7a3fa0;--ok:#1f7a4d;--warn:#9a6a10;--bad:#9c3028;
 --fb:system-ui,-apple-system,"Segoe UI",sans-serif;--fm:ui-monospace,"Cascadia Mono",Menlo,monospace}
@media (prefers-color-scheme:dark){:root{--bg:#15171a;--panel:#1d2024;--ink:#e8e9ea;--ink2:#a7afb6;--ink3:#838c94;--line:#343a41;
 --line2:#262a30;--accent:#e8873f;--corr:#23282d;--room:#2b3137;--open:#26302b;--wall:#98a2aa;--glass:#5c9fc0;--chair:#4cc295;--couch:#6aa8e8;
 --other:#5d646b;--door:#e5bb4a;--light:#cdb04a;--person:#b682dd;--ok:#54c98a;--warn:#e0ad4a;--bad:#e8766a;color-scheme:dark}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.5 var(--fb)}
.wrap{max-width:1240px;margin:0 auto;padding:24px 16px 56px}h1{font-size:1.6rem;margin:0}h2{font-size:1.1rem;margin:34px 0 8px}
.lede{color:var(--ink2);max-width:75ch;margin:8px 0 0}.grid{display:grid;grid-template-columns:minmax(0,1fr) 380px;gap:14px;margin-top:16px}
@media(max-width:960px){.grid{grid-template-columns:minmax(0,1fr)}}
.box{background:var(--panel);border:1px solid var(--line);border-radius:6px;min-width:0}
.tabs{display:flex;flex-wrap:wrap;gap:6px;padding:10px;border-bottom:1px solid var(--line);align-items:center}
.tabs small{color:var(--ink3);font:12px var(--fm);margin-left:8px}
.tab{border:1px solid var(--line);background:none;color:var(--ink2);font:12px var(--fm);padding:5px 9px;border-radius:4px;cursor:pointer}
.tab[aria-pressed=true]{background:var(--ink);color:var(--panel);border-color:var(--ink)}.tab.no{border-style:dashed;color:var(--bad)}
.tab.no[aria-pressed=true]{background:var(--bad);color:#fff}.tab:focus-visible,label:focus-within{outline:2px solid var(--accent);outline-offset:2px}
svg{display:block;width:100%;height:auto}.opts{display:flex;flex-wrap:wrap;gap:6px 14px;padding:10px;border-top:1px solid var(--line);font:12px var(--fm);color:var(--ink2)}
.opts label{display:inline-flex;gap:5px;align-items:center;cursor:pointer}.sw{width:11px;height:11px;border-radius:2px;display:inline-block}
.side{padding:14px}.prompt{font-size:1rem;margin:4px 0 10px}.pill{font:11px var(--fm);padding:2px 7px;border-radius:3px;display:inline-block;margin:0 4px 4px 0;border:1px solid currentColor}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}ol{padding:0;margin:10px 0 0;list-style:none;counter-reset:s}
ol li{counter-increment:s;border-top:1px solid var(--line2);padding:6px 0 6px 28px;position:relative;font-size:13px;color:var(--ink2);cursor:default}
ol li::before{content:counter(s);position:absolute;left:0;top:6px;font:600 12px var(--fm);color:var(--ink3);width:20px;text-align:right}
ol li:hover,ol li.on{background:var(--line2);color:var(--ink)}ol li b{display:block;font:600 12px var(--fm);color:var(--ink)}
pre{font:11px/1.45 var(--fm);background:var(--line2);padding:8px;border-radius:4px;overflow:auto;max-height:220px;margin:8px 0 0}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;font-size:13px}th,td{text-align:left;padding:6px 9px;border-bottom:1px solid var(--line2);vertical-align:top}
th{font:600 11px var(--fm);color:var(--ink3)}td.n{font-family:var(--fm);white-space:nowrap}tr.row{cursor:pointer}tr.row:hover{background:var(--line2)}
#tip{position:fixed;pointer-events:none;background:var(--ink);color:var(--panel);font:12px var(--fm);padding:4px 8px;border-radius:4px;display:none;max-width:340px;z-index:5}
</style></head><body><div class="wrap">
<h1>Office v2: pianta e missioni</h1>
<p class="lede">Piano, non ancora un mondo: tutto viene da <code>layout.yaml</code> e <code>missions.yaml</code>, i verdetti da
<code>office_missions.py --spec</code>. Nessun simulatore. Le missioni tratteggiate sono le candidate scartate.
«Geometria» dice se l'auto ci passa; non dice che il comando venga tradotto bene (colonna «LLM») né che la porta riesca (5 successi su 235 run volati nel batch del 23/11).</p>
<div class="grid"><div class="box"><div class="tabs" id="tabs"></div><svg id="map" role="img" aria-label="Pianta dell'office v2"></svg>
<div class="opts" id="opts"></div><div class="opts">
<span><i class="sw" style="background:var(--chair)"></i> sedia</span><span><i class="sw" style="background:var(--couch)"></i> divano</span>
<span><i class="sw" style="background:var(--other)"></i> arredo</span><span><i class="sw" style="background:var(--door)"></i> porta</span>
<span><i class="sw" style="background:var(--glass)"></i> vetro (modo «come il vero»)</span><span><i class="sw" style="background:var(--person)"></i> persona</span>
<span><i class="sw" style="background:var(--accent)"></i> traiettoria</span></div></div>
<div class="box side" id="side"></div></div>
<h2>Tutte le missioni</h2><div class="box scroll"><table id="tbl"></table></div>
<h2>Landmark</h2><p class="lede">Portata YOLO assunta: persona 10 m, sedia 7 m, divano 4 m (miniature degli asset, dati in <code>yolo_thumb.json</code>). I cerchi sulla pianta si accendono con «portata YOLO».</p>
<div class="box scroll"><table id="lm"></table></div></div><div id="tip"></div>
<script>
const GEO=__GEO__,VER=__VER__,TR=__TR__;
const NS='http://www.w3.org/2000/svg',svg=document.getElementById('map'),[bx0,by0,bx1,by1]=GEO.bounds,S=40;
const X=x=>(x-bx0)*S,Y=y=>(by1-y)*S;svg.setAttribute('viewBox',`0 0 ${(bx1-bx0)*S} ${(by1-by0)*S}`);
const el=(t,a,p)=>{const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);(p||svg).appendChild(e);return e};
const tip=document.getElementById('tip');
function hint(e,t){e.addEventListener('mousemove',v=>{tip.textContent=t;tip.style.display='block';tip.style.left=Math.min(v.clientX+12,innerWidth-350)+'px';tip.style.top=v.clientY+14+'px'});e.addEventListener('mouseleave',()=>tip.style.display='none');return e}
const L={};for(const n of ['rooms','yolo','lightc','objects','walls','doors','lights','spawns','path','people','labels'])L[n]=el('g',{});
for(const [id,r] of Object.entries(GEO.rooms)){const [x0,y0,x1,y1]=r.rect;
 hint(el('rect',{x:X(x0),y:Y(y1),width:(x1-x0)*S,height:(y1-y0)*S,fill:`var(--${r.kind=='corridor'?'corr':r.kind})`},L.rooms),`${r.label}  ${(x1-x0).toFixed(1)} x ${(y1-y0).toFixed(1)} m`);
 const t=el('text',{x:X((x0+x1)/2),y:Y(y0+.6),'text-anchor':'middle','font-size':13,fill:'var(--ink3)','font-family':'var(--fm)','pointer-events':'none'},L.labels);t.textContent=r.label}
for(const [x0,y0,x1,y1] of GEO.walls)el('rect',{x:X(x0),y:Y(y1),width:(x1-x0)*S,height:(y1-y0)*S,fill:'var(--wall)'},L.walls);
const glass=[[18.34,2.6,18.46,10.3,'L_E'],[-4.46,0,-4.34,7,'K_W'],[6.94,3.1,7.06,7.2,'blk_mid']].map(g=>hint(el('rect',{x:X(g[0]),y:Y(g[3]),width:(g[2]-g[0])*S,height:(g[3]-g[1])*S,fill:'var(--glass)',display:'none'},L.walls),`muro ${g[4]}: vetro nel modo come il vero`));
for(const d of GEO.doors){const h=d.n[1]!=0;hint(el('rect',{x:X(d.x-(h?d.w/2:.08)),y:Y(d.y+(h?.08:d.w/2)),width:(h?d.w:.16)*S,height:(h?.16:d.w)*S,fill:'var(--door)',rx:2},L.doors),`porta ${d.id}, ${d.w} m, ${d.rooms.join(' - ')}`);
 const t=el('text',{x:X(d.x),y:Y(d.y+(h?.16:0)),'text-anchor':'middle','font-size':11,fill:'var(--door)','font-family':'var(--fm)','font-weight':700},L.doors);t.textContent=d.id}
const RNG={chair:7,couch:4,person:10};
for(const o of GEO.objects){const [x,y]=o.at,[sx,sy]=o.size,c=o.landmark?(o.cls=='chair'?'chair':'couch'):'other';
 hint(el('rect',{x:X(x-sx/2),y:Y(y+sy/2),width:sx*S,height:sy*S,rx:3,fill:`var(--${c})`},L.objects),`${o.id}: ${o.cls}, ${o.size.join(' x ')} m, asset ${o.asset}`);
 if(o.landmark)el('circle',{cx:X(x),cy:Y(y),r:RNG[o.cls]*S,fill:'none',stroke:`var(--${c})`,'stroke-dasharray':'4 6',opacity:.6},L.yolo)}
for(const [x,y] of GEO.lights.at){hint(el('circle',{cx:X(x),cy:Y(y),r:5,fill:'var(--light)',stroke:'var(--wall)'},L.lights),`luce (${x}, ${y}) a ${GEO.lights.z} m`);
 el('circle',{cx:X(x),cy:Y(y),r:5*S,fill:'var(--light)',opacity:.05},L.lightc)}
for(const [n,[x,y,a]] of Object.entries(GEO.spawns)){const g=el('g',{transform:`translate(${X(x)} ${Y(y)}) rotate(${-a})`},L.spawns);
 hint(el('path',{d:'M14 0 L-8 8 L-4 0 L-8 -8 Z',fill:'var(--panel)',stroke:'var(--ink)','stroke-width':1.5},g),`posa ${n}: (${x}, ${y}) ${a} gradi`)}
const defs=el('defs',{});defs.innerHTML='<marker id="ar" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M0 0L10 5L0 10z" fill="var(--accent)"/></marker>';
const M=VER.missions;let cur=M[0].id;
const side=document.getElementById('side'),esc=s=>String(s).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
const K={dist:'dritto',wall:'dritto al muro',turn:'svolta',go_to:'vai da',door:'porta',unsupported:'non esprimibile'};
function llm(id,w){const r=(TR[w]||{})[id];return r?r:null}
function llmTxt(r){return r?`${r.verdict} (${r.matched}/${r.expected}${r.extra?', +'+r.extra:''})`:'n/d'}
function cls(r){return !r?'':r.verdict=='giusta'?'ok':r.verdict=='sbagliata'?'bad':'warn'}
function show(id){cur=id;const m=M.find(x=>x.id==id);
 document.querySelectorAll('.tab').forEach(t=>t.setAttribute('aria-pressed',t.dataset.id==id));
 L.path.textContent='';L.people.textContent='';
 const pts=m.path.map(p=>`${X(p[0])},${Y(p[1])}`).join(' ');
 if(m.path.length>1)el('polyline',{points:pts,fill:'none',stroke:'var(--accent)','stroke-width':13,opacity:.18,'stroke-linejoin':'round'},L.path),el('polyline',{points:pts,fill:'none',stroke:'var(--accent)','stroke-width':3,'marker-end':'url(#ar)'},L.path);
 const hl=el('polyline',{points:'',fill:'none',stroke:'var(--ink)','stroke-width':5},L.path);
 m.steps.forEach((s,i)=>{const x=X(s.pose[0]),y=Y(s.pose[1]);hint(el('circle',{cx:x,cy:y,r:9,fill:s.ok?'var(--accent)':'var(--bad)'},L.path),`${i+1}. ${s.msg}`);const t=el('text',{x,y:y+4,'text-anchor':'middle','font-size':11,'font-weight':700,fill:'#fff','pointer-events':'none'},L.path);t.textContent=s.ok?i+1:'x'});
 const [sx,sy,sa]=m.start,g=el('g',{transform:`translate(${X(sx)} ${Y(sy)}) rotate(${-sa})`},L.path);el('rect',{x:-.1*S,y:-.136*S,width:.505*S,height:.272*S,fill:'var(--accent)',stroke:'var(--ink)'},g);
 for(const p of m.people||[]){if(p.to)el('line',{x1:X(p.at[0]),y1:Y(p.at[1]),x2:X(p.to[0]),y2:Y(p.to[1]),stroke:'var(--person)','stroke-width':3,'stroke-dasharray':'6 4'},L.people);
  hint(el('circle',{cx:X(p.at[0]),cy:Y(p.at[1]),r:.25*S,fill:'var(--person)'},L.people),`persona (${({target:'nominata nel comando',static:'ferma, non nominata',walking:'in cammino, non nominata'})[p.role]})`)}
 const a=llm(id,'A'),b=llm(id,'B'),n=m.n_moves;
 side.innerHTML=`<b>${m.id}</b> <span style="color:var(--ink3)">${n} mosse, ${m.length_m} m, circa ${m.seconds} s</span><p class="prompt">“${esc(m.prompt)}”</p>
 <span class="pill ${m.ok?'ok':'bad'}">geometria ${m.ok?'ok':'no'} (${m.robust})</span><span class="pill ${cls(a)}">LLM main: ${llmTxt(a)}</span><span class="pill ${cls(b)}">LLM con porte: ${llmTxt(b)}</span>${(m.tags||[]).map(t=>`<span class="pill warn">${esc(t)}</span>`).join('')}
 <ol>${m.steps.map((s,i)=>`<li data-i="${i}"><b class="${s.ok?'':'bad'}">${K[s.kind]} <span style="font-weight:400;color:var(--ink3)">${s.m} m, ${s.s} s</span></b>${esc(s.msg)}</li>`).join('')}</ol>
 ${m.ok?'':`<p class="bad" style="font-size:13px">Si ferma alla mossa ${m.steps.length} di ${n}.</p>`}
 ${Object.entries(m.scenarios).filter(([k,v])=>!v.ok&&k!='nominale'&&m.ok).map(([k,v])=>`<p style="font-size:12px;color:var(--ink2);margin:6px 0 0"><b>scenario ${k}:</b> ${esc(v.last)}</p>`).join('')}
 <details><summary style="cursor:pointer;margin-top:10px;font-size:13px">JSON atteso dal LLM</summary><pre>${esc(JSON.stringify({plan:m.expected,unsupported:[]},null,1))}</pre></details>
 ${b||a?`<details><summary style="cursor:pointer;margin-top:6px;font-size:13px">JSON prodotto (main${b?' / con porte':''})</summary><pre>${esc((a?a.got:'')+(b?'\n\n'+b.got:''))}</pre></details>`:''}`;
 side.querySelectorAll('li').forEach(li=>{li.onmouseenter=()=>{const [i0,i1]=m.steps[+li.dataset.i].i;hl.setAttribute('points',m.path.slice(Math.max(0,i0-1),i1).map(p=>`${X(p[0])},${Y(p[1])}`).join(' '))};li.onmouseleave=()=>hl.setAttribute('points','')});
}
const tabs=document.getElementById('tabs');for(const [lv,nm] of [['L5','L5'],['L7','L7'],['L10','L10'],['X','scartate']]){const s=document.createElement('small');s.textContent=nm;tabs.appendChild(s);
 for(const m of M.filter(x=>x.level==lv)){const b=document.createElement('button');b.className='tab'+(m.ok?'':' no');b.textContent=m.id;b.dataset.id=m.id;b.onclick=()=>show(m.id);tabs.appendChild(b)}}
const opts=document.getElementById('opts');function opt(t,on,f){const l=document.createElement('label'),i=document.createElement('input');i.type='checkbox';i.checked=on;i.onchange=()=>f(i.checked);l.append(i,t);opts.appendChild(l);f(on)}
const vis=g=>v=>g.style.display=v?'':'none';opt('porte',true,vis(L.doors));opt('landmark e arredo',true,vis(L.objects));opt('luci',true,vis(L.lights));opt('copertura luci (5 m)',false,vis(L.lightc));
opt('portata YOLO',false,vis(L.yolo));opt('pose di partenza',true,vis(L.spawns));opt('persone',true,vis(L.people));opt('nomi',true,vis(L.labels));opt('modo «come il vero» (vetro)',false,v=>glass.forEach(g=>g.setAttribute('display',v?'':'none')));
document.getElementById('tbl').innerHTML='<tr><th>id</th><th>mosse</th><th>m</th><th>s</th><th>geometria</th><th>LLM main</th><th>LLM con porte</th><th>comando</th></tr>'+M.map(m=>{const a=llm(m.id,'A'),b=llm(m.id,'B');return `<tr class="row" data-id="${m.id}"><td class="n">${m.id}</td><td class="n">${m.n_moves}</td><td class="n">${m.length_m}</td><td class="n">${m.seconds}</td><td class="n ${m.ok?'ok':'bad'}">${m.ok?'ok '+m.robust:'no, mossa '+m.steps.length}</td><td class="n ${cls(a)}">${llmTxt(a)}</td><td class="n ${cls(b)}">${llmTxt(b)}</td><td>${esc(m.prompt)}</td></tr>`}).join('');
document.querySelectorAll('tr.row').forEach(r=>r.onclick=()=>{show(r.dataset.id);scrollTo({top:0,behavior:'smooth'})});
document.getElementById('lm').innerHTML='<tr><th>id</th><th>classe</th><th>x, y</th><th>asset</th><th>luce più vicina</th></tr>'+GEO.objects.filter(o=>o.landmark).map(o=>{const d=Math.min(...GEO.lights.at.map(l=>Math.hypot(l[0]-o.at[0],l[1]-o.at[1])));return `<tr><td class="n">${o.id}</td><td>${o.cls}</td><td class="n">${o.at.join(', ')}</td><td>${o.asset}</td><td class="n">${d.toFixed(1)} m</td></tr>`}).join('');
const h=decodeURIComponent(location.hash.slice(1));show(M.some(m=>m.id==h)?h:cur);
</script></body></html>
'''


def main() -> int:
    data, out = sys.argv[1], sys.argv[2]

    def load(name, default):
        path = os.path.join(data, name)
        if not os.path.isfile(path):
            return default
        with open(path) as f:
            return json.load(f)

    ver = load('verdicts.json', {'missions': []})
    tr = load('translation.json', {}).get('by_mission', {})
    dump = lambda v: json.dumps(v, separators=(',', ':'), ensure_ascii=False).replace('</', '<\\/')  # noqa: E731
    page = (PAGE.replace('__GEO__', dump(load('map_geo.json', {})))
            .replace('__VER__', dump({'missions': ver['missions']})).replace('__TR__', dump(tr)))
    with open(out, 'w') as f:
        f.write(page)
    print(f'{out}: {len(page) // 1024} kB')
    return 0


if __name__ == '__main__':
    sys.exit(main())
