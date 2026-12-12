#!/usr/bin/env python3
"""Player of twin clips (taglia_obiettivo.py cuts them), one after the other, with optional labels.

  python3 player.py [CLIP_DIR] [PORT]     then  http://localhost:PORT   (default: the off-target clips, 8775)
Labels: <CLIP_DIR>/etichette.json (by clip id) and etichette.md (readable), saved at every change.
"""
import sys
import http.server
import json
import os
import socketserver
import time
from urllib.parse import unquote

OUT = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/Desktop/annotazioni/prese_oltre_5s_2026-12-12')
LAB = os.path.join(OUT, 'etichette.json')
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8775

REASONS = ['presa scelta male (punto sbagliato)', 'presa sul bordo / fuori asse', 'non scende: aspetta troppo',
           'polso che gira avanti e indietro', 'robot non arriva / lontano dalla mano', 'mano urtata dalla pinza',
           'chiude a vuoto (davanti/accanto)', "l'oggetto scivola / cade", 'nuova offerta inutile',
           'colpa del gemello (fisica/persona irrealistica)', 'altro']

PAGE = r'''<!doctype html><html lang="it"><head><meta charset="utf-8"><title>Prove fallite gemello v40</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#eee;display:flex;height:100vh}
#list{width:300px;overflow-y:auto;border-right:1px solid #333;font-size:13px}
#list div{padding:6px 10px;cursor:pointer;border-bottom:1px solid #222}
#list div.sel{background:#264;}
#list div.done{color:#8c8}
#main{flex:1;padding:12px;overflow-y:auto}
video{width:960px;max-width:100%;background:#000}
.k{color:#999}.bad{color:#f88}.warn{color:#fc6}
label{display:block;margin:3px 0;cursor:pointer}
textarea{width:900px;max-width:100%;height:70px;background:#222;color:#eee;border:1px solid #444}
button{background:#333;color:#eee;border:1px solid #555;padding:4px 10px;margin-right:4px;cursor:pointer}
</style></head><body>
<div id="list"></div>
<div id="main">
 <div id="hdr"></div>
 <video id="v" controls autoplay></video>
 <div style="margin:6px 0">velocità:
  <button onclick="sp(0.5)">0.5×</button><button onclick="sp(1)">1×</button><button onclick="sp(2)">2×</button><button onclick="sp(4)">4×</button>
  &nbsp; <button onclick="go(-1)">◀ precedente (P)</button><button onclick="go(1)">successiva (N) ▶</button>
  <span class="k">&nbsp; spazio = pausa, ←/→ = 1 s</span></div>
 <div id="info"></div>
 <h3>Perché è fallita?</h3>
 <div id="reasons"></div>
 <textarea id="note" placeholder="note libere (cosa vedi, in che secondo)"></textarea>
 <div><button onclick="save()">salva</button> <span id="saved" class="k"></span></div>
</div>
<script>
const REASONS = __REASONS__;
let clips=[], labels={}, cur=0, rate=1;
function sp(r){rate=r; document.getElementById('v').playbackRate=r;}
async function load(){
  clips = await (await fetch('/api/clips')).json();
  labels = await (await fetch('/api/labels')).json();
  draw(); show(0);
}
function tag(c){return c.success? 'contatto' : 'fallita';}
function draw(){
  const L=document.getElementById('list'); L.innerHTML='';
  clips.forEach((c,i)=>{const d=document.createElement('div');
    d.textContent=`${i+1}. ${c.object} · ${c.run.replace('R40_','')} prova ${c.n} · ${tag(c)}`;
    if(labels[c.id] && (labels[c.id].reasons.length||labels[c.id].note)) d.className='done';
    if(i==cur) d.className+=' sel'; d.onclick=()=>show(i); L.appendChild(d);});
}
function show(i){
  if(!clips.length) {document.getElementById('hdr').innerHTML='<h2>ancora nessuna clip: le run stanno girando</h2>'; return;}
  cur=Math.max(0,Math.min(clips.length-1,i)); const c=clips[cur];
  const v=document.getElementById('v'); v.src='/'+c.clip; v.playbackRate=rate;
  document.getElementById('hdr').innerHTML=`<h2>${cur+1}/${clips.length} — ${c.object} (${c.run}, prova ${c.n}) — <span class="${c.success?'warn':'bad'}">${c.success?(c.bumped_success?'tenuta dal gemello, ma la pinza ha spinto l oggetto ('+c.bump_n+' N): nella realtà cadrebbe?':'tenuta ma con contatto sulla mano'):'FALLITA'}</span></h2>`;
  document.getElementById('info').innerHTML=`<div><span class="k">esito del gemello:</span> ${c.outcome}</div>
   <div><span class="k">offerta:</span> ${c.offer||''}, mano ${c.hand_side=='l'?'sinistra':'destra'}, ${c.pose||''} · <span class="k">distanza dita–mano min:</span> ${c.clearance_cm} cm · <span class="k">forza sulla mano:</span> ${c.hand_force_n??'-'} N · <span class="k">chiusura dopo:</span> ${c.close_s??'-'} s · <span class="k">nuove offerte:</span> ${c.reoffers} · <span class="k">spinta sull oggetto prima della presa:</span> ${c.bump_n??'-'} N / ${c.push_cm??'-'} cm</div>
   ${c.same_as_ref?'':'<div class="warn">attenzione: questa prova non è identica a quella della run originale ('+(c.ref_outcome||'-')+')</div>'}`;
  const lb=labels[c.id]||{reasons:[],note:''};
  document.getElementById('reasons').innerHTML=REASONS.map((r,k)=>`<label><input type="checkbox" value="${k}" ${lb.reasons.includes(r)?'checked':''}> ${r}</label>`).join('');
  document.getElementById('note').value=lb.note||''; document.getElementById('saved').textContent='';
  draw();
}
async function save(){
  const c=clips[cur]; const rs=[...document.querySelectorAll('#reasons input:checked')].map(x=>REASONS[+x.value]);
  labels[c.id]={reasons:rs,note:document.getElementById('note').value,object:c.object,run:c.run,n:c.n,outcome:c.outcome};
  await fetch('/api/label',{method:'POST',body:JSON.stringify({id:c.id,label:labels[c.id]})});
  document.getElementById('saved').textContent='salvato'; draw();
}
function go(d){ save().then(()=>show(cur+d)); }
document.addEventListener('keydown',e=>{ if(e.target.tagName=='TEXTAREA')return; const v=document.getElementById('v');
  if(e.key=='n'||e.key=='N')go(1); else if(e.key=='p'||e.key=='P')go(-1);
  else if(e.key==' '){e.preventDefault(); v.paused?v.play():v.pause();}
  else if(e.key=='ArrowRight')v.currentTime+=1; else if(e.key=='ArrowLeft')v.currentTime-=1;});
setInterval(async()=>{const n=await (await fetch('/api/clips')).json(); if(n.length!=clips.length){const id=clips[cur]&&clips[cur].id; clips=n; draw(); if(!id)show(0);}},30000);
load();
</script></body></html>'''


def read_labels():
    return json.load(open(LAB, encoding='utf-8')) if os.path.exists(LAB) else {}


def write_md(labels):
    lines = ['# Etichette delle prove fallite del gemello v40 (11/12/2026)', '',
             'Scritte dall\'utente nel player (`tools/fr3_twin/analisi/player.py`).', '',
             '| Clip | Oggetto | Esito del gemello | Perché (utente) | Note |', '|---|---|---|---|---|']
    for k in sorted(labels):
        l = labels[k]
        lines.append(f"| {k} | {l.get('object', '')} | {l.get('outcome', '')[:80]} | {'; '.join(l.get('reasons', []))} | "
                     f"{l.get('note', '').replace(chr(10), ' ')} |")
    open(os.path.join(OUT, 'etichette.md'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')


class H(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=OUT, **k)

    def log_message(self, *a):
        pass

    def _json(self, obj):
        b = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        p = unquote(self.path.split('?')[0])
        if p == '/':
            b = PAGE.replace('__REASONS__', json.dumps(REASONS, ensure_ascii=False)).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif p == '/api/clips':
            cj = os.path.join(OUT, 'clips.json')
            self._json(json.load(open(cj, encoding='utf-8')) if os.path.exists(cj) else [])
        elif p == '/api/labels':
            self._json(read_labels())
        else:
            super().do_GET()

    def do_POST(self):
        if self.path == '/api/label':
            d = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            labels = read_labels()
            labels[d['id']] = dict(d['label'], saved=time.strftime('%Y-%m-%d %H:%M:%S'))
            json.dump(labels, open(LAB, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
            write_md(labels)
            self._json({'ok': True})


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    with socketserver.ThreadingTCPServer(('127.0.0.1', PORT), H) as s:
        print(f'http://localhost:{PORT}', flush=True)
        s.serve_forever()
