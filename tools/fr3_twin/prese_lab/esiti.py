import json,glob,os,re,sys
os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'risultati')); T={}
for f in glob.glob('[KQ]*_[0-8].jsonl'): T.setdefault(f.split('_')[0],{})[f.split('_')[1][0]]=[json.loads(x) for x in open(f)]
for v,d in sorted(T.items()):
    L=[r for x in d.values() for r in x]; V=lambda r:r['success'] and r['hand_force_max_n']<=.5 and r['bump_n']<30
    D={}
    for r in L: D.setdefault(r['offer'][4:],[]).append('V' if V(r) else 'p' if r['success'] else '-')
    print(v,'gruppi %d/9 | presi %d validi %d su %d (%.0f%% / %.0f%%) |'%(len(d),sum(r['success'] for r in L),sum(map(V,L)),len(L),100*sum(r['success'] for r in L)/len(L),100*sum(map(V,L))/len(L)),' '.join(a+':'+''.join(b) for a,b in sorted(D.items())))
